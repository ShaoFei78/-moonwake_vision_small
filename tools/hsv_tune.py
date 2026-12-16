#!/usr/bin/env python3
"""红色浮标 HSV 交互调参工具（PC 端）。

用法：
    python3 tools/hsv_tune.py --images ~/red_photos
    python3 tools/hsv_tune.py --images ~/red_photos --resize 320x240
    python3 tools/hsv_tune.py --images ~/red_photos --check --config red_hsv.json

界面里：
    n / p      下一张 / 上一张
    s          保存参数到 JSON，并打印可直接粘贴到固件的 C++ 片段
    w          把当前带框图和 mask 存到 --save-dir
    r          恢复红色默认参数
    q / Esc    退出

注意：
    - 默认会模拟 RGB565（先量化再展开），因为 ESP32 相机输出的是 RGB565。
    - 判据与固件 hsv_accept<DOM>() 是同一套整数公式，已经用全部 65536 种
      RGB565 颜色做过逐色比对（tests 里可复现）。
    - 这里的红色默认值只是起调值，最终必须用红色实物照片/相机帧重调。
"""

from __future__ import annotations

import argparse
import dataclasses
import glob
import os
import sys

import cv2
import numpy as np

from hsv_core import HsvConfig, detect, evaluate


def collect_images(paths: list[str]) -> list[str]:
    files: list[str] = []
    for p in paths:
        p = os.path.expanduser(p)
        if os.path.isdir(p):
            for ext in ("*.jpg", "*.jpeg", "*.png", "*.bmp"):
                files += sorted(glob.glob(os.path.join(p, "**", ext), recursive=True))
        else:
            files += sorted(glob.glob(p))
    return list(dict.fromkeys(files))


def parse_resize(s: str | None) -> tuple[int, int] | None:
    if not s:
        return None
    w, h = s.lower().replace("×", "x").split("x")
    return int(w), int(h)


def load_image(path: str, resize: tuple[int, int] | None) -> np.ndarray:
    img = cv2.imread(path)
    if img is None:
        raise RuntimeError(f"读不到图片：{path}")
    if resize:
        img = cv2.resize(img, resize, interpolation=cv2.INTER_AREA)
    return img


def read_cfg() -> HsvConfig:
    return HsvConfig(
        h1_min=cv2.getTrackbarPos("H1 min", "params"),
        h1_max=cv2.getTrackbarPos("H1 max", "params"),
        h2_min=cv2.getTrackbarPos("H2 min", "params"),
        h2_max=cv2.getTrackbarPos("H2 max", "params"),
        hue_two_ranges=bool(cv2.getTrackbarPos("use H2", "params")),
        s_min=cv2.getTrackbarPos("S min", "params"),
        v_min=cv2.getTrackbarPos("V min", "params"),
        v_max=cv2.getTrackbarPos("V max", "params"),
        dominant_channel=cv2.getTrackbarPos("channel 0R1G2B", "params"),
        min_area_ratio=cv2.getTrackbarPos("min area x1e-5", "params") / 100000.0,
        max_area_ratio=0.5,
    )


def set_trackbars(cfg: HsvConfig) -> None:
    cv2.setTrackbarPos("H1 min", "params", int(np.clip(cfg.h1_min, 0, 180)))
    cv2.setTrackbarPos("H1 max", "params", int(np.clip(cfg.h1_max, 0, 180)))
    cv2.setTrackbarPos("H2 min", "params", int(np.clip(cfg.h2_min, 0, 180)))
    cv2.setTrackbarPos("H2 max", "params", int(np.clip(cfg.h2_max, 0, 180)))
    cv2.setTrackbarPos("use H2", "params", 1 if cfg.hue_two_ranges else 0)
    cv2.setTrackbarPos("S min", "params", int(np.clip(cfg.s_min, 0, 255)))
    cv2.setTrackbarPos("V min", "params", int(np.clip(cfg.v_min, 0, 255)))
    cv2.setTrackbarPos("V max", "params", int(np.clip(cfg.v_max, 0, 255)))
    cv2.setTrackbarPos("channel 0R1G2B", "params",
                       int(np.clip(cfg.dominant_channel, 0, 2)))
    cv2.setTrackbarPos("min area x1e-5", "params",
                       int(np.clip(round(cfg.min_area_ratio * 1e5), 0, 5000)))


def make_windows() -> None:
    cv2.namedWindow("params", cv2.WINDOW_NORMAL)
    cv2.namedWindow("image", cv2.WINDOW_NORMAL)
    cv2.namedWindow("mask", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("params", 650, 320)
    cv2.resizeWindow("image", 1100, 720)
    cv2.resizeWindow("mask", 560, 380)

    specs = [
        ("H1 min", 180, 0),
        ("H1 max", 180, 10),
        ("H2 min", 180, 170),
        ("H2 max", 180, 180),
        ("use H2", 1, 1),
        ("S min", 255, 70),
        ("V min", 255, 50),
        ("V max", 255, 255),
        ("channel 0R1G2B", 2, 0),
        ("min area x1e-5", 5000, 47),
    ]
    for name, hi, val in specs:
        cv2.createTrackbar(name, "params", val, hi, lambda _v: None)


def annotate(img: np.ndarray, mask: np.ndarray, dets, cfg: HsvConfig,
             path: str, index: int, total: int) -> np.ndarray:
    view = img.copy()
    # 半透明红色覆盖，方便看漏检/误检
    tint = view.copy()
    tint[mask] = (0, 0, 255)
    view = cv2.addWeighted(view, 0.72, tint, 0.28, 0)

    for i, d in enumerate(dets):
        color = (0, 255, 0) if i == 0 else (0, 255, 255)
        cv2.rectangle(view, (d.x, d.y), (d.x + d.w, d.y + d.h), color, 2)
        cv2.putText(view, f"{d.area}", (d.x, max(15, d.y - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)

    h, w = img.shape[:2]
    text = (f"{index + 1}/{total} {os.path.basename(path)} "
            f"H1[{cfg.h1_min},{cfg.h1_max}] H2[{cfg.h2_min},{cfg.h2_max}]"
            f"{'' if cfg.hue_two_ranges else ' OFF'} "
            f"S>={cfg.s_min} V[{cfg.v_min},{cfg.v_max}] "
            f"ch={cfg.dominant_channel} dets={len(dets)} fg={int(mask.sum())}")
    cv2.putText(view, text, (8, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                (255, 255, 255), 1, cv2.LINE_AA)
    return view


def main() -> int:
    ap = argparse.ArgumentParser(description="红色浮标 HSV 调参")
    ap.add_argument("--images", nargs="+", default=["~/red_photos"],
                    help="图片文件/目录/通配符")
    ap.add_argument("--resize", default=None, help="例如 320x240，模拟 QVGA")
    ap.add_argument("--config", default=None, help="从 JSON 载入参数")
    ap.add_argument("--out", default="red_hsv.json", help="保存参数的 JSON 路径")
    ap.add_argument("--save-dir", default="tune_out", help="w 键保存图片的目录")
    ap.add_argument("--no-rgb565", action="store_true",
                    help="不做 RGB565 量化（默认模拟 ESP32 相机）")
    ap.add_argument("--check", action="store_true", help="不开界面，只做批处理检查")
    args = ap.parse_args()

    files = collect_images(args.images)
    if not files:
        print("没有找到图片。检查 --images 路径。")
        return 1
    resize = parse_resize(args.resize)

    cfg = HsvConfig.from_json(args.config) if args.config else HsvConfig()
    rgb565 = not args.no_rgb565

    if args.check:
        imgs = [load_image(f, resize) for f in files]
        print(f"图片 {len(imgs)} 张，参数：{dataclasses.asdict(cfg)}")
        print(f"汇总：{evaluate(imgs, cfg, rgb565=rgb565)}")
        for f, img in zip(files, imgs):
            _, dets = detect(img, cfg, rgb565=rgb565, want=8)
            top = ", ".join(f"({d.cx},{d.cy}) a={d.area} f={d.score:.2f}"
                            for d in dets) or "无"
            print(f"  {os.path.basename(f):40s} {top}")
        return 0

    if not os.environ.get("DISPLAY"):
        print("没有图形界面（DISPLAY 为空）。可以用 --check 做批处理检查。")
        return 1

    make_windows()
    set_trackbars(cfg)
    total = len(files)
    idx = 0
    img = load_image(files[idx], resize)
    last_sig = None
    mask = None
    dets = []
    view = img

    print("n/p 切图，s 保存参数，w 存图，r 恢复红色默认，q/Esc 退出")
    print("先把 V min / S min 调到大片选中浮标，再调 H 两段和 min area。")

    while True:
        cfg = read_cfg()
        sig = (tuple(dataclasses.asdict(cfg).values()), idx, rgb565)
        if sig != last_sig:
            mask, dets = detect(img, cfg, rgb565=rgb565, want=64)
            view = annotate(img, mask, dets, cfg, files[idx], idx, total)
            cv2.imshow("image", view)
            cv2.imshow("mask", (mask.astype(np.uint8) * 255))
            last_sig = sig

        key = cv2.waitKey(30) & 0xFF
        if key in (ord("q"), 27):
            break
        if key == ord("n"):
            idx = (idx + 1) % total
            img = load_image(files[idx], resize)
            print(f"[{idx + 1}/{total}] {files[idx]}")
        elif key == ord("p"):
            idx = (idx - 1) % total
            img = load_image(files[idx], resize)
            print(f"[{idx + 1}/{total}] {files[idx]}")
        elif key == ord("r"):
            cfg = HsvConfig()
            set_trackbars(cfg)
            last_sig = None
            print("已恢复红色默认参数")
        elif key == ord("s"):
            cfg.to_json(os.path.expanduser(args.out))
            print(f"参数已保存到 {args.out}")
            print(cfg.cpp_snippet())
        elif key == ord("w"):
            os.makedirs(args.save_dir, exist_ok=True)
            stem = os.path.splitext(os.path.basename(files[idx]))[0]
            out1 = os.path.join(args.save_dir, f"{stem}_box.jpg")
            out2 = os.path.join(args.save_dir, f"{stem}_mask.png")
            cv2.imwrite(out1, view)
            cv2.imwrite(out2, (mask.astype(np.uint8) * 255))
            print(f"已保存 {out1} 和 {out2}")

    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    sys.exit(main())
