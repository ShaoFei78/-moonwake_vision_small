#!/usr/bin/env python3
"""相机标定小工具：从已知角度/距离样本反算焦距、HFOV、浮标高度和 θ_cam。

用法示例：

  # 已知角度样本（cx 是浮标质心像素 x，angle 是真实方位角，右正左负）
  python3 tools/calibrate_camera.py --width 320 \
      --pair 240 20 --pair 80 -20 --forward-bearing-deg 5.0

  # 已知距离样本（distance_cm 和框高像素）
  python3 tools/calibrate_camera.py --focal 277.13 \
      --height-sample 100 55 --height-sample 200 28

在没有实拍数据前，先跑自检：
  python3 tools/calibrate_camera.py --self-test
"""

from __future__ import annotations

import argparse
import math
import sys


def solve_focal(width: int, pairs: list[tuple[float, float]]) -> tuple[float, list[tuple[float, float, float]]]:
    """pairs: (cx, angle_deg)。返回 (f, [(cx, angle, residual_deg), ...])。"""
    fs: list[float] = []
    for cx, angle in pairs:
        dx = cx - width / 2.0
        if abs(angle) < 1e-9:
            continue
        fs.append(dx / math.tan(math.radians(angle)))
    if not fs:
        raise ValueError("需要至少一个非 0° 的角度样本")
    if min(fs) <= 0:
        raise ValueError(
            "样本符号不一致：右正左负时，cx 在画面右侧应对应正角度；"
            "如果整体反了，先检查相机镜像/符号，再标定")
    f = sum(fs) / len(fs)
    residuals = []
    for cx, angle in pairs:
        pred = math.degrees(math.atan2(cx - width / 2.0, f))
        residuals.append((cx, angle, pred - angle))
    return f, residuals


def hfov_from_focal(width: int, f: float) -> float:
    return 2.0 * math.degrees(math.atan2(width / 2.0, f))


def solve_height(f: float, samples: list[tuple[float, float]]) -> tuple[float, list[float]]:
    """samples: (distance_cm, bbox_h_px)。返回 (object_height_cm, 每样本估计值)。"""
    heights = []
    for dist, box_h in samples:
        if box_h <= 0:
            raise ValueError("框高必须 > 0")
        heights.append(dist * box_h / f)
    if not heights:
        raise ValueError("至少需要一个距离样本")
    return sum(heights) / len(heights), heights


def self_test() -> int:
    # 已知 f，生成角度样本，反算应回到原值
    width = 320
    true_f = 277.128
    pairs = []
    for ang in (-25.0, -15.0, -5.0, 5.0, 15.0, 25.0):
        cx = width / 2.0 + true_f * math.tan(math.radians(ang))
        pairs.append((cx, ang))
    f, res = solve_focal(width, [(cx, a) for cx, a in pairs])
    assert abs(f - true_f) < 0.5, (f, true_f)
    assert abs(hfov_from_focal(width, f) - 60.0) < 0.2
    assert all(abs(r[2]) < 0.1 for r in res), res

    # 距离样本：object_height=10cm，f 已知
    samples = [(100.0, true_f * 10.0 / 100.0),
               (200.0, true_f * 10.0 / 200.0),
               (300.0, true_f * 10.0 / 300.0)]
    h, hs = solve_height(true_f, samples)
    assert abs(h - 10.0) < 0.2, (h, hs)

    # 自检也要覆盖符号反转报错
    try:
        solve_focal(width, [(80.0, 20.0)])
        raise AssertionError("符号相反应报错")
    except ValueError:
        pass

    print("self-test OK：焦距/HFOV/浮标高度/符号检查")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="相机标定：焦距/HFOV/浮标高度/θ_cam")
    ap.add_argument("--width", type=int, default=320, help="图像宽，QVGA=320")
    ap.add_argument("--image-height", type=int, default=240)
    ap.add_argument("--pair", nargs=2, type=float, action="append", default=[],
                    metavar=("CX", "ANGLE_DEG"),
                    help="角度样本：浮标质心像素 x 和真实方位角（度，右正左负）")
    ap.add_argument("--height-sample", nargs=2, type=float, action="append",
                    default=[], metavar=("DIST_CM", "BBOX_H"),
                    help="距离样本：真实距离 cm 和框高像素")
    ap.add_argument("--focal", type=float, default=0.0,
                    help="已标定的焦距（像素）；不给则从 --pair 反算")
    ap.add_argument("--forward-bearing-deg", type=float, default=None,
                    help="船头正前方目标的 bearing 读数（度）；输出 θ_cam")
    ap.add_argument("--self-test", action="store_true")
    args = ap.parse_args()

    if args.self_test:
        return self_test()

    f = args.focal
    residuals = []
    if args.pair:
        try:
            f, residuals = solve_focal(args.width, [(p[0], p[1]) for p in args.pair])
        except ValueError as exc:
            print(f"错误：{exc}", file=sys.stderr)
            return 2
    if f <= 0:
        print("错误：需要 --pair 或有效的 --focal 才能算距离", file=sys.stderr)
        return 2

    print(f"图像 {args.width}x{args.image_height}")
    print(f"焦距 f = {f:.2f} px")
    print(f"水平视场角 HFOV = {hfov_from_focal(args.width, f):.2f}°")
    if residuals:
        print("角度样本残差（pred − real）：")
        for cx, angle, err in residuals:
            print(f"  cx={cx:.1f}  real={angle:+.2f}°  err={err:+.2f}°")

    object_height = 0.0
    if args.height_sample:
        try:
            object_height, heights = solve_height(
                f, [(s[0], s[1]) for s in args.height_sample])
        except ValueError as exc:
            print(f"错误：{exc}", file=sys.stderr)
            return 2
        print(f"浮标可见高度 object_height_cm = {object_height:.2f}（样本："
              + ", ".join(f"{h:.2f}" for h in heights) + "）")

    print("\n填进 main/app_main.cpp 的 CameraModel / MissionConfig：")
    print(f"  cam.width = {args.width};")
    print(f"  cam.height = {args.image_height};")
    print(f"  cam.horizontal_fov_deg = {hfov_from_focal(args.width, f):.2f}f;")
    print(f"  cam.focal_length_px = {f:.2f}f;  // >0 时优先于 HFOV")
    if object_height > 0:
        print(f"  cam.object_height_cm = {object_height:.2f}f;")
    else:
        print("  // 距离还没标定：cam.object_height_cm 保持 0，命令里 distance=0xFFFF")
    if args.forward_bearing_deg is not None:
        print(f"  cfg.theta_cam_ddeg = {round(args.forward_bearing_deg * 10)};"
              f"  // 正前方读数 {args.forward_bearing_deg:+.1f}°")
    return 0


if __name__ == "__main__":
    sys.exit(main())
