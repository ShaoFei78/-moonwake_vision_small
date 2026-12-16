"""HSV 判据的 PC 端复刻（与 ESP32 main/buoy_hsv.hpp 的 hsv_accept<DOM> 对齐）。

关键点：
  - 设备端是整数 HSV 判据，不经过 OpenCV 的浮点 HSV。这里用同一套整数公式。
  - 设备端输入是 RGB565，先量化再展开。PC 调参默认也做这一步，
    否则手机照片（8 位 RGB）上选出来的阈值到船上会偏。
  - H 的整数除法按 C++ 语义“向 0 截断”，不是 Python 的 // 向下取整。
  - 连通域用 cv2.connectedComponentsWithStats(connectivity=8)，
    与设备端的“左/左上/上/右上”合并结构一致。

这个文件只依赖 numpy + opencv-python。
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
import json

import cv2
import numpy as np


@dataclass
class HsvConfig:
    # 两段色相（OpenCV 0~180）
    h1_min: int = 0
    h1_max: int = 10
    h2_min: int = 170
    h2_max: int = 180
    hue_two_ranges: bool = True

    s_min: int = 70
    v_min: int = 50
    v_max: int = 255

    # 0=R, 1=G, 2=B
    dominant_channel: int = 0

    # <=0 时按 min_area_ratio × 图像面积自动算（最小 16 像素）
    min_area: int = 0
    min_area_ratio: float = 4.7e-4
    max_area_ratio: float = 0.5

    @classmethod
    def green_legacy(cls) -> "HsvConfig":
        """绿色时期的单段参数，仅用于旧图回归。"""
        return cls(h1_min=35, h1_max=80, hue_two_ranges=False, dominant_channel=1)

    @classmethod
    def from_json(cls, path: str) -> "HsvConfig":
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
        return cls(**{k: data[k] for k in data if k in cls.__dataclass_fields__})

    def to_json(self, path: str) -> None:
        with open(path, "w", encoding="utf-8") as f:
            json.dump(asdict(self), f, ensure_ascii=False, indent=2)

    def cpp_snippet(self) -> str:
        """可直接粘进 ESP32 的 HsvConfig 赋值。"""
        return (
            "buoy::HsvConfig cfg;\n"
            f"cfg.h1_min = {self.h1_min}; cfg.h1_max = {self.h1_max};\n"
            f"cfg.h2_min = {self.h2_min}; cfg.h2_max = {self.h2_max};\n"
            f"cfg.hue_two_ranges = {'true' if self.hue_two_ranges else 'false'};\n"
            f"cfg.s_min = {self.s_min}; cfg.v_min = {self.v_min}; cfg.v_max = {self.v_max};\n"
            f"cfg.dominant_channel = {self.dominant_channel};\n"
            f"cfg.min_area = {self.min_area}; "
            f"cfg.min_area_ratio = {self.min_area_ratio:.6g}f;\n"
            f"cfg.max_area_ratio = {self.max_area_ratio:.6g}f;\n"
        )


@dataclass
class Detection:
    x: int
    y: int
    w: int
    h: int
    cx: int
    cy: int
    area: int
    score: float


def quantize_rgb565(bgr: np.ndarray) -> np.ndarray:
    """把 8 位 BGR 按 OV3660 RGB565 量化再展开，返回展开后的 BGR（int32 数组）。"""
    bgr32 = bgr.astype(np.int32)
    b = bgr32[..., 0]
    g = bgr32[..., 1]
    r = bgr32[..., 2]
    r5 = r >> 3
    g6 = g >> 2
    b5 = b >> 3
    r = (r5 << 3) | (r5 >> 2)
    g = (g6 << 2) | (g6 >> 4)
    b = (b5 << 3) | (b5 >> 2)
    return np.stack([b, g, r], axis=-1)


def make_mask(bgr: np.ndarray, cfg: HsvConfig, rgb565: bool = True) -> np.ndarray:
    """返回 bool mask，逐像素与设备端 hsv_accept 相同。"""
    if bgr.ndim != 3 or bgr.shape[2] < 3:
        raise ValueError("需要 BGR 三通道图像")
    work = quantize_rgb565(bgr) if rgb565 else bgr.astype(np.int32)
    b = work[..., 0]
    g = work[..., 1]
    r = work[..., 2]

    mx = np.maximum(np.maximum(r, g), b)
    mn = np.minimum(np.minimum(r, g), b)
    d = mx - mn

    if cfg.dominant_channel == 0:
        dom = (r >= g) & (r >= b)
    elif cfg.dominant_channel == 1:
        dom = (g >= r) & (g >= b)
    elif cfg.dominant_channel == 2:
        dom = (b >= r) & (b >= g)
    else:
        raise ValueError("dominant_channel 只能是 0/1/2")

    ok = (d > 0) & dom
    ok &= (mx >= cfg.v_min) & (mx <= cfg.v_max)
    ok &= 255 * d >= cfg.s_min * mx

    safe_d = np.where(d > 0, d, 1)
    if cfg.dominant_channel == 0:
        # 30*(g-b)/d，负数加 180；astype(int32) 是向 0 截断
        h = (30.0 * (g - b) / safe_d).astype(np.int32)
        h = np.where(h < 0, h + 180, h)
    elif cfg.dominant_channel == 1:
        h = 60 + (30.0 * (b - r) / safe_d).astype(np.int32)
    else:
        h = 120 + (30.0 * (r - g) / safe_d).astype(np.int32)

    in1 = (h >= cfg.h1_min) & (h <= cfg.h1_max)
    if cfg.hue_two_ranges:
        in2 = (h >= cfg.h2_min) & (h <= cfg.h2_max)
    else:
        in2 = np.zeros_like(in1)
    ok &= in1 | in2
    return ok


def min_area_px(cfg: HsvConfig, width: int, height: int) -> int:
    total = width * height
    if cfg.min_area > 0:
        return cfg.min_area
    a = int(cfg.min_area_ratio * total)
    return max(16, a)


def detect(bgr: np.ndarray, cfg: HsvConfig, rgb565: bool = True,
           want: int = 64) -> tuple[np.ndarray, list[Detection]]:
    """返回 (mask, 检出列表)，检出按面积从大到小。"""
    mask = make_mask(bgr, cfg, rgb565=rgb565)
    h, w = mask.shape
    total = w * h
    min_area = min_area_px(cfg, w, h)
    max_area = int(cfg.max_area_ratio * total) if cfg.max_area_ratio > 0 else total

    n, labels, stats, centroids = cv2.connectedComponentsWithStats(
        mask.astype(np.uint8), connectivity=8)
    dets: list[Detection] = []
    for i in range(1, n):
        area = int(stats[i, cv2.CC_STAT_AREA])
        if area < min_area or area > max_area:
            continue
        x = int(stats[i, cv2.CC_STAT_LEFT])
        y = int(stats[i, cv2.CC_STAT_TOP])
        bw = int(stats[i, cv2.CC_STAT_WIDTH])
        bh = int(stats[i, cv2.CC_STAT_HEIGHT])
        dets.append(Detection(
            x=x, y=y, w=bw, h=bh,
            cx=int(centroids[i][0]), cy=int(centroids[i][1]),
            area=area,
            score=float(area) / float(bw * bh) if bw * bh else 0.0,
        ))
    dets.sort(key=lambda d: d.area, reverse=True)
    return mask, dets[:want]


def evaluate(images: list[np.ndarray], cfg: HsvConfig, rgb565: bool = True) -> dict:
    """无标签的批量检查：有多少图出框、平均候选数、平均前景像素。"""
    n = len(images)
    hit_imgs = 0
    total_dets = 0
    fg = 0
    for img in images:
        mask, dets = detect(img, cfg, rgb565=rgb565, want=64)
        hit_imgs += 1 if dets else 0
        total_dets += len(dets)
        fg += int(mask.sum())
    return {
        "images": n,
        "images_with_detection": hit_imgs,
        "avg_detections": total_dets / n if n else 0.0,
        "avg_foreground_pixels": fg / n if n else 0.0,
    }
