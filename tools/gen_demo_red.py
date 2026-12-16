#!/usr/bin/env python3
"""生成红色浮标的合成演示图（不是标定数据，只用来试调参工具）。"""

from __future__ import annotations

import os

import cv2
import numpy as np


def water(w: int, h: int, seed: int) -> np.ndarray:
    rng = np.random.default_rng(seed)
    base = np.empty((h, w, 3), np.float32)
    base[:] = (120, 92, 66)  # BGR，偏灰蓝的水
    n = rng.normal(0, 10, (h, w)).astype(np.float32)
    n = cv2.GaussianBlur(n, (0, 0), 4)
    n = cv2.GaussianBlur(n, (0, 0), 12)
    n /= max(1.0, float(np.std(n))) * 3.0
    for c in range(3):
        base[..., c] += n * (30, 28, 22)[c]
    return np.clip(base, 0, 255).astype(np.uint8)


def draw_buoy(img: np.ndarray, cx: int, cy: int, r: int) -> None:
    h, w = img.shape[:2]
    y0, y1 = max(0, cy - r - 5), min(h, cy + r + 5)
    x0, x1 = max(0, cx - r - 5), min(w, cx + r + 5)
    yy, xx = np.mgrid[y0:y1, x0:x1]
    dx = xx - cx
    dy = yy - cy
    d2 = dx * dx + dy * dy
    inside = d2 <= r * r
    if not inside.any():
        return

    # 简单的球体光照：左上亮、右下暗
    light = 1.05 - 0.35 * (dx / max(1, r)) - 0.30 * (dy / max(1, r))
    light = np.clip(light, 0.35, 1.25)
    base_rgb = np.array([220, 25, 20], np.float32)  # RGB
    patch = img[y0:y1, x0:x1].astype(np.float32)
    for c in range(3):
        patch[..., 2 - c][inside] = base_rgb[c] * light[inside]
    # 高光
    hl = (dx + r * 0.35) ** 2 + (dy + r * 0.40) ** 2 <= (r * 0.18) ** 2
    hl &= inside
    patch[hl] = 245
    img[y0:y1, x0:x1] = np.clip(patch, 0, 255).astype(np.uint8)


def add_label(img: np.ndarray, text: str) -> None:
    cv2.putText(img, text, (20, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                (255, 255, 255), 2, cv2.LINE_AA)


def main() -> None:
    out = os.path.join(os.path.dirname(__file__), "..", "samples")
    os.makedirs(out, exist_ok=True)
    w, h = 1502, 939

    cases = [
        ("red_near_synthetic.jpg", (520, 500, 110), 1),
        ("red_mid_synthetic.jpg", (1050, 360, 55), 2),
        ("red_far_synthetic.jpg", (300, 250, 28), 3),
    ]
    for name, (cx, cy, r), seed in cases:
        img = water(w, h, seed)
        # 水面反光
        rng = np.random.default_rng(seed + 100)
        for _ in range(120):
            x = int(rng.integers(0, w))
            y = int(rng.integers(0, h))
            cv2.circle(img, (x, y), int(rng.integers(1, 3)),
                       (int(rng.integers(170, 220)),) * 3, -1)
        draw_buoy(img, cx, cy, r)
        add_label(img, "SYNTHETIC - NOT CALIBRATION DATA")
        cv2.imwrite(os.path.join(out, name), img)
        print("wrote", os.path.join(out, name))

    # 负样本：只有水面 + 一个黄色浮球（不应被红色判据命中）
    img = water(w, h, 9)
    cv2.circle(img, (800, 520), 70, (40, 220, 235), -1)
    cv2.circle(img, (800, 520), 70, (20, 160, 180), 4)
    add_label(img, "SYNTHETIC NEGATIVE - NOT CALIBRATION DATA")
    cv2.imwrite(os.path.join(out, "red_negative_synthetic.jpg"), img)
    print("wrote", os.path.join(out, "red_negative_synthetic.jpg"))


if __name__ == "__main__":
    main()
