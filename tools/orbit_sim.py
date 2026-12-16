#!/usr/bin/env python3
"""恒定方位偏置绕行的几何检查（理想航向环、恒定前进速度）。

协议 v2.9 的 TRACK 角度 = β - offset 时，船头会比“指向浮标”的方向
再偏 offset。把浮标放在原点，设船到浮标的距离为 R，航向累计转过 Δψ，
则（理想航向环、恒定前进速度）：

    R(Δψ) = R0 * exp(-Δψ * cot(offset))

    offset = 90° → cot=0 → R 保持不变（真正的切线绕行）
    offset < 90° → R 按指数缩小（向内的螺旋，最终撞上浮标）
    offset > 90° → R 增大（向外走）

这个脚本只是把上面的公式打印成数字，方便判断 40° 这种偏置是否合适。
真实航向环有延迟、速度也会变，但“40° 会快速螺旋向内”的结论不变。
"""

import math

R0_M = 8.5  # 协议测试帧里的示例距离；只是用来说明量级
OFFSETS_DEG = (40, 60, 70, 80, 85, 90)


def radius_after(R0: float, offset_deg: float, turn_deg: float) -> float:
    if offset_deg == 90:
        return R0
    turn = math.radians(turn_deg)
    cot = 1.0 / math.tan(math.radians(offset_deg))
    return R0 * math.exp(-turn * cot)


def main() -> None:
    print(f"初始距离 R0 = {R0_M:.1f} m；表格是“航向累计转过”不同角度后的距离\n")
    header = "offset | " + " | ".join(f"Δψ={a:>3}°" for a in (90, 180, 270, 350))
    print(header)
    print("-" * len(header))
    for off in OFFSETS_DEG:
        vals = " | ".join(f"{radius_after(R0_M, off, a):8.2f}" for a in (90, 180, 270, 350))
        print(f"{off:>5}° | {vals}")

    print("\noffset=40° 时，距离缩到以下值所需的航向累计转角：")
    cot = 1.0 / math.tan(math.radians(40))
    for r in (2.0, 1.0, 0.5, 0.1, 0.01):
        turn = math.log(R0_M / r) / cot
        print(f"  R={r:>5.2f} m → Δψ={math.degrees(turn):6.1f}°")

    print("\n结论：")
    print("  - offset=40° 在转满 350° 前距离已缩到毫米级，无法完成一圈。")
    print("  - 想让船保持在固定距离，名义偏置应该是 90°；")
    print("    要控制绕行半径，需要再用 distance_cm（或像素尺寸估距）做半径反馈。")
    print("  - 如果 40° 是你们有意设计的“先靠近再绕”，需要明确切换时机和半径反馈，")
    print("    否则状态机按 350° 判完成时船可能已经撞上浮标。")


if __name__ == "__main__":
    main()
