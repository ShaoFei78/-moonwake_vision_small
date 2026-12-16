"""PC 端 HSV 判据测试：确保 hsv_core.py 与设备端 hsv_accept 一致。"""
import numpy as np

from hsv_core import HsvConfig, detect, make_mask, quantize_rgb565


def one(b, g, r, cfg, rgb565=False):
    img = np.array([[[b, g, r]]], dtype=np.uint8)
    return bool(make_mask(img, cfg, rgb565=rgb565)[0, 0])


def main():
    red = HsvConfig()
    checks = []

    # 与 firmware/test/test_hsv_criteria_host.cpp 同一组用例
    checks += [
        ("纯红", one(0, 0, 255, red)),
        ("略偏橙红", one(0, 20, 255, red)),
        ("略偏洋红", one(20, 0, 255, red)),
        ("洋红H150拒绝", not one(255, 0, 255, red)),
        ("橙H15拒绝", not one(0, 128, 255, red)),
        ("粉H165拒绝", not one(128, 0, 255, red)),
        ("绿拒绝", not one(0, 255, 0, red)),
        ("蓝拒绝", not one(255, 0, 0, red)),
        ("黄拒绝", not one(0, 255, 255, red)),
        ("白拒绝", not one(255, 255, 255, red)),
        ("暗红V60接受", one(0, 0, 60, red)),
        ("暗红V40拒绝", not one(0, 0, 40, red)),
        ("低饱和拒绝", not one(160, 160, 200, red)),
        ("中饱和接受", one(100, 100, 200, red)),
    ]

    green = HsvConfig.green_legacy()
    checks += [
        ("绿旧参数纯绿", one(0, 255, 0, green)),
        ("绿旧参数红拒绝", not one(0, 0, 255, green)),
        ("绿旧参数青拒绝", not one(255, 255, 0, green)),
        ("绿旧参数黄拒绝", not one(0, 255, 255, green)),
    ]

    # 向 0 截断的边界：R=255, B=90, d=255 → H=170 接受（floor 会变 169 被拒）
    checks.append(("H=170 截断边界", one(90, 0, 255, red)))

    failed = [name for name, ok in checks if not ok]
    assert not failed, f"失败：{failed}"

    # RGB565 量化：设备端看到的是 5/6/5 位展开后的值
    q = quantize_rgb565(np.array([[[0, 100, 100]]], dtype=np.uint8))[0, 0]
    assert (q[0], q[1], q[2]) == (0, 101, 99), q
    q = quantize_rgb565(np.array([[[0, 0, 255]]], dtype=np.uint8))[0, 0]
    assert tuple(int(x) for x in q) == (0, 0, 255), q

    # 合成图：320x240 水面 + 红色圆，默认红色参数应检出 1 个
    img = np.zeros((240, 320, 3), np.uint8)
    img[:] = (120, 90, 60)  # BGR 水面
    yy, xx = np.mgrid[:240, :320]
    disk = (xx - 160) ** 2 + (yy - 120) ** 2 <= 22 ** 2
    img[disk] = (0, 0, 220)
    mask, dets = detect(img, red, rgb565=True)
    assert mask.sum() > 1000, mask.sum()
    assert len(dets) == 1, len(dets)
    d = dets[0]
    assert abs(d.cx - 160) <= 2 and abs(d.cy - 120) <= 2, d

    print(f"{len(checks) + 3} 项检查通过；合成图检出框 {d.x},{d.y},{d.w},{d.h} "
          f"面积 {d.area} 填充率 {d.score:.2f}")


if __name__ == "__main__":
    main()
