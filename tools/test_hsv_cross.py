"""C++ 设备端判据 vs Python 调参工具：全部 65536 种 RGB565 颜色逐色比对。"""
import sys

import numpy as np

from hsv_core import HsvConfig, make_mask


def main(dump_path: str) -> None:
    cpp = open(dump_path, "rb").read()
    assert len(cpp) == 65536, len(cpp)

    v = np.arange(65536, dtype=np.int32).reshape(256, 256)
    r5 = (v >> 11) & 31
    g6 = (v >> 5) & 63
    b5 = v & 31
    r = (r5 << 3) | (r5 >> 2)
    g = (g6 << 2) | (g6 >> 4)
    b = (b5 << 3) | (b5 >> 2)
    img = np.stack([b, g, r], axis=-1).astype(np.uint8)

    mr = make_mask(img, HsvConfig(), rgb565=False)
    mg = make_mask(img, HsvConfig.green_legacy(), rgb565=False)
    py = ((mr.astype(np.uint8)) | (mg.astype(np.uint8) << 1)).ravel() + 48
    py_bytes = py.astype(np.uint8).tobytes()

    diff = [i for i in range(65536) if cpp[i] != py_bytes[i]]
    assert not diff, f"有 {len(diff)} 个颜色不一致，首个索引 {diff[0]} (0x{diff[0]:04X})"
    print(f"65536 种 RGB565 颜色逐色一致：红接受 {int(mr.sum())}，绿接受 {int(mg.sum())}")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "build/hsv_accept_dump.txt")
