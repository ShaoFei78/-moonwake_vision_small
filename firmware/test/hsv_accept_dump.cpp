// 把全部 65536 种 RGB565 颜色的判据结果导出成 1 个字节/颜色：
//   bit0 = 红色默认配置是否接受
//   bit1 = 绿色旧配置是否接受
// 供 tools/test_hsv_cross.py 与 Python 版逐色比对。
#include "buoy_hsv.hpp"

#include <cstdio>

int main()
{
    const buoy::HsvConfig red = buoy::HsvConfig::red_default();
    const buoy::HsvConfig green = buoy::HsvConfig::green_legacy();
    for (int v = 0; v < 65536; ++v) {
        const int r5 = (v >> 11) & 31;
        const int g6 = (v >> 5) & 63;
        const int b5 = v & 31;
        const int r = (r5 << 3) | (r5 >> 2);
        const int g = (g6 << 2) | (g6 >> 4);
        const int b = (b5 << 3) | (b5 >> 2);
        const int bits = (buoy::hsv_accept<0>(r, g, b, red) ? 1 : 0) |
                         (buoy::hsv_accept<1>(r, g, b, green) ? 2 : 0);
        std::putchar('0' + bits);
    }
    return 0;
}
