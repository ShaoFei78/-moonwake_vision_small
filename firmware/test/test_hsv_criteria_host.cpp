// PC 端测试：验证设备端 hsv_accept<DOM>() 的红色/绿色/蓝色判据。
// 编译命令见 workspace 的 Makefile：make test-hsv
#include "buoy_hsv.hpp"

#include <cstdio>

using buoy::HsvConfig;

static int g_fail = 0;
static int g_pass = 0;

#define CHECK(cond)                                                     \
    do {                                                                \
        if (cond) {                                                     \
            ++g_pass;                                                   \
        } else {                                                        \
            ++g_fail;                                                   \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); \
        }                                                               \
    } while (0)

int main()
{
    const HsvConfig red = HsvConfig::red_default();

    // 红色默认：R 最大 + H∈[0,10] ∪ [170,180] + S≥70 + V≥50
    CHECK(buoy::hsv_accept<0>(255, 0, 0, red));       // 纯红，H=0
    CHECK(buoy::hsv_accept<0>(255, 20, 0, red));      // 略偏橙，H=2
    CHECK(buoy::hsv_accept<0>(255, 0, 20, red));      // 略偏洋红，H=178
    CHECK(!buoy::hsv_accept<0>(255, 0, 255, red));    // 洋红，H=150 → 不在两段内
    CHECK(!buoy::hsv_accept<0>(255, 128, 0, red));    // 橙，H=15 → 不在 [0,10]
    CHECK(!buoy::hsv_accept<0>(255, 0, 128, red));    // 粉，H=165 → 不在 [170,180]
    CHECK(!buoy::hsv_accept<0>(0, 255, 0, red));      // 绿，不是 R 最大
    CHECK(!buoy::hsv_accept<0>(0, 0, 255, red));      // 蓝，不是 R 最大
    CHECK(!buoy::hsv_accept<0>(255, 255, 0, red));    // 黄，H=30
    CHECK(!buoy::hsv_accept<0>(255, 255, 255, red));  // 白，d=0

    // V / S 门槛
    CHECK(buoy::hsv_accept<0>(60, 0, 0, red));        // V=60 ≥ 50
    CHECK(!buoy::hsv_accept<0>(40, 0, 0, red));       // V=40 < 50
    CHECK(!buoy::hsv_accept<0>(200, 160, 160, red));  // S≈51 < 70
    CHECK(buoy::hsv_accept<0>(200, 100, 100, red));   // S≈127 ≥ 70

    // 绿色旧参数必须保持原来的行为
    const HsvConfig green = HsvConfig::green_legacy();
    CHECK(buoy::hsv_accept<1>(0, 255, 0, green));     // 纯绿，H=60
    CHECK(buoy::hsv_accept<1>(50, 255, 100, green));  // 偏青的绿
    CHECK(!buoy::hsv_accept<1>(255, 0, 0, green));    // 红
    CHECK(!buoy::hsv_accept<1>(0, 255, 255, green));  // 青，H=90 > 80
    CHECK(!buoy::hsv_accept<1>(255, 255, 0, green));  // 黄，H=30 < 35

    // 蓝色通道（通用性检查，不是本任务当前配置）
    HsvConfig blue = HsvConfig::red_default();
    blue.dominant_channel = 2;
    blue.h1_min = 90;
    blue.h1_max = 150;
    blue.hue_two_ranges = false;
    CHECK(buoy::hsv_accept<2>(0, 0, 255, blue));      // 纯蓝，H=120
    CHECK(buoy::hsv_accept<2>(0, 255, 255, blue));    // 青，H=90
    CHECK(!buoy::hsv_accept<2>(255, 0, 0, blue));     // 红

    // H 公式的除法必须向 0 截断（C++ 整数语义），这是和 Python 调参工具对齐的关键。
    // (255,0,90): d=255, 30*(0-90)/255 = -10.588
    //   C++ 向 0 截断 = -10 → +180 = 170，落在 [170,180] → 接受
    //   若按 Python // 向下取整 = -11 → +180 = 169 → 会被误判为拒绝
    CHECK(buoy::hsv_accept<0>(255, 0, 90, red));
    // (255,0,128): H=-15 → 165，拒绝
    CHECK(!buoy::hsv_accept<0>(255, 0, 128, red));

    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
