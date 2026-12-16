// 通道左右浮漂配对测试（合成候选框，不需要相机）
#include "boat_channel.hpp"

#include <cstdio>

using boat::ChannelPair;
using boat::ChannelPairConfig;

static int g_fail = 0;
static int g_pass = 0;

#define CHECK(cond)                                                    \
    do {                                                               \
        if (cond) {                                                    \
            ++g_pass;                                                  \
        } else {                                                       \
            ++g_fail;                                                  \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); \
        }                                                              \
    } while (0)

static buoy::Detection det(int cx, int cy, int w, int h, int area, float score = 0.9f)
{
    buoy::Detection d;
    d.cx = cx;
    d.cy = cy;
    d.w = w;
    d.h = h;
    d.x = cx - w / 2;
    d.y = cy - h / 2;
    d.area = area;
    d.score = score;
    return d;
}

static void test_basic()
{
    const buoy::Detection dets[2] = {
        det(100, 120, 40, 40, 1600),
        det(220, 120, 40, 40, 1600),
    };
    ChannelPairConfig cfg;
    ChannelPair p;
    CHECK(boat::find_channel_pair(dets, 2, 320, 240, -1, cfg, &p));
    CHECK(p.visible);
    CHECK(p.left_index == 0 && p.right_index == 1);
    CHECK(p.midpoint_x == 160 && p.midpoint_y == 120);
    CHECK(p.symmetric);
    CHECK(!p.close);
    CHECK(p.average_height_ratio > 0.16f && p.average_height_ratio < 0.17f);

    // 中点偏到 120，超出 0.08×320=25.6 px → 不对称
    const buoy::Detection off[2] = {
        det(40, 120, 40, 40, 1600),
        det(200, 120, 40, 40, 1600),
    };
    CHECK(boat::find_channel_pair(off, 2, 320, 240, -1, cfg, &p));
    CHECK(!p.symmetric);

    // 面积差太大
    const buoy::Detection size_bad[2] = {
        det(100, 120, 40, 40, 1600),
        det(220, 120, 20, 20, 400),
    };
    CHECK(!boat::find_channel_pair(size_bad, 2, 320, 240, -1, cfg, &p));

    // 垂直位置差太大
    const buoy::Detection y_bad[2] = {
        det(100, 80, 40, 40, 1600),
        det(220, 160, 40, 40, 1600),
    };
    CHECK(!boat::find_channel_pair(y_bad, 2, 320, 240, -1, cfg, &p));

    // 水平间距太小
    const buoy::Detection gap_bad[2] = {
        det(150, 120, 10, 40, 400),
        det(170, 120, 10, 40, 400),
    };
    CHECK(!boat::find_channel_pair(gap_bad, 2, 320, 240, -1, cfg, &p));

    // 排除中间浮标后，剩下左右两个通道浮漂
    const buoy::Detection with_mid[3] = {
        det(160, 80, 60, 60, 3000),   // 中间浮标
        det(100, 120, 40, 40, 1600),
        det(220, 120, 40, 40, 1600),
    };
    ChannelPair p_no_exclude;
    CHECK(boat::find_channel_pair(with_mid, 3, 320, 240, -1, cfg, &p_no_exclude));
    CHECK(!(p_no_exclude.left_index == 1 && p_no_exclude.right_index == 2));
    CHECK(boat::find_channel_pair(with_mid, 3, 320, 240, 0, cfg, &p));
    CHECK(p.left_index == 1 && p.right_index == 2);
    CHECK(p.midpoint_x == 160);
    CHECK(p.symmetric);
}

static void test_close_and_best_pair()
{
    ChannelPairConfig cfg;
    const buoy::Detection near[2] = {
        det(100, 120, 80, 80, 6400),
        det(220, 120, 80, 80, 6400),
    };
    ChannelPair p;
    CHECK(boat::find_channel_pair(near, 2, 320, 240, -1, cfg, &p));
    CHECK(!p.close);  // cfg.close_height_ratio=0，不启用

    cfg.close_height_ratio = 0.25f;  // 平均框高/图高 = 80/240 = 0.333
    CHECK(boat::find_channel_pair(near, 2, 320, 240, -1, cfg, &p));
    CHECK(p.close);

    // 两组候选，取面积更大的一对
    const buoy::Detection four[4] = {
        det(100, 100, 40, 40, 1600),
        det(220, 100, 40, 40, 1600),
        det(80, 180, 30, 30, 900),
        det(240, 180, 30, 30, 900),
    };
    CHECK(boat::find_channel_pair(four, 4, 320, 240, -1, cfg, &p));
    CHECK(p.left_index == 0 && p.right_index == 1);
    CHECK(p.average_area > 1500.0f && p.average_area < 1700.0f);
}

int main()
{
    test_basic();
    test_close_and_best_pair();
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
