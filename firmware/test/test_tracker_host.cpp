// 目标跟踪/确认器测试：多个红色候选时不能跟着面积最大的那个乱跳
#include "buoy_track.hpp"

#include <cstdio>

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

static buoy::Detection det(int cx, int cy, int area)
{
    buoy::Detection d;
    d.cx = cx;
    d.cy = cy;
    d.area = area;
    d.x = cx - 10;
    d.y = cy - 10;
    d.w = 20;
    d.h = 20;
    d.score = 0.8f;
    return d;
}

int main()
{
    buoy::Confirmer conf;
    conf.config(3, 0.10f);
    conf.reset();
    buoy::Detection out;

    // 单目标：连续 3 帧确认
    buoy::Detection a = det(100, 100, 2000);
    CHECK(!conf.update(&a, 1, 320, out));
    a.cx = 105;
    CHECK(!conf.update(&a, 1, 320, out));
    a.cx = 110;
    CHECK(conf.update(&a, 1, 320, out));
    CHECK(out.cx == 110);
    CHECK(conf.hits() == 3);
    CHECK(conf.last_index() == 0);

    // 多目标：先建立 A 的轨迹，再让 B 面积更大、位置离 A 很远；
    // 跟踪器应继续跟上一帧的 A，而不是跳到面积更大的 B。
    conf.reset();
    buoy::Detection pair2[2] = {det(110, 100, 2200), det(210, 100, 2000)};
    CHECK(!conf.update(pair2, 2, 320, out));  // 无轨迹 → 取面积最大的 A(index0)
    CHECK(conf.hits() == 1);
    CHECK(conf.last_index() == 0);
    pair2[0] = det(215, 100, 2400);            // B 变成最大
    pair2[1] = det(112, 100, 2100);
    CHECK(!conf.update(pair2, 2, 320, out));
    CHECK(conf.last_index() == 1);             // 跟的是 A(index1)
    pair2[0] = det(220, 100, 2600);
    pair2[1] = det(114, 100, 2000);
    CHECK(conf.update(pair2, 2, 320, out));
    CHECK(out.cx == 114);   // 跟的是 A，不是面积更大的 B
    CHECK(conf.last_index() == 1);

    // 目标消失 2 帧后轨迹清空，再出现要重新凑 3 帧
    conf.reset();
    buoy::Detection t = det(50, 50, 1500);
    CHECK(!conf.update(&t, 1, 320, out));
    CHECK(!conf.update(nullptr, 0, 320, out));  // miss 1
    CHECK(conf.last_index() == -1);
    CHECK(!conf.update(nullptr, 0, 320, out));  // miss 2 → 清轨迹
    CHECK(!conf.update(&t, 1, 320, out));       // 重新开始，hits=1
    CHECK(conf.hits() == 1);
    CHECK(!conf.update(&t, 1, 320, out));
    CHECK(conf.update(&t, 1, 320, out));
    CHECK(out.cx == 50);

    // 面积突变（比例超出 0.5~2.0）不算同一目标
    conf.reset();
    buoy::Detection big = det(100, 100, 2000);
    CHECK(!conf.update(&big, 1, 320, out));
    buoy::Detection tiny = det(100, 100, 500);  // 0.25 倍
    CHECK(!conf.update(&tiny, 1, 320, out));
    CHECK(conf.hits() == 1);  // 重新起轨迹

    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
