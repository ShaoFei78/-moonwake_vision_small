// VisionCore host 测试：HSV 候选 → 目标跟踪/确认 → 方位角/距离 → 通道配对/排除。
#include <cstdio>

#include "boat_vision_core.hpp"

using boat::CameraModel;
using boat::ChannelObservation;
using boat::ChannelPairConfig;
using boat::MissionPhase;
using boat::TargetObservation;
using boat::VisionCore;

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond)                                                           \
    do {                                                                      \
        if (cond) {                                                           \
            ++g_pass;                                                         \
        } else {                                                              \
            ++g_fail;                                                         \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
        }                                                                     \
    } while (0)

static buoy::Detection make_det(int cx, int cy, int area, int h, float score = 0.8f)
{
    buoy::Detection d;
    d.cx = cx;
    d.cy = cy;
    d.area = area;
    d.h = h;
    d.w = h;
    d.x = cx - h / 2;
    d.y = cy - h / 2;
    d.score = score;
    return d;
}

static CameraModel make_camera()
{
    CameraModel cam;
    cam.width = 320;
    cam.height = 240;
    cam.horizontal_fov_deg = 60.0f;
    cam.object_height_cm = 10.0f;  // 为测距离而设；实际要标定
    return cam;
}

static void test_target_observation()
{
    VisionCore v;
    v.init(make_camera(), 1, 0.10f, ChannelPairConfig{});

    buoy::Detection d = make_det(160, 120, 2000, 50);
    TargetObservation tgt;
    ChannelObservation ch;
    const bool any = v.update(&d, 1, 100, MissionPhase::kOutbound, &tgt, &ch);

    CHECK(any);
    CHECK(v.target_confirmed());
    CHECK(tgt.visible);
    CHECK(tgt.bearing_ddeg == 0);
    CHECK(tgt.distance_cm == 55);  // f=277.13, 10cm/50px
    CHECK(tgt.confidence == 80);
    CHECK(tgt.timestamp_ms == 100);
    CHECK(v.target_index() == 0);
    CHECK(v.hits() == 1);
    CHECK(!v.channel_found());
    CHECK(!ch.visible);
    CHECK(ch.timestamp_ms == 100);
}

static void test_target_channel_exclusion()
{
    VisionCore v;
    v.init(make_camera(), 1, 0.10f, ChannelPairConfig{});

    // 第一帧：目标在中间(index0)，左右通道浮漂在两侧(index1/index2)
    buoy::Detection f1[3] = {
        make_det(160, 120, 2000, 40),
        make_det(60, 120, 1000, 20),
        make_det(260, 120, 1000, 20),
    };
    TargetObservation tgt;
    ChannelObservation ch;
    CHECK(v.update(f1, 3, 100, MissionPhase::kOrbit, &tgt, &ch));
    CHECK(v.target_index() == 0);
    CHECK(ch.visible && ch.symmetric);
    CHECK(v.pair().left_index == 1 && v.pair().right_index == 2);

    // 第二帧：右侧通道浮漂反而最大；跟踪器仍跟中间目标(index1)
    buoy::Detection f2[3] = {
        make_det(60, 120, 2000, 20),   // L
        make_det(160, 120, 2000, 40),  // 目标
        make_det(260, 120, 1000, 20),  // R
    };
    CHECK(v.update(f2, 3, 150, MissionPhase::kOrbit, &tgt, &ch));
    CHECK(v.target_index() == 1);
    CHECK(ch.visible && ch.symmetric);
    CHECK(v.pair().left_index == 0 && v.pair().right_index == 2);
    CHECK(ch.midpoint_bearing_ddeg == 0);

    // 盲转阶段（目标暂时丢失）仍要排除中间目标，不能把浮标当成通道浮漂
    CHECK(v.update(f2, 3, 175, MissionPhase::kOrbitBlind, &tgt, &ch));
    CHECK(v.target_index() == 1);
    CHECK(ch.visible && ch.symmetric);
    CHECK(v.pair().left_index == 0 && v.pair().right_index == 2);

    // 返航阶段不排除目标：左右目标可被算进通道对（这是有意行为）
    CHECK(v.update(f2, 3, 200, MissionPhase::kReturn, &tgt, &ch));
    CHECK(v.target_index() == 1);
    CHECK(ch.visible);
    CHECK(!ch.symmetric);  // 左通道 + 中间目标，中点偏左
    CHECK(v.pair().left_index == 0 && v.pair().right_index == 1);
}

static void test_unconfirmed_target_and_no_candidates()
{
    VisionCore v;
    v.init(make_camera(), 3, 0.10f, ChannelPairConfig{});

    buoy::Detection f[3] = {
        make_det(60, 120, 2000, 20),
        make_det(160, 120, 2000, 40),
        make_det(260, 120, 1000, 20),
    };
    TargetObservation tgt;
    ChannelObservation ch;
    CHECK(v.update(f, 3, 100, MissionPhase::kOutbound, &tgt, &ch));
    CHECK(!v.target_confirmed());
    CHECK(v.hits() == 1);
    CHECK(!tgt.visible);
    CHECK(v.target_index() == 0);
    CHECK(ch.visible);

    CHECK(!v.update(nullptr, 0, 200, MissionPhase::kOutbound, &tgt, &ch));
    CHECK(!v.target_confirmed());
    CHECK(v.target_index() == -1);
    CHECK(!tgt.visible);
    CHECK(tgt.timestamp_ms == 200);
    CHECK(!ch.visible);
    CHECK(ch.timestamp_ms == 200);
}

int main()
{
    test_target_observation();
    test_target_channel_exclusion();
    test_unconfirmed_target_and_no_candidates();

    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
