// ControlCore 的 host 测试：用真实状态帧字节流 + 假视觉观测跑 50 ms 胶水层。
#include <array>
#include <cstdio>
#include <cstdint>
#include <vector>

#include "boat_control_core.hpp"

using namespace boat;
using boat::v2::Command;
using boat::v2::Mode;
using boat::v2::State;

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

static std::array<uint8_t, 16> make_state_frame(const State &st)
{
    std::array<uint8_t, 16> f{};
    f[0] = 0xA5;
    f[1] = 0x5A;
    f[2] = 0x02;
    f[3] = 0x02;
    f[4] = st.seq;
    f[5] = (st.armed ? 0x01 : 0) | (st.fault ? 0x02 : 0) |
           (st.estop ? 0x04 : 0) | (st.auto_mode ? 0x08 : 0);
    f[6] = static_cast<uint8_t>(st.mode);
    f[7] = 0;
    f[8] = static_cast<uint8_t>(st.heading_ddeg & 0xFF);
    f[9] = static_cast<uint8_t>((st.heading_ddeg >> 8) & 0xFF);
    f[10] = static_cast<uint8_t>(st.yaw_rate_ddeg_s & 0xFF);
    f[11] = static_cast<uint8_t>((st.yaw_rate_ddeg_s >> 8) & 0xFF);
    f[12] = st.battery_v10;
    f[13] = st.cmd_executed ? 0x01 : 0;
    f[14] = st.echo_seq;
    f[15] = v2::crc8(f.data(), 15);
    return f;
}

static void feed_state(ControlCore &core, const State &st, uint32_t now_ms)
{
    auto f = make_state_frame(st);
    core.feed_uart(f.data(), static_cast<int>(f.size()), now_ms);
}

static State auto_state(uint8_t echo = 0)
{
    State st;
    st.auto_mode = true;
    st.armed = true;
    st.heading_ddeg = 0;
    st.battery_v10 = 121;
    st.cmd_executed = true;
    st.echo_seq = echo;
    return st;
}

static void test_boot_and_outbound()
{
    ControlCore core;
    Command cmd{};

    // 上电：还没有状态帧，链路超时 → LINK_LOST，但仍发 HOLD
    CHECK(core.tick(0, &cmd));
    CHECK(core.phase() == MissionPhase::kLinkLost);
    CHECK(core.link_lost());
    CHECK(cmd.mode == Mode::kHold);
    CHECK(cmd.speed_pct == 0);
    CHECK(cmd.seq == 0);

    // 收到 AUTO + 解锁，状态新鲜 → OUTBOUND
    feed_state(core, auto_state(0), 100);
    CHECK(core.state_frames() == 1);
    CHECK(core.auto_active());

    CHECK(core.tick(150, &cmd));
    CHECK(core.phase() == MissionPhase::kOutbound);
    CHECK(cmd.mode == Mode::kHold);
    CHECK(cmd.speed_pct == 30);
    CHECK(cmd.seq == 1);
}

static void test_orbit_and_target_stale()
{
    ControlCore core;
    MissionConfig cfg;
    cfg.blind_orbit_enabled = false;  // 本测试专门测视觉过期后的 TARGET_HOLD
    cfg.start_orbit_distance_cm = 0;
    core.mission().set_config(cfg);
    Command cmd{};

    feed_state(core, auto_state(0), 100);
    CHECK(core.tick(150, &cmd));

    TargetObservation tgt;
    tgt.visible = true;
    tgt.bearing_ddeg = 0;
    tgt.distance_cm = 850;
    tgt.confidence = 80;
    tgt.timestamp_ms = 150;
    core.set_vision(tgt, ChannelObservation{});

    CHECK(core.tick(200, &cmd));
    CHECK(core.phase() == MissionPhase::kOrbit);
    CHECK(cmd.mode == Mode::kTrack);
    CHECK(cmd.angle_ddeg == -900);  // 0 − θ_cam(0) − 90° 偏置
    CHECK(cmd.speed_pct == 30);
    CHECK(core.last_target_visible());

    // 目标时间戳超过 250 ms → 降级为不可见 → TARGET_HOLD
    CHECK(core.tick(500, &cmd));
    CHECK(core.phase() == MissionPhase::kTargetHold);
    CHECK(cmd.mode == Mode::kHold);
    CHECK(!core.last_target_visible());
}

static void test_echo_stall_and_command_reject()
{
    ControlCore core;
    Command cmd{};

    feed_state(core, auto_state(0), 100);
    CHECK(core.tick(150, &cmd));

    TargetObservation tgt;
    tgt.visible = true;
    tgt.bearing_ddeg = 0;
    tgt.distance_cm = 150;  // 在默认 200 cm 开始阈值内
    tgt.confidence = 80;
    tgt.timestamp_ms = 150;
    core.set_vision(tgt, ChannelObservation{});
    CHECK(core.tick(200, &cmd));
    CHECK(core.phase() == MissionPhase::kOrbit);

    // 连续 6 个状态帧 echo 不前进；AUTO + 无故障
    for (int i = 0; i < 6; ++i) {
        feed_state(core, auto_state(0), static_cast<uint32_t>(210 + i * 10));
    }
    CHECK(core.command_reject_count() == 1);
    CHECK(core.phase() == MissionPhase::kCommandReject);

    CHECK(core.tick(300, &cmd));
    CHECK(cmd.mode == Mode::kHold);
    CHECK(cmd.speed_pct == 0);

    // 后续再触发也不会重复计数/重复降级
    for (int i = 0; i < 6; ++i) {
        feed_state(core, auto_state(0), static_cast<uint32_t>(400 + i * 10));
    }
    CHECK(core.command_reject_count() == 1);
    CHECK(core.phase() == MissionPhase::kCommandReject);
}

static void test_link_lost_and_recover()
{
    ControlCore core;
    Command cmd{};

    feed_state(core, auto_state(0), 100);
    CHECK(core.tick(150, &cmd));
    CHECK(core.phase() == MissionPhase::kOutbound);

    // 500 ms 没收到状态帧 → LINK_LOST
    CHECK(core.tick(700, &cmd));
    CHECK(core.phase() == MissionPhase::kLinkLost);
    CHECK(core.link_lost());
    CHECK(cmd.mode == Mode::kHold);

    // 状态帧回来 → 从 OUTBOUND 重新开始
    feed_state(core, auto_state(0), 800);
    CHECK(core.tick(850, &cmd));
    CHECK(!core.link_lost());
    CHECK(core.phase() == MissionPhase::kOutbound);
}

static void test_byte_stream_and_multi_frame()
{
    ControlCore core;
    Command cmd{};

    std::array<uint8_t, 16> f = make_state_frame(auto_state(0));  // echo=0，建立基准
    auto f2 = f;
    f2[4] = static_cast<uint8_t>(f2[4] + 1);   // seq 递增
    f2[15] = v2::crc8(f2.data(), 15);

    std::vector<uint8_t> data;
    data.insert(data.end(), {0x00, 0xFF, 0xA5, 0x11});  // 噪声/假同步
    data.insert(data.end(), f.begin(), f.end());
    data.insert(data.end(), f2.begin(), f2.end());       // 两帧连在一起

    core.feed_uart(data.data(), static_cast<int>(data.size()), 100);
    CHECK(core.state_frames() == 2);
    CHECK(core.phase() == MissionPhase::kStandby);

    CHECK(core.tick(150, &cmd));
    CHECK(core.phase() == MissionPhase::kOutbound);
}

static void test_emergency_stop()
{
    ControlCore core;
    Command cmd{};

    feed_state(core, auto_state(0), 100);
    CHECK(core.tick(150, &cmd));
    CHECK(core.phase() == MissionPhase::kOutbound);

    core.request_emergency_stop();
    CHECK(core.tick(200, &cmd));
    CHECK(core.phase() == MissionPhase::kEmergencyStop);
    CHECK(cmd.mode == Mode::kStop);

    // 下位机收到 STOP 后退出 AUTO → mission 认为停机完成，停止发送
    State manual;
    manual.auto_mode = false;
    manual.armed = false;
    manual.cmd_executed = true;
    feed_state(core, manual, 250);
    CHECK(!core.tick(300, &cmd));
    CHECK(core.phase() == MissionPhase::kDone);
    CHECK(!core.tick(350, &cmd));
}

int main()
{
    test_boot_and_outbound();
    test_orbit_and_target_stale();
    test_echo_stall_and_command_reject();
    test_link_lost_and_recover();
    test_byte_stream_and_multi_frame();
    test_emergency_stop();

    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
