// 软件在环：ControlCore（真实控制代码）+ 假下位机闭环，跑完整个任务。
//
// 假下位机每 50 ms 回状态帧、按 TRACK 命令积分航向、echo 序号；
// 假视觉始终给“目标可见 + 通道对称”。状态机应该：
//   OUTBOUND → ORBIT → 转满 350° → STOP_HANDSHAKE → DONE。
#include <array>
#include <cstdio>
#include <cstdint>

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

struct FakeLower {
    bool auto_mode = true;
    bool armed = true;
    int16_t heading_ddeg = 0;
    uint8_t echo_seq = 0;
    bool cmd_executed = false;
    int track_ticks = 0;
    int hold_ticks = 0;
    int stop_ticks = 0;

    void apply(const Command &c)
    {
        if (!auto_mode) {
            return;
        }
        if (c.mode == Mode::kTrack) {
            if (c.speed_pct == 0) {
                ++stop_ticks;
                if (stop_ticks >= 3) {
                    auto_mode = false;  // 模拟飞手接管/下位机退出 AUTO
                }
            } else {
                ++track_ticks;
                const int step = 15;  // 1.5°/50ms = 30°/s
                if (c.angle_ddeg < 0) {
                    heading_ddeg = static_cast<int16_t>((heading_ddeg - step + 3600) % 3600);
                } else if (c.angle_ddeg > 0) {
                    heading_ddeg = static_cast<int16_t>((heading_ddeg + step) % 3600);
                }
            }
        } else if (c.mode == Mode::kHold) {
            ++hold_ticks;
        } else if (c.mode == Mode::kStop) {
            auto_mode = false;
            armed = false;
        }
        echo_seq = c.seq;
        cmd_executed = true;
    }

    State state(uint8_t seq) const
    {
        State st;
        st.seq = seq;
        st.auto_mode = auto_mode;
        st.armed = armed;
        st.heading_ddeg = heading_ddeg;
        st.battery_v10 = 121;
        st.cmd_executed = cmd_executed;
        st.echo_seq = echo_seq;
        return st;
    }
};

static void test_full_mission()
{
    ControlCore core;
    FakeLower lower;
    uint32_t now = 1000;
    uint8_t state_seq = 0;
    int loop = 0;
    bool done = false;
    bool saw_orbit = false;
    bool saw_stop_handshake = false;
    MissionPhase prev_phase = core.phase();
    Command last_cmd{};

    for (; loop < 1000; ++loop) {
        const State st = lower.state(state_seq++);
        auto frame = make_state_frame(st);
        core.feed_uart(frame.data(), static_cast<int>(frame.size()), now);

        TargetObservation tgt;
        tgt.visible = true;
        tgt.bearing_ddeg = 0;
        tgt.distance_cm = 150;  // 在默认 200 cm 开始阈值内
        tgt.confidence = 80;
        tgt.timestamp_ms = now;

        ChannelObservation ch;
        ch.visible = true;
        ch.symmetric = true;
        ch.close = true;
        ch.midpoint_bearing_ddeg = 0;
        ch.timestamp_ms = now;

        core.set_vision(tgt, ch);

        Command cmd;
        if (!core.tick(now, &cmd)) {
            done = true;
            break;
        }

        const MissionPhase phase = core.phase();
        if (phase != prev_phase) {
            if (phase == MissionPhase::kOrbit) {
                saw_orbit = true;
            }
            if (phase == MissionPhase::kStopHandshake) {
                saw_stop_handshake = true;
            }
            prev_phase = phase;
        }

        lower.apply(cmd);
        last_cmd = cmd;
        now += 50;
    }

    CHECK(done);
    CHECK(core.phase() == MissionPhase::kDone);
    CHECK(saw_orbit);
    CHECK(saw_stop_handshake);
    CHECK(lower.track_ticks > 0);
    CHECK(lower.stop_ticks >= 3);
    CHECK(!lower.auto_mode);
    CHECK(core.command_reject_count() == 0);
    CHECK(core.mission().heading_accumulated_ddeg() <= -1800 ||
          core.mission().heading_accumulated_ddeg() >= 1800);
    CHECK(last_cmd.mode == Mode::kTrack);
    CHECK(last_cmd.speed_pct == 0);
    CHECK(loop < 600);  // 180° / 1.5° 每拍 ≈ 120 拍，留足余量
}

int main()
{
    test_full_mission();

    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
