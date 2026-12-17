// PC 端任务状态机测试：假状态帧 + 假视觉观测，跑完整个任务流程。
#include "boat_mission.hpp"

#include <cstdio>

using boat::ChannelObservation;
using boat::HeadingAccumulator;
using boat::Mission;
using boat::MissionConfig;
using boat::MissionPhase;
using boat::TargetObservation;
using boat::v2::Command;
using boat::v2::Mode;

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

static boat::v2::State make_state(uint8_t seq, bool auto_mode, bool armed,
                                  int16_t heading, bool fault = false,
                                  bool estop = false)
{
    boat::v2::State s;
    s.seq = seq;
    s.auto_mode = auto_mode;
    s.armed = armed;
    s.heading_ddeg = heading;
    s.fault = fault;
    s.estop = estop;
    return s;
}

// 状态机吐出来的每条命令都必须是合法 v2 帧（角度/速度/标志都在范围内）
static void check_encodable(const Command &c)
{
    uint8_t buf[16];
    CHECK(boat::v2::encode_command(c, buf));
}

struct Rig {
    Mission m;
    uint32_t now = 1000;
    uint8_t seq = 0;
    int16_t heading = 0;
    bool auto_mode = true;
    bool armed = true;
    bool fault = false;
    bool estop = false;
    TargetObservation target;
    ChannelObservation channel;

    // 大多数场景测试的是状态机其他逻辑；默认关掉“按距离开始转弯”，
    // 专门的 test_start_distance 再用真实默认阈值。
    static MissionConfig test_config()
    {
        MissionConfig c;
        c.start_orbit_distance_cm = 0;
        return c;
    }
    explicit Rig(const MissionConfig &cfg = test_config()) : m(cfg) {}

    // 每次 tick 前进 50 ms，默认同时喂一帧新状态帧和最新视觉观测。
    Command tick(bool feed_state = true)
    {
        now += 50;
        if (feed_state) {
            ++seq;
            m.on_state(make_state(seq, auto_mode, armed, heading, fault, estop), now);
        }
        m.on_vision(target, channel, now);
        return m.tick(now);
    }

    // HOLD → AUTO 后直行
    void to_outbound()
    {
        auto_mode = false;
        tick();
        auto_mode = true;
        tick();
    }

    // 看到浮标，进入绕行
    Command to_orbit(int16_t bearing = 123, uint16_t dist = 850,
                     uint8_t conf = 80)
    {
        target.visible = true;
        target.bearing_ddeg = bearing;
        target.distance_cm = dist;
        target.confidence = conf;
        return tick();
    }

    // 从当前绕行状态转过 deg（每次 10°，避免触发 90° 跳变过滤）
    void turn(int deg)
    {
        for (int i = 0; i < deg / 10; ++i) {
            heading = static_cast<int16_t>((heading + 100) % 3600);
            tick();
        }
    }
};

static void test_heading()
{
    HeadingAccumulator h;
    h.reset(3590);          // 359.0°
    h.on_heading(10);       // 跨 0 → +2.0°
    CHECK(h.accumulated_ddeg() == 20);
    CHECK(!h.jump_ignored());

    h.reset(10);
    h.on_heading(3590);     // 跨 0 反向 → -2.0°
    CHECK(h.accumulated_ddeg() == -20);

    h.reset(0);
    h.on_heading(900);      // 正好 90.0°，允许
    CHECK(h.accumulated_ddeg() == 900);
    CHECK(!h.jump_ignored());
    h.on_heading(1900);     // 100.0° 跳变，丢弃
    CHECK(h.accumulated_ddeg() == 900);
    CHECK(h.jump_ignored());
    h.on_heading(1900);     // 连续同值，0° 正常
    CHECK(h.accumulated_ddeg() == 900);
    CHECK(!h.jump_ignored());

    CHECK(boat::wrap_1800_ddeg(1900) == -1700);
    CHECK(boat::wrap_1800_ddeg(-1900) == 1700);
    CHECK(boat::wrap_1800_ddeg(1800) == 1800);
    CHECK(boat::wrap_1800_ddeg(-1800) == -1800);
    CHECK(boat::wrap_1800_ddeg(3600) == 0);
    CHECK(boat::wrap_1800_ddeg(7300) == 100);
}

static void test_boot_and_outbound()
{
    Mission m;
    Command c = m.tick(0);  // 还没收到任何状态帧
    CHECK(c.mode == Mode::kHold);
    CHECK(c.speed_pct == 0);
    CHECK(m.phase() == MissionPhase::kLinkLost);
    CHECK(m.should_send());

    boat::v2::State s = make_state(1, false, true, 0);  // MANUAL
    m.on_state(s, 100);
    c = m.tick(100);
    CHECK(m.phase() == MissionPhase::kStandby);
    CHECK(c.mode == Mode::kHold && c.speed_pct == 0);
    CHECK(c.timestamp_ms == 100);

    s = make_state(2, true, false, 0);  // AUTO 但未解锁
    m.on_state(s, 150);
    c = m.tick(150);
    CHECK(m.phase() == MissionPhase::kStandby);
    CHECK(c.mode == Mode::kHold && c.speed_pct == 0);

    s = make_state(3, true, true, 0);  // AUTO + 解锁
    m.on_state(s, 200);
    c = m.tick(200);
    CHECK(m.phase() == MissionPhase::kOutbound);
    CHECK(c.mode == Mode::kHold && c.speed_pct == 30);
    CHECK(c.distance_cm == 0xFFFF && c.confidence == 0);
}

static void test_orbit_and_stop_handshake()
{
    Rig r;
    r.to_outbound();
    CHECK(r.m.phase() == MissionPhase::kOutbound);

    Command c = r.to_orbit(123, 850, 80);
    CHECK(r.m.phase() == MissionPhase::kOrbit);
    CHECK(c.mode == Mode::kTrack);
    CHECK(c.angle_ddeg == 123 - 900);   // θ_cam=0，偏置=90.0°
    CHECK(c.speed_pct == 30);
    CHECK(c.distance_cm == 850);
    CHECK(c.confidence == 80);
    CHECK(c.angle_valid && !c.hold_heading);
    check_encodable(c);

    // 转 180°（18 帧 × 10°）；最后一帧通道对称可见
    for (int i = 1; i <= 18; ++i) {
        r.heading = static_cast<int16_t>((r.heading + 100) % 3600);
        if (i == 18) {
            r.channel.visible = true;
            r.channel.symmetric = true;
            r.channel.midpoint_bearing_ddeg = 200;
            r.channel.distance_cm = 300;
            r.channel.confidence = 70;
        }
        c = r.tick();
    }
    CHECK(r.m.phase() == MissionPhase::kStopHandshake);
    CHECK(r.m.heading_accumulated_ddeg() == 1800);
    CHECK(c.mode == Mode::kTrack);
    CHECK(c.speed_pct == 0);
    CHECK(!c.hold_heading);
    CHECK(c.angle_valid);
    check_encodable(c);

    // 继续 50 ms 重发停车命令，直到 bit3=0
    for (int i = 0; i < 3; ++i) {
        c = r.tick();
        CHECK(r.m.phase() == MissionPhase::kStopHandshake);
        CHECK(c.mode == Mode::kTrack && c.speed_pct == 0 && !c.hold_heading);
    }

    r.auto_mode = false;  // 飞手接管，bit3=0
    c = r.tick();
    CHECK(r.m.phase() == MissionPhase::kDone);
    CHECK(!r.m.should_send());
    // kDone 后即便状态帧继续来，也要停止发送
    c = r.tick();
    CHECK(!r.m.should_send());
}

static void test_orbit_theta_cam_and_offset()
{
    MissionConfig cfg;
    cfg.orbit_offset_ddeg = 400;  // 旧计划 40°
    cfg.theta_cam_ddeg = 10;      // 正前方读数 +1.0°
    cfg.start_orbit_distance_cm = 0;
    Rig r(cfg);
    r.to_outbound();
    Command c = r.to_orbit(123, 850, 80);
    CHECK(c.angle_ddeg == 123 - 10 - 400);  // 协议 3.3 的例子：113-400=-287
    CHECK(c.angle_ddeg == -287);
    check_encodable(c);
}

static void test_target_lost_and_resume()
{
    MissionConfig cfg;
    cfg.blind_orbit_enabled = false;
    cfg.start_orbit_distance_cm = 0;
    Rig r(cfg);
    r.to_outbound();
    r.to_orbit(100);
    CHECK(r.m.phase() == MissionPhase::kOrbit);

    r.target.visible = false;  // 浮标消失
    Command c{};
    bool entered = false;
    for (int i = 0; i < 10; ++i) {
        c = r.tick();
        if (r.m.phase() == MissionPhase::kTargetHold) {
            entered = true;
            break;
        }
    }
    CHECK(entered);
    CHECK(c.mode == Mode::kHold && c.speed_pct == 0);

    r.target.visible = true;
    c = r.tick();
    CHECK(r.m.phase() == MissionPhase::kOrbit);
    CHECK(c.mode == Mode::kTrack);
}

static void test_link_loss_restarts()
{
    Rig r;
    r.to_outbound();
    r.to_orbit(100);
    r.target.visible = true;  // 让视觉一直有目标，单独测状态帧超时

    Command c{};
    bool lost = false;
    for (int i = 0; i < 12; ++i) {
        c = r.tick(false);  // 不再喂状态帧
        if (r.m.phase() == MissionPhase::kLinkLost) {
            lost = true;
            break;
        }
    }
    CHECK(lost);
    CHECK(r.m.link_lost());
    CHECK(c.mode == Mode::kHold && c.speed_pct == 0);

    // 链路恢复、仍在 AUTO：从 OUTBOUND 重新起步；视觉里目标还在，所以同拍就重新进 ORBIT
    c = r.tick(true);
    CHECK(r.m.phase() == MissionPhase::kOrbit);
    CHECK(c.mode == Mode::kTrack);
    CHECK(r.m.heading_accumulated_ddeg() == 0);
}

static void test_fault_and_manual()
{
    Rig r;
    r.to_outbound();
    r.to_orbit(100);

    r.fault = true;
    Command c = r.tick();
    CHECK(r.m.phase() == MissionPhase::kFault);
    CHECK(c.mode == Mode::kHold && c.speed_pct == 0);

    r.fault = false;
    c = r.tick();
    CHECK(r.m.phase() == MissionPhase::kOrbit);
    CHECK(c.mode == Mode::kTrack);

    r.auto_mode = false;
    c = r.tick();
    CHECK(r.m.phase() == MissionPhase::kStandby);
    CHECK(c.mode == Mode::kHold && c.speed_pct == 0);
}

static void test_return_and_stop()
{
    Rig r;
    r.to_outbound();
    r.to_orbit(100);

    // 转满 180°，但通道可见、不对称 → 进入 RETURN 对准通道中点
    for (int i = 1; i <= 18; ++i) {
        r.heading = static_cast<int16_t>((r.heading + 100) % 3600);
        if (i == 18) {
            r.channel.visible = true;
            r.channel.symmetric = false;
            r.channel.midpoint_bearing_ddeg = 200;
            r.channel.distance_cm = 300;
            r.channel.confidence = 70;
        }
        r.tick();
    }
    CHECK(r.m.phase() == MissionPhase::kReturn);

    Command c = r.tick();
    CHECK(c.mode == Mode::kTrack);
    CHECK(c.angle_ddeg == 200);  // θ_cam=0
    CHECK(c.speed_pct == 30);

    r.channel.symmetric = true;
    c = r.tick();
    CHECK(r.m.phase() == MissionPhase::kStopHandshake);
    CHECK(c.mode == Mode::kTrack && c.speed_pct == 0 && !c.hold_heading);
}

static void test_require_close()
{
    MissionConfig cfg;
    cfg.require_channel_close = true;
    cfg.start_orbit_distance_cm = 0;
    Rig r(cfg);
    r.to_outbound();
    r.to_orbit(100);

    for (int i = 1; i <= 18; ++i) {
        r.heading = static_cast<int16_t>((r.heading + 100) % 3600);
        if (i == 18) {
            r.channel.visible = true;
            r.channel.symmetric = true;
            r.channel.close = false;
        }
        r.tick();
    }
    CHECK(r.m.phase() == MissionPhase::kReturn);  // 对称但不够近，先对准

    r.channel.close = true;
    Command c = r.tick();
    CHECK(r.m.phase() == MissionPhase::kStopHandshake);
    CHECK(c.mode == Mode::kTrack && c.speed_pct == 0);
}

static void test_emergency_stop()
{
    Rig r;
    r.to_outbound();
    r.to_orbit(100);

    r.m.request_emergency_stop();
    Command c = r.tick();
    CHECK(r.m.phase() == MissionPhase::kEmergencyStop);
    CHECK(c.mode == Mode::kStop);
    CHECK(c.speed_pct == 0);

    r.auto_mode = false;  // 下位机确认 bit3=0
    c = r.tick();
    CHECK(r.m.phase() == MissionPhase::kDone);
    CHECK(!r.m.should_send());
    CHECK(c.mode == Mode::kHold);
}

static void test_orbit_max_abort()
{
    MissionConfig cfg;
    cfg.orbit_max_ddeg = 500;  // 测试用更小的上限
    cfg.start_orbit_distance_cm = 0;
    Rig r(cfg);
    r.to_outbound();
    r.to_orbit(100);

    // 转到 540°，但一直没有通道
    for (int i = 1; i <= 54; ++i) {
        r.heading = static_cast<int16_t>((r.heading + 100) % 3600);
        r.tick();
    }
    CHECK(r.m.phase() == MissionPhase::kAbortHold);
}

static void test_orbit_radius_control()
{
    MissionConfig cfg;
    cfg.orbit_radius_control = true;
    cfg.orbit_radius_cm = 100;
    cfg.orbit_radius_k_ddeg_per_cm = 0.5f;
    cfg.start_orbit_distance_cm = 0;
    Rig r(cfg);
    r.to_outbound();

    // 太远 300 cm：偏置 900 − 0.5×(300−100) = 800
    Command c = r.to_orbit(0, 300, 80);
    CHECK(c.angle_ddeg == -800);

    // 正好在半径上：90°
    c = r.to_orbit(0, 100, 80);
    CHECK(c.angle_ddeg == -900);

    // 太近 50 cm：偏置 900 + 25 = 925
    c = r.to_orbit(0, 50, 80);
    CHECK(c.angle_ddeg == -925);

    // 距离很远 → 偏置夹到最内 40°
    c = r.to_orbit(0, 5000, 80);
    CHECK(c.angle_ddeg == -400);

    // 距离无效 → 退回固定 90°
    c = r.to_orbit(0, 0xFFFF, 80);
    CHECK(c.angle_ddeg == -900);

    // 默认关闭 → 固定 90°
    MissionConfig off;
    off.start_orbit_distance_cm = 0;
    Rig r2(off);
    r2.to_outbound();
    c = r2.to_orbit(0, 300, 80);
    CHECK(c.angle_ddeg == -900);
}

static void test_command_rejected()
{
    Rig r;
    r.to_outbound();
    r.to_orbit(100);
    CHECK(r.m.phase() == MissionPhase::kOrbit);

    r.m.notify_command_rejected();
    Command c = r.tick();
    CHECK(r.m.phase() == MissionPhase::kCommandReject);
    CHECK(c.mode == Mode::kHold && c.speed_pct == 0);

    // AUTO 仍然有效时保持 HOLD，不自动恢复绕行
    c = r.tick();
    CHECK(r.m.phase() == MissionPhase::kCommandReject);
    CHECK(c.mode == Mode::kHold);
    CHECK(r.m.should_send());

    // 飞手切 MANUAL 后才回到 STANDBY
    r.auto_mode = false;
    c = r.tick();
    CHECK(r.m.phase() == MissionPhase::kStandby);
}

static void test_start_distance()
{
    MissionConfig cfg;  // 默认 start_orbit_distance_cm=200
    Rig r(cfg);
    r.to_outbound();

    // 300 cm 太远：继续直行
    Command c = r.to_orbit(0, 300, 80);
    CHECK(r.m.phase() == MissionPhase::kOutbound);
    CHECK(c.mode == Mode::kHold && c.speed_pct == 30);

    // 200 cm 到阈值：开始转弯
    c = r.to_orbit(0, 200, 80);
    CHECK(r.m.phase() == MissionPhase::kOrbit);
    CHECK(c.mode == Mode::kTrack);

    // 距离无效：不靠猜，继续直行
    Rig r2(cfg);
    r2.to_outbound();
    c = r2.to_orbit(0, 0xFFFF, 80);
    CHECK(r2.m.phase() == MissionPhase::kOutbound);
    CHECK(c.mode == Mode::kHold);

    // 0 = 关闭距离阈值：看到就转
    MissionConfig off;
    off.start_orbit_distance_cm = 0;
    Rig r3(off);
    r3.to_outbound();
    c = r3.to_orbit(0, 850, 80);
    CHECK(r3.m.phase() == MissionPhase::kOrbit);
    CHECK(c.mode == Mode::kTrack);
}

static void test_blind_orbit()
{
    Rig r;
    r.to_outbound();
    r.to_orbit(100);
    CHECK(r.m.phase() == MissionPhase::kOrbit);

    r.target.visible = false;
    Command c{};
    bool entered = false;
    for (int i = 0; i < 10; ++i) {
        c = r.tick();
        if (r.m.phase() == MissionPhase::kOrbitBlind) {
            entered = true;
            break;
        }
    }
    CHECK(entered);
    CHECK(c.mode == Mode::kTrack);
    CHECK(c.speed_pct == 30);
    CHECK(c.angle_ddeg == -900);  // 从最后的绕行方向继续转
    CHECK(c.open_loop);           // 协议 flags bit2 明确标记为盲转

    r.target.visible = true;
    c = r.tick();
    CHECK(r.m.phase() == MissionPhase::kOrbit);
    CHECK(c.mode == Mode::kTrack);
}

static void test_return_search()
{
    MissionConfig cfg;
    cfg.return_search_timeout_ms = 500;
    cfg.start_orbit_distance_cm = 0;
    Rig r(cfg);
    r.to_outbound();
    r.to_orbit(100);

    // 半周转满，还没有通道：沿返航线直行等待
    for (int i = 1; i <= 18; ++i) {
        r.heading = static_cast<int16_t>((r.heading + 100) % 3600);
        r.tick();
    }
    CHECK(r.m.phase() == MissionPhase::kReturnSearch);

    Command c = r.tick();
    CHECK(c.mode == Mode::kHold);
    CHECK(c.speed_pct == 30);

    // 超过搜索时间还没看到通道 → 安全 HOLD
    for (int i = 0; i < 12; ++i) {
        c = r.tick();
    }
    CHECK(r.m.phase() == MissionPhase::kChannelHold);
    CHECK(c.mode == Mode::kHold && c.speed_pct == 0);

    // 通道出现后恢复对准
    r.channel.visible = true;
    r.channel.symmetric = true;
    c = r.tick();
    CHECK(r.m.phase() == MissionPhase::kStopHandshake);
}

int main()
{
    test_heading();
    test_boot_and_outbound();
    test_orbit_and_stop_handshake();
    test_orbit_theta_cam_and_offset();
    test_target_lost_and_resume();
    test_link_loss_restarts();
    test_fault_and_manual();
    test_return_and_stop();
    test_require_close();
    test_emergency_stop();
    test_orbit_max_abort();
    test_start_distance();
    test_blind_orbit();
    test_return_search();
    test_orbit_radius_control();
    test_command_rejected();

    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
