/*
 * 视觉侧任务状态机（v2.9 协议）
 *
 * 与 ESP-IDF 解耦：只吃状态帧和视觉观测，吐出一条 v2 命令。
 * 这样能在 PC 上把“上电 HOLD → AUTO 直行 → TRACK 绕行 → 回通道停车”
 * 的整条流程用假数据跑一遍，再接相机。
 *
 * 坐标/单位：
 *   - 角度都是 0.1°，右正左负
 *   - 航向累计用 int32（状态帧的 0.1° 单位）
 *   - 时间都是同一时钟的毫秒，32 位回绕用无符号减法
 */
#pragma once

#include <cstdint>

#include "boat_proto_v29.hpp"

namespace boat {

/** 视觉侧的目标观测（由 HSV 确认后填入）。bearing 是相机读数，θ_cam 由 mission 扣。 */
struct TargetObservation {
    bool visible = false;
    int16_t bearing_ddeg = 0;       // 相机读数，右正左负（未扣 θ_cam）
    uint16_t distance_cm = 0xFFFF;  // 0xFFFF = 无效
    uint8_t confidence = 0;         // 0..100
    uint32_t timestamp_ms = 0;      // 这帧观测的产生时刻，用于判断视觉是否卡住
};

/** 通道观测：左右两个浮漂同时可见，以及它们是否近似对称/是否够近。 */
struct ChannelObservation {
    bool visible = false;              // 左右两个浮漂都看到
    bool symmetric = false;            // 左右尺寸相近、中点接近画面中心
    bool close = false;                // 足够近，可以停车（可选条件）
    int16_t midpoint_bearing_ddeg = 0; // 相机读数，右正左负（未扣 θ_cam）
    uint16_t distance_cm = 0xFFFF;
    uint8_t confidence = 0;
    uint32_t timestamp_ms = 0;         // 这帧观测的产生时刻
};

/** 把角度归一到 [-1800, 1800]（0.1° 单位），用于满足协议 TRACK 角度范围。 */
int16_t wrap_1800_ddeg(int32_t angle);

/**
 * 航向累计器：对状态帧的相对航向做 unwrap。
 *   - 每帧先算最短差值（跨 360° 自动处理）
 *   - 单帧 |Δψ| > 900（90°）视为异常/归零，丢弃该增量
 *   - 累计的是有符号和；绕行完成用 |和| 判断
 */
class HeadingAccumulator {
public:
    void reset(int16_t heading_ddeg);
    void on_heading(int16_t heading_ddeg);

    int32_t accumulated_ddeg() const { return accumulated_; }
    bool jump_ignored() const { return jump_ignored_; }
    bool has_heading() const { return has_; }

private:
    bool has_ = false;
    int16_t last_ = 0;
    int32_t accumulated_ = 0;
    bool jump_ignored_ = false;
};

struct MissionConfig {
    int8_t cruise_speed_pct = 30;         // TRACK 期望速度
    int8_t outbound_hold_speed_pct = 30;  // AUTO 后还没看到浮标：HOLD 直行速度
    int16_t orbit_offset_ddeg = 900;      // 90.0°（切线）；旧计划是 400，见 README 的几何检查
    uint16_t start_orbit_distance_cm = 200; // 首次进入 ORBIT 的距离阈值；0 = 看到就转
    bool orbit_radius_control = false;    // 用 distance_cm 做半径反馈（距离标定后再开）
    uint16_t orbit_radius_cm = 200;       // 目标绕行半径；与 start 一致，0 = 未设置
    float orbit_radius_k_ddeg_per_cm = 0.5f;  // 距离偏差每 1 cm 调整多少 0.1°
    int16_t orbit_offset_min_ddeg = 400;  // 最内 40°
    int16_t orbit_offset_max_ddeg = 1400; // 最外 140°
    int16_t theta_cam_ddeg = 0;           // 标定时“正前方目标”的读数
    int32_t orbit_complete_ddeg = 1800;   // 180°（绕浮标半周）
    int32_t orbit_max_ddeg = 2400;        // 半周的安全上限；超过仍未完成 → 安全 HOLD
    uint32_t return_search_timeout_ms = 15000; // 半周后直线返航、等通道进入视野的最长时间
    bool blind_orbit_enabled = true;      // 转弯时丢目标：按最后方向盲转，直到半周/目标回来
    uint32_t state_timeout_ms = 500;      // 状态帧心跳
    uint32_t target_lost_ms = 250;        // 浮标短暂丢失的宽限
    uint32_t channel_lost_ms = 300;       // 通道短暂丢失的宽限
    bool require_channel_for_stop = true; // 停车前是否必须视觉确认通道
    bool require_channel_close = false;   // 是否还要“够近”才停（距离标定后再打开）
};

enum class MissionPhase : uint8_t {
    kStandby,       // 未 AUTO/未解锁/刚上电：发 HOLD speed=0
    kOutbound,      // AUTO 后、没看到浮标：HOLD 直行
    kOrbit,         // 看到浮标：TRACK（目标方位 - θ_cam - 偏置）
    kOrbitBlind,    // 转弯丢目标：按最后转向盲转到半周，等目标回来再恢复
    kTargetHold,    // 浮标丢失且未开盲转：HOLD，等它回来
    kReturnSearch,  // 半周完成、还没看到通道：HOLD 直行（沿返航线）等通道
    kReturn,        // 半周后对准通道中点
    kChannelHold,   // 通道丢失：HOLD，等它回来
    kStopHandshake, // TRACK speed=0, hold_heading=0，持续重发直到 bit3=0
    kLinkLost,      // 状态帧 500 ms 没来：HOLD
    kFault,         // 下位机故障/急停：HOLD
    kEmergencyStop, // 视觉主动急停：STOP
    kAbortHold,     // 超过半周安全上限还没完成：安全 HOLD
    kCommandReject, // 命令连续 6 个状态帧没被 echo：降级 HOLD，等飞手接管
    kDone,          // 停车握手完成（bit3=0）：停止发送
};

const char *mission_phase_name(MissionPhase p);

/**
 * 任务状态机。
 *
 * 调用顺序（建议）：
 *   1) UART 每解出一帧状态 → on_state(st, now)
 *   2) 视觉每帧 → on_vision(target, channel, now)
 *   3) 每 50 ms → tick(now)，拿到 Command；填上 seq 后发出去
 *   4) 检查 should_send()：只有 kDone 时返回 false
 */
class Mission {
public:
    explicit Mission(const MissionConfig &cfg = MissionConfig());

    void set_config(const MissionConfig &cfg) { cfg_ = cfg; }
    const MissionConfig &config() const { return cfg_; }

    void on_state(const v2::State &st, uint32_t now_ms);
    void on_vision(const TargetObservation &target,
                   const ChannelObservation &channel, uint32_t now_ms);

    /** 每 50 ms 调一次；返回的命令 seq 由调用方填。 */
    v2::Command tick(uint32_t now_ms);

    MissionPhase phase() const { return phase_; }
    bool should_send() const { return phase_ != MissionPhase::kDone; }
    bool link_lost() const { return link_lost_; }
    bool emergency_requested() const { return emergency_; }
    int32_t heading_accumulated_ddeg() const { return heading_.accumulated_ddeg(); }
    const v2::State &last_state() const { return state_; }

    /** 紧急停机：发 STOP，直到状态帧确认 bit3=0，然后停止发送。 */
    void request_emergency_stop() { emergency_ = true; }
    void clear_emergency_stop();

    /**
     * 下位机连续 6 个状态帧没 echo 新命令（协议 7.2）：
     * 降级为 HOLD，等飞手切 MANUAL 再重新进 AUTO。
     */
    void notify_command_rejected();

    void reset();

private:
    bool state_fresh(uint32_t now_ms) const;
    bool target_valid(uint32_t now_ms) const;
    bool channel_usable(uint32_t now_ms) const;

    v2::Command hold_cmd(uint32_t now_ms, int8_t speed) const;
    v2::Command track_cmd(uint32_t now_ms, int16_t angle, uint16_t dist,
                          uint8_t conf, int8_t speed, bool open_loop = false) const;
    v2::Command stop_cmd(uint32_t now_ms) const;
    int16_t orbit_angle() const;
    void finish_orbit(uint32_t now_ms);
    void reset_progress();

    MissionConfig cfg_;
    MissionPhase phase_ = MissionPhase::kStandby;

    v2::State state_{};
    bool have_state_ = false;
    bool have_state_seq_ = false;
    uint8_t last_state_seq_ = 0;
    uint32_t last_state_rx_ms_ = 0;
    bool link_lost_ = false;
    bool emergency_ = false;

    TargetObservation target_{};
    ChannelObservation channel_{};
    uint32_t last_target_ms_ = 0;
    uint32_t last_channel_ms_ = 0;
    uint32_t return_search_started_ms_ = 0;

    HeadingAccumulator heading_;
    int16_t last_track_angle_ddeg_ = 0;
    uint16_t last_distance_cm_ = 0xFFFF;
    uint8_t last_confidence_ = 0;
};

}  // namespace boat
