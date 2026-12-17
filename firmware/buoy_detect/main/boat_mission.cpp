#include "boat_mission.hpp"

namespace boat {

static constexpr int32_t kHeadingJumpIgnoreDdeg = 900;  // 90°

int16_t wrap_1800_ddeg(int32_t angle)
{
    angle %= 3600;
    if (angle > 1800) {
        angle -= 3600;
    }
    if (angle < -1800) {
        angle += 3600;
    }
    return static_cast<int16_t>(angle);
}

void HeadingAccumulator::reset(int16_t heading_ddeg)
{
    has_ = true;
    last_ = heading_ddeg;
    accumulated_ = 0;
    jump_ignored_ = false;
}

void HeadingAccumulator::on_heading(int16_t heading_ddeg)
{
    if (!has_) {
        reset(heading_ddeg);
        return;
    }

    int32_t d = static_cast<int32_t>(heading_ddeg) - static_cast<int32_t>(last_);
    if (d > 1800) {
        d -= 3600;
    }
    if (d < -1800) {
        d += 3600;
    }
    last_ = heading_ddeg;

    if (d > kHeadingJumpIgnoreDdeg || d < -kHeadingJumpIgnoreDdeg) {
        jump_ignored_ = true;
        return;  // 序号归零/跳变，不计入
    }
    accumulated_ += d;
    jump_ignored_ = false;
}

const char *mission_phase_name(MissionPhase p)
{
    switch (p) {
    case MissionPhase::kStandby: return "STANDBY";
    case MissionPhase::kOutbound: return "OUTBOUND";
    case MissionPhase::kOrbit: return "ORBIT";
    case MissionPhase::kOrbitBlind: return "ORBIT_BLIND";
    case MissionPhase::kTargetHold: return "TARGET_HOLD";
    case MissionPhase::kReturnSearch: return "RETURN_SEARCH";
    case MissionPhase::kReturn: return "RETURN";
    case MissionPhase::kChannelHold: return "CHANNEL_HOLD";
    case MissionPhase::kStopHandshake: return "STOP_HANDSHAKE";
    case MissionPhase::kLinkLost: return "LINK_LOST";
    case MissionPhase::kFault: return "FAULT";
    case MissionPhase::kEmergencyStop: return "EMERGENCY_STOP";
    case MissionPhase::kAbortHold: return "ABORT_HOLD";
    case MissionPhase::kCommandReject: return "COMMAND_REJECT";
    case MissionPhase::kDone: return "DONE";
    default: return "?";
    }
}

Mission::Mission(const MissionConfig &cfg) : cfg_(cfg)
{
}

void Mission::reset()
{
    phase_ = MissionPhase::kStandby;
    state_ = v2::State{};
    have_state_ = false;
    have_state_seq_ = false;
    last_state_seq_ = 0;
    last_state_rx_ms_ = 0;
    link_lost_ = false;
    emergency_ = false;
    target_ = TargetObservation{};
    channel_ = ChannelObservation{};
    last_target_ms_ = 0;
    last_channel_ms_ = 0;
    return_search_started_ms_ = 0;
    heading_ = HeadingAccumulator{};
    last_track_angle_ddeg_ = 0;
    last_distance_cm_ = 0xFFFF;
    last_confidence_ = 0;
}

void Mission::clear_emergency_stop()
{
    emergency_ = false;
    if (phase_ == MissionPhase::kEmergencyStop) {
        phase_ = MissionPhase::kStandby;
        heading_ = HeadingAccumulator{};
        last_track_angle_ddeg_ = 0;
        last_distance_cm_ = 0xFFFF;
        last_confidence_ = 0;
    }
}

void Mission::notify_command_rejected()
{
    if (phase_ == MissionPhase::kDone ||
        phase_ == MissionPhase::kStopHandshake ||
        phase_ == MissionPhase::kEmergencyStop ||
        phase_ == MissionPhase::kCommandReject) {
        return;
    }
    phase_ = MissionPhase::kCommandReject;
    reset_progress();
}

void Mission::reset_progress()
{
    heading_.reset(have_state_ ? state_.heading_ddeg : 0);
    last_track_angle_ddeg_ = 0;
    last_distance_cm_ = 0xFFFF;
    last_confidence_ = 0;
}

void Mission::on_state(const v2::State &st, uint32_t now_ms)
{
    const bool new_frame = !have_state_seq_ || st.seq != last_state_seq_;
    state_ = st;
    have_state_ = true;
    last_state_rx_ms_ = now_ms;
    if (new_frame) {
        have_state_seq_ = true;
        last_state_seq_ = st.seq;
        heading_.on_heading(st.heading_ddeg);
    }
}

void Mission::on_vision(const TargetObservation &target,
                        const ChannelObservation &channel, uint32_t now_ms)
{
    target_ = target;
    channel_ = channel;
    if (target.visible) {
        last_target_ms_ = now_ms;
    }
    if (channel.visible) {
        last_channel_ms_ = now_ms;
    }
}

bool Mission::state_fresh(uint32_t now_ms) const
{
    return have_state_ &&
           static_cast<uint32_t>(now_ms - last_state_rx_ms_) < cfg_.state_timeout_ms;
}

bool Mission::target_valid(uint32_t now_ms) const
{
    return target_.visible &&
           static_cast<uint32_t>(now_ms - last_target_ms_) < cfg_.target_lost_ms;
}

bool Mission::channel_usable(uint32_t now_ms) const
{
    return channel_.visible &&
           static_cast<uint32_t>(now_ms - last_channel_ms_) < cfg_.channel_lost_ms;
}

v2::Command Mission::hold_cmd(uint32_t now_ms, int8_t speed) const
{
    return v2::make_hold(0, speed, static_cast<uint16_t>(now_ms & 0xFFFF));
}

v2::Command Mission::track_cmd(uint32_t now_ms, int16_t angle, uint16_t dist,
                               uint8_t conf, int8_t speed, bool open_loop) const
{
    return v2::make_track(0, angle, dist, conf, speed, false,
                          static_cast<uint16_t>(now_ms & 0xFFFF), open_loop);
}

v2::Command Mission::stop_cmd(uint32_t now_ms) const
{
    // TRACK, speed=0, hold_heading=0：协议 5.2 第④步的“完全停车”
    return v2::make_track(0, last_track_angle_ddeg_, last_distance_cm_,
                          last_confidence_, 0, false,
                          static_cast<uint16_t>(now_ms & 0xFFFF));
}

int16_t Mission::orbit_angle() const
{
    int32_t offset = static_cast<int32_t>(cfg_.orbit_offset_ddeg);

    // 距离反馈：too far → 偏置变小（多朝浮标切进去）；too close → 偏置变大（往外让）
    // 距离无效（0xFFFF）或半径未设置时保持固定 90° 切线。
    if (cfg_.orbit_radius_control && cfg_.orbit_radius_cm > 0 &&
        target_.distance_cm != 0xFFFF) {
        const int32_t err = static_cast<int32_t>(target_.distance_cm) -
                            static_cast<int32_t>(cfg_.orbit_radius_cm);
        offset -= static_cast<int32_t>(cfg_.orbit_radius_k_ddeg_per_cm *
                                       static_cast<float>(err));
        if (offset < cfg_.orbit_offset_min_ddeg) {
            offset = cfg_.orbit_offset_min_ddeg;
        } else if (offset > cfg_.orbit_offset_max_ddeg) {
            offset = cfg_.orbit_offset_max_ddeg;
        }
    }

    const int32_t raw = static_cast<int32_t>(target_.bearing_ddeg) -
                        static_cast<int32_t>(cfg_.theta_cam_ddeg) - offset;
    return wrap_1800_ddeg(raw);
}

// 半周转满后的统一出口：能停就停，通道可见但不对中就先 RETURN，
// 通道还没进入视野就沿返航线直行搜索（RETURN_SEARCH）。
void Mission::finish_orbit(uint32_t now_ms)
{
    if (!cfg_.require_channel_for_stop) {
        phase_ = MissionPhase::kStopHandshake;
        return;
    }
    if (channel_usable(now_ms)) {
        if (channel_.symmetric &&
            (!cfg_.require_channel_close || channel_.close)) {
            phase_ = MissionPhase::kStopHandshake;
            return;
        }
        phase_ = MissionPhase::kReturn;
        return;
    }
    phase_ = MissionPhase::kReturnSearch;
    return_search_started_ms_ = now_ms;
}

v2::Command Mission::tick(uint32_t now_ms)
{
    if (phase_ == MissionPhase::kDone) {
        return hold_cmd(now_ms, 0);  // 调用方看 should_send()==false，不再发送
    }

    // 紧急停机优先；即使状态帧丢了也持续发 STOP。
    if (emergency_) {
        if (state_fresh(now_ms) && !state_.auto_mode) {
            phase_ = MissionPhase::kDone;
            return hold_cmd(now_ms, 0);
        }
        phase_ = MissionPhase::kEmergencyStop;
        return v2::make_stop(0, static_cast<uint16_t>(now_ms & 0xFFFF));
    }

    if (!state_fresh(now_ms)) {
        link_lost_ = true;
        if (phase_ != MissionPhase::kStopHandshake &&
            phase_ != MissionPhase::kLinkLost) {
            phase_ = MissionPhase::kLinkLost;
            reset_progress();
        }
        return hold_cmd(now_ms, 0);
    }
    link_lost_ = false;

    if (state_.fault || state_.estop) {
        if (phase_ != MissionPhase::kFault) {
            phase_ = MissionPhase::kFault;
            reset_progress();
        }
        return hold_cmd(now_ms, 0);
    }

    if (!state_.auto_mode || !state_.armed) {
        if (phase_ == MissionPhase::kStopHandshake ||
            phase_ == MissionPhase::kEmergencyStop) {
            phase_ = MissionPhase::kDone;  // 飞手已接管/停机完成，停止发送
            return hold_cmd(now_ms, 0);
        }
        if (phase_ != MissionPhase::kStandby) {
            phase_ = MissionPhase::kStandby;
            reset_progress();
        }
        return hold_cmd(now_ms, 0);
    }

    // AUTO 且已解锁。从等待/接管/链路恢复进入任务。
    if (phase_ == MissionPhase::kStandby ||
        phase_ == MissionPhase::kLinkLost ||
        phase_ == MissionPhase::kFault) {
        phase_ = MissionPhase::kOutbound;
        reset_progress();
    }

    // 最多连续做 4 次即时跳转（例如 TARGET_HOLD→ORBIT→RETURN→STOP_HANDSHAKE），
    // 防止状态过渡在同一拍里多等 50 ms。
    for (int guard = 0; guard < 4; ++guard) {
        switch (phase_) {
        case MissionPhase::kOutbound: {
            const bool distance_ok =
                (cfg_.start_orbit_distance_cm == 0) ||
                (target_.distance_cm != 0xFFFF &&
                 target_.distance_cm <= cfg_.start_orbit_distance_cm);
            if (target_valid(now_ms) && distance_ok) {
                phase_ = MissionPhase::kOrbit;
                reset_progress();
                continue;
            }
            return hold_cmd(now_ms, cfg_.outbound_hold_speed_pct);
        }

        case MissionPhase::kOrbit: {
            const int32_t acc = heading_.accumulated_ddeg();
            const int32_t abs_acc = (acc < 0) ? -acc : acc;

            if (abs_acc >= cfg_.orbit_complete_ddeg) {
                finish_orbit(now_ms);
                continue;
            }
            if (abs_acc >= cfg_.orbit_max_ddeg) {
                phase_ = MissionPhase::kAbortHold;
                continue;
            }
            if (!target_valid(now_ms)) {
                phase_ = cfg_.blind_orbit_enabled ? MissionPhase::kOrbitBlind
                                                  : MissionPhase::kTargetHold;
                continue;
            }

            const int16_t angle = orbit_angle();
            last_track_angle_ddeg_ = angle;
            last_distance_cm_ = target_.distance_cm;
            last_confidence_ = target_.confidence;
            return track_cmd(now_ms, angle, target_.distance_cm,
                             target_.confidence, cfg_.cruise_speed_pct);
        }

        case MissionPhase::kOrbitBlind: {
            const int32_t acc = heading_.accumulated_ddeg();
            const int32_t abs_acc = (acc < 0) ? -acc : acc;

            if (abs_acc >= cfg_.orbit_complete_ddeg) {
                finish_orbit(now_ms);
                continue;
            }
            if (abs_acc >= cfg_.orbit_max_ddeg) {
                phase_ = MissionPhase::kAbortHold;
                continue;
            }
            if (target_valid(now_ms)) {
                phase_ = MissionPhase::kOrbit;
                continue;
            }

            // 目标暂时看不到：沿最后绕行方向继续转，等目标回来或转满半周。
            int dir = 1;
            if (acc < 0) {
                dir = -1;
            } else if (acc == 0 && last_track_angle_ddeg_ < 0) {
                dir = -1;
            }
            const int16_t blind_angle = static_cast<int16_t>(
                dir * static_cast<int32_t>(cfg_.orbit_offset_ddeg));
            last_track_angle_ddeg_ = blind_angle;
            last_distance_cm_ = 0xFFFF;
            last_confidence_ = 0;
            return track_cmd(now_ms, blind_angle, 0xFFFF, 0,
                             cfg_.cruise_speed_pct, true);
        }

        case MissionPhase::kTargetHold: {
            const int32_t acc = heading_.accumulated_ddeg();
            const int32_t abs_acc = (acc < 0) ? -acc : acc;
            if (abs_acc >= cfg_.orbit_complete_ddeg) {
                finish_orbit(now_ms);
                continue;
            }
            if (abs_acc >= cfg_.orbit_max_ddeg) {
                phase_ = MissionPhase::kAbortHold;
                continue;
            }
            if (target_valid(now_ms)) {
                phase_ = MissionPhase::kOrbit;
                continue;
            }
            return hold_cmd(now_ms, 0);
        }

        case MissionPhase::kReturnSearch: {
            if (channel_usable(now_ms)) {
                if (channel_.symmetric &&
                    (!cfg_.require_channel_close || channel_.close)) {
                    last_distance_cm_ = channel_.distance_cm;
                    last_confidence_ = channel_.confidence;
                    phase_ = MissionPhase::kStopHandshake;
                    continue;
                }
                phase_ = MissionPhase::kReturn;
                continue;
            }
            if (static_cast<uint32_t>(now_ms - return_search_started_ms_) >=
                cfg_.return_search_timeout_ms) {
                phase_ = MissionPhase::kChannelHold;
                continue;
            }
            return hold_cmd(now_ms, cfg_.cruise_speed_pct);
        }

        case MissionPhase::kReturn: {
            if (!channel_usable(now_ms)) {
                phase_ = MissionPhase::kChannelHold;
                continue;
            }
            if (channel_.symmetric &&
                (!cfg_.require_channel_close || channel_.close)) {
                last_distance_cm_ = channel_.distance_cm;
                last_confidence_ = channel_.confidence;
                phase_ = MissionPhase::kStopHandshake;
                continue;
            }
            const int16_t angle = wrap_1800_ddeg(
                static_cast<int32_t>(channel_.midpoint_bearing_ddeg) -
                static_cast<int32_t>(cfg_.theta_cam_ddeg));
            last_track_angle_ddeg_ = angle;
            last_distance_cm_ = channel_.distance_cm;
            last_confidence_ = channel_.confidence;
            return track_cmd(now_ms, angle, channel_.distance_cm,
                             channel_.confidence, cfg_.cruise_speed_pct);
        }

        case MissionPhase::kChannelHold:
            if (channel_usable(now_ms)) {
                phase_ = MissionPhase::kReturn;
                continue;
            }
            return hold_cmd(now_ms, 0);

        case MissionPhase::kStopHandshake:
            return stop_cmd(now_ms);

        case MissionPhase::kAbortHold:
            return hold_cmd(now_ms, 0);

        case MissionPhase::kStandby:
        case MissionPhase::kLinkLost:
        case MissionPhase::kFault:
        case MissionPhase::kEmergencyStop:
        case MissionPhase::kCommandReject:
        case MissionPhase::kDone:
        default:
            // 这些状态在 tick() 前半段已经处理；防御性兜底。
            return hold_cmd(now_ms, 0);
        }
    }
    return hold_cmd(now_ms, 0);
}

}  // namespace boat
