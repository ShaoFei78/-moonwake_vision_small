#include "boat_control_core.hpp"

namespace boat {

void ControlCore::feed_uart(const uint8_t *data, int len, uint32_t now_ms)
{
    if (data == nullptr || len <= 0) {
        return;
    }
    uint8_t frame[16];
    for (int i = 0; i < len; ++i) {
        if (!parser_.feed(data[i], frame)) {
            continue;
        }
        v2::State st;
        if (!v2::decode_state(frame, &st)) {
            continue;
        }
        mission_.on_state(st, now_ms);
        ++state_frames_;

        if (echo_watch_.on_state(st)) {
            const MissionPhase phase = mission_.phase();
            if (phase != MissionPhase::kCommandReject &&
                phase != MissionPhase::kStopHandshake &&
                phase != MissionPhase::kEmergencyStop &&
                phase != MissionPhase::kDone) {
                mission_.notify_command_rejected();
                ++command_reject_count_;
            }
        }
    }
}

void ControlCore::set_vision(const TargetObservation &target,
                             const ChannelObservation &channel)
{
    target_ = target;
    channel_ = channel;
}

bool ControlCore::tick(uint32_t now_ms, v2::Command *out)
{
    TargetObservation tgt = target_;
    ChannelObservation ch = channel_;
    const MissionConfig &cfg = mission_.config();

    // 相机任务卡住时，观测时间戳会变旧，按 mission 的超时降级为不可见
    if (tgt.visible &&
        (uint32_t)(now_ms - tgt.timestamp_ms) > cfg.target_lost_ms) {
        tgt.visible = false;
    }
    if (ch.visible &&
        (uint32_t)(now_ms - ch.timestamp_ms) > cfg.channel_lost_ms) {
        ch.visible = false;
    }
    last_target_visible_ = tgt.visible;
    last_channel_visible_ = ch.visible;

    mission_.on_vision(tgt, ch, now_ms);
    v2::Command cmd = mission_.tick(now_ms);
    if (!mission_.should_send()) {
        return false;
    }

    cmd.seq = seq_.next();
    if (out != nullptr) {
        *out = cmd;
    }
    return true;
}

}  // namespace boat
