#include "boat_vision_core.hpp"

namespace boat {

void VisionCore::init(const CameraModel &camera, int need_hits, float gate_ratio,
                      const ChannelPairConfig &channel_cfg)
{
    camera_ = camera;
    channel_cfg_ = channel_cfg;
    confirmer_.config(need_hits, gate_ratio);
    confirmer_.reset();
    target_confirmed_ = false;
    channel_found_ = false;
    target_index_ = -1;
    confirmed_ = buoy::Detection{};
    pair_ = ChannelPair{};
    target_ = TargetObservation{};
    channel_ = ChannelObservation{};
}

bool VisionCore::update(const buoy::Detection *raw, int n, uint32_t now_ms,
                        MissionPhase phase,
                        TargetObservation *target,
                        ChannelObservation *channel)
{
    target_confirmed_ = confirmer_.update(raw, n, camera_.width, confirmed_);
    target_index_ = confirmer_.last_index();

    TargetObservation tgt;
    if (target_confirmed_) {
        int conf_pct = (int)(confirmed_.score * 100.0f + 0.5f);
        if (conf_pct < 0) {
            conf_pct = 0;
        }
        if (conf_pct > 100) {
            conf_pct = 100;
        }
        tgt.visible = true;
        tgt.bearing_ddeg = camera_.bearing_ddeg(confirmed_.cx);
        tgt.distance_cm = camera_.distance_cm(confirmed_.h);
        tgt.confidence = (uint8_t)conf_pct;
    }
    tgt.timestamp_ms = now_ms;
    target_ = tgt;

    // 出港/绕行/盲转时，通道配对要排除当前跟踪的目标；返航时不排除
    const bool exclude_target = (phase == MissionPhase::kOutbound ||
                                 phase == MissionPhase::kOrbit ||
                                 phase == MissionPhase::kOrbitBlind ||
                                 phase == MissionPhase::kTargetHold);
    const int exclude = (exclude_target && n > 0) ? target_index_ : -1;
    channel_found_ = find_channel_pair(
        raw, n, camera_.width, camera_.height, exclude, channel_cfg_, &pair_);

    ChannelObservation ch;
    if (channel_found_) {
        ch.visible = true;
        ch.symmetric = pair_.symmetric;
        ch.close = pair_.close;
        ch.midpoint_bearing_ddeg = camera_.bearing_ddeg(pair_.midpoint_x);
        ch.distance_cm = 0xFFFF;  // 通道浮漂高度还没标定
        ch.confidence = 0;
    }
    ch.timestamp_ms = now_ms;
    channel_ = ch;

    if (target != nullptr) {
        *target = target_;
    }
    if (channel != nullptr) {
        *channel = channel_;
    }
    return target_confirmed_ || channel_found_;
}

}  // namespace boat
