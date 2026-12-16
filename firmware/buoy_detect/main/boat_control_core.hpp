/*
 * 50 ms 控制循环的核心逻辑（不依赖 ESP-IDF，PC 上可测）。
 *
 * 把“串口字节 → 状态帧 → mission/EchoWatch → 视觉 → 命令 + seq”这段胶水
 * 从 app_main.cpp 里抽出来，这样 host 测试可以覆盖：
 *   - 状态帧解析/多帧/噪声重同步
 *   - 状态帧自动/解锁 → OUTBOUND
 *   - 视觉观测 → ORBIT
 *   - 视觉时间戳过期 → TARGET_HOLD/CHANNEL_HOLD
 *   - echo 连续 6 帧不前进 → COMMAND_REJECT
 *   - 链路超时 → LINK_LOST
 */
#pragma once

#include <cstdint>

#include "boat_mission.hpp"
#include "boat_proto_v29.hpp"

namespace boat {

class ControlCore {
public:
    ControlCore() = default;

    /** 喂入串口原始字节（状态帧）；now_ms 用于 mission 的链路超时。 */
    void feed_uart(const uint8_t *data, int len, uint32_t now_ms);

    /** 更新最新一份原始相机观测；时间戳过期在 tick() 里处理。 */
    void set_vision(const TargetObservation &target, const ChannelObservation &channel);

    /**
     * 每 50 ms 调用一次。
     * 返回 true 表示要发送 out（已经填好 seq）；
     * 返回 false 表示 mission 已 DONE，不再发。
     */
    bool tick(uint32_t now_ms, v2::Command *out);

    /** 视觉急停：让 mission 持续发 STOP，直到状态帧 bit3=0。 */
    void request_emergency_stop() { mission_.request_emergency_stop(); }

    MissionPhase phase() const { return mission_.phase(); }
    bool auto_active() const { return mission_.last_state().auto_mode; }
    bool link_lost() const { return mission_.link_lost(); }
    const v2::State &last_state() const { return mission_.last_state(); }
    const MissionConfig &config() const { return mission_.config(); }

    uint32_t state_frames() const { return state_frames_; }
    uint32_t command_reject_count() const { return command_reject_count_; }
    bool last_target_visible() const { return last_target_visible_; }
    bool last_channel_visible() const { return last_channel_visible_; }

    const Mission &mission() const { return mission_; }
    Mission &mission() { return mission_; }

private:
    Mission mission_;
    v2::FrameParser parser_;
    v2::EchoWatch echo_watch_;
    v2::SeqCounter seq_;

    TargetObservation target_;
    ChannelObservation channel_;

    uint32_t state_frames_ = 0;
    uint32_t command_reject_count_ = 0;
    bool last_target_visible_ = false;
    bool last_channel_visible_ = false;
};

}  // namespace boat
