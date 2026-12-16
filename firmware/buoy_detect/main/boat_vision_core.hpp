/*
 * 相机检测结果 → 目标/通道观测的核心逻辑（不依赖 ESP-IDF，PC 可测）。
 *
 * 把 app_main.cpp 相机循环里的：
 *   HSV 候选 → Confirmer 跟踪/确认 → CameraModel 方位角/距离
 *   → 通道配对（按阶段排除当前目标）→ 带时间戳的观测
 * 抽成 VisionCore。依赖 phase 决定是否把跟踪目标从通道配对里排除。
 */
#pragma once

#include <cstdint>

#include "boat_camera.hpp"
#include "boat_channel.hpp"
#include "boat_mission.hpp"
#include "buoy_track.hpp"

namespace boat {

class VisionCore {
public:
    void init(const CameraModel &camera, int need_hits, float gate_ratio,
              const ChannelPairConfig &channel_cfg);

    /**
     * 喂入本帧 HSV 原始候选。
     * 返回 true 表示目标已确认或找到通道配对。
     */
    bool update(const buoy::Detection *raw, int n, uint32_t now_ms,
                MissionPhase phase,
                TargetObservation *target,
                ChannelObservation *channel);

    bool target_confirmed() const { return target_confirmed_; }
    bool channel_found() const { return channel_found_; }
    int target_index() const { return target_index_; }
    int hits() const { return confirmer_.hits(); }
    const buoy::Detection &confirmed() const { return confirmed_; }
    const ChannelPair &pair() const { return pair_; }
    const TargetObservation &target() const { return target_; }
    const ChannelObservation &channel() const { return channel_; }

private:
    buoy::Confirmer confirmer_;
    CameraModel camera_;
    ChannelPairConfig channel_cfg_;

    bool target_confirmed_ = false;
    bool channel_found_ = false;
    int target_index_ = -1;
    buoy::Detection confirmed_;
    ChannelPair pair_;
    TargetObservation target_;
    ChannelObservation channel_;
};

}  // namespace boat
