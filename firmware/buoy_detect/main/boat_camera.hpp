/*
 * 相机像素 → 方位角 / 距离
 *
 * 方位角推导（针孔模型）：
 *     f = (width/2) / tan(HFOV/2)
 *     β = atan((cx - width/2) / f)   （右正左负）
 *
 * HFOV（水平视场角）是相机/镜头的属性，不是代码能猜出来的；
 * 默认 60° 只是占位，必须用实物标定。也可以直接给 focal_length_px。
 * 相机安装偏角 θ_cam 不在这里扣，由 boat_mission 的 MissionConfig 处理。
 */
#pragma once

#include <cmath>
#include <cstdint>

namespace boat {

struct CameraModel {
    int width = 320;
    int height = 240;
    /** 水平视场角（全角，度）。占位值，标定后替换。 */
    float horizontal_fov_deg = 60.0f;
    /** >0 时直接使用这个焦距（像素），忽略 horizontal_fov_deg。 */
    float focal_length_px = 0.0f;
    /** 画面左右镜像（相机/驱动开了 hflip 时设 true）。 */
    bool flip_horizontal = false;
    /** 浮标可见高度（厘米）。0 表示不估算距离（命令里 distance=0xFFFF）。 */
    float object_height_cm = 0.0f;

    float focal_px() const
    {
        if (focal_length_px > 0.0f) {
            return focal_length_px;
        }
        if (width <= 0 || horizontal_fov_deg <= 0.0f ||
            horizontal_fov_deg >= 180.0f) {
            return 0.0f;
        }
        constexpr float kPi = 3.14159265358979323846f;
        const float half = horizontal_fov_deg * 0.5f * kPi / 180.0f;
        return (static_cast<float>(width) * 0.5f) / std::tan(half);
    }

    /** 像素 x → 相对相机光轴的方位角（0.1°，右正左负）。 */
    int16_t bearing_ddeg(int cx) const
    {
        const float f = focal_px();
        if (f <= 0.0f) {
            return 0;
        }
        constexpr float kPi = 3.14159265358979323846f;
        float dx = static_cast<float>(cx) - static_cast<float>(width) * 0.5f;
        if (flip_horizontal) {
            dx = -dx;
        }
        const float deg = std::atan2(dx, f) * 180.0f / kPi;
        long v = std::lround(deg * 10.0f);
        if (v > 32767) {
            v = 32767;
        } else if (v < -32768) {
            v = -32768;
        }
        return static_cast<int16_t>(v);
    }

    /** 框高像素 → 距离（cm）；object_height_cm<=0 时返回 0xFFFF（无效）。 */
    uint16_t distance_cm(int bbox_h) const
    {
        const float f = focal_px();
        if (f <= 0.0f || object_height_cm <= 0.0f || bbox_h <= 0) {
            return 0xFFFF;
        }
        const float cm = f * object_height_cm / static_cast<float>(bbox_h);
        if (!(cm >= 0.0f)) {
            return 0xFFFF;
        }
        long v = std::lround(cm);
        if (v > 65534) {
            v = 65534;
        }
        return static_cast<uint16_t>(v);
    }
};

}  // namespace boat
