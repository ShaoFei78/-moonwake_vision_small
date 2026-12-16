#pragma once

#include "buoy_hsv.hpp"

namespace buoy {

/**
 * 极简目标跟踪 + 时序确认器：同一目标连续命中 N 帧才输出。
 *
 * 有多个红色候选（中间浮标 + 通道浮漂）时，不能每帧都取面积最大的那个，
 * 否则目标会从一个浮标跳到另一个。这里优先找“上一帧位置附近、尺寸相近”的候选；
 * 找不到才用面积最大的候选重新起一条轨迹。
 *
 * 目的：把 min_area 放宽到几十像素（能捞回远距离小目标），
 *       再用“持续存在”把随机噪点挡掉。
 */
class Confirmer {
public:
    /**
     * need_hits : 连续命中几帧才确认
     * gate_ratio: 允许的位移 = 画面宽 × gate_ratio
     * size_lo/hi: 允许的面积变化比例（新面积 / 上次面积）
     */
    void config(int need_hits, float gate_ratio, float size_lo = 0.5f, float size_hi = 2.0f)
    {
        need_hits_ = need_hits;
        gate_ratio_ = gate_ratio;
        size_lo_ = size_lo;
        size_hi_ = size_hi;
    }

    void reset()
    {
        has_track_ = false;
        hits_ = 0;
        misses_ = 0;
        last_area_ = 0;
        last_index_ = -1;
    }

    int hits() const { return hits_; }
    int misses() const { return misses_; }
    /** 本帧选中的候选在 raw[] 里的下标；n<=0 时为 -1。 */
    int last_index() const { return last_index_; }

    /**
     * 喂入本帧的原始候选（通常按面积降序）。
     * 返回 true 表示已确认，结果写入 out。
     */
    bool update(const Detection *raw, int n, int img_w, Detection &out)
    {
        if (n <= 0) {
            last_index_ = -1;
            if (++misses_ >= max_misses_) {
                has_track_ = false;
                hits_ = 0;
            }
            return false;
        }
        misses_ = 0;

        const int gate = (int)(gate_ratio_ * img_w) + 8;
        int chosen = 0;          // 默认：面积最大的候选
        bool matched = false;    // 是否和上一帧的轨迹匹配

        if (has_track_) {
            int best_dist2 = gate * gate + 1;
            for (int i = 0; i < n; ++i) {
                const Detection &d = raw[i];
                const int dx = d.cx - last_cx_;
                const int dy = d.cy - last_cy_;
                const int dist2 = dx * dx + dy * dy;
                if (dist2 > gate * gate) {
                    continue;
                }
                const float ratio = (last_area_ > 0)
                                        ? (float)d.area / (float)last_area_ : 0.0f;
                if (ratio < size_lo_ || ratio > size_hi_) {
                    continue;
                }
                if (dist2 < best_dist2) {
                    best_dist2 = dist2;
                    chosen = i;
                    matched = true;
                }
            }
        }

        const Detection &d = raw[chosen];
        last_index_ = chosen;
        if (!matched) {
            has_track_ = true;
            hits_ = 1;
        } else {
            ++hits_;
        }
        last_cx_ = d.cx;
        last_cy_ = d.cy;
        last_area_ = d.area;

        if (hits_ >= need_hits_) {
            out = d;
            return true;
        }
        return false;
    }

private:
    int need_hits_ = 3;
    float gate_ratio_ = 0.10f;
    int max_misses_ = 2;

    bool has_track_ = false;
    int hits_ = 0;
    int misses_ = 0;
    float size_lo_ = 0.5f;
    float size_hi_ = 2.0f;
    int last_cx_ = 0;
    int last_cy_ = 0;
    int last_area_ = 0;
    int last_index_ = -1;
};

}  // namespace buoy
