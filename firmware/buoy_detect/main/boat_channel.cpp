#include "boat_channel.hpp"

#include <cmath>
#include <cstdlib>

namespace boat {

bool find_channel_pair(const buoy::Detection *dets, int n, int img_w, int img_h,
                       int exclude_index, const ChannelPairConfig &cfg,
                       ChannelPair *out)
{
    if (!out) {
        return false;
    }
    *out = ChannelPair{};
    if (!dets || n < 2 || img_w <= 0 || img_h <= 0) {
        return false;
    }

    int best_left = -1;
    int best_right = -1;
    float best_score = -1.0f;

    for (int i = 0; i < n; ++i) {
        if (i == exclude_index) {
            continue;
        }
        for (int j = i + 1; j < n; ++j) {
            if (j == exclude_index) {
                continue;
            }
            const buoy::Detection &a = dets[i];
            const buoy::Detection &b = dets[j];
            if (a.cx == b.cx) {
                continue;
            }
            const bool a_is_left = a.cx < b.cx;
            const buoy::Detection &l = a_is_left ? a : b;
            const buoy::Detection &r = a_is_left ? b : a;
            const int li = a_is_left ? i : j;
            const int ri = a_is_left ? j : i;

            const int gap = r.cx - l.cx;
            if (gap < static_cast<int>(cfg.min_gap_ratio * img_w)) {
                continue;
            }

            const int max_area_i = (l.area > r.area) ? l.area : r.area;
            if (max_area_i <= 0) {
                continue;
            }
            const float max_area = static_cast<float>(max_area_i);
            const float size_diff =
                std::fabs(static_cast<float>(l.area) - static_cast<float>(r.area)) / max_area;
            if (size_diff > cfg.size_tolerance) {
                continue;
            }

            const int y_diff = std::abs(l.cy - r.cy);
            if (y_diff > static_cast<int>(cfg.y_tolerance * img_h)) {
                continue;
            }

            if (std::fabs(l.score - r.score) > cfg.fill_tolerance) {
                continue;
            }

            const float min_area = static_cast<float>((l.area < r.area) ? l.area : r.area);
            if (min_area > best_score) {
                best_score = min_area;
                best_left = li;
                best_right = ri;
            }
        }
    }

    if (best_left < 0 || best_right < 0) {
        return false;
    }

    const buoy::Detection &l = dets[best_left];
    const buoy::Detection &r = dets[best_right];
    ChannelPair p;
    p.visible = true;
    p.left_index = best_left;
    p.right_index = best_right;
    p.midpoint_x = (l.cx + r.cx) / 2;
    p.midpoint_y = (l.cy + r.cy) / 2;
    p.average_area = (static_cast<float>(l.area) + static_cast<float>(r.area)) / 2.0f;
    p.average_height_ratio =
        (static_cast<float>(l.h) + static_cast<float>(r.h)) / 2.0f / static_cast<float>(img_h);
    p.symmetric = std::abs(p.midpoint_x - img_w / 2) <=
                  static_cast<int>(cfg.symmetry_tolerance * img_w);
    if (cfg.close_height_ratio > 0.0f) {
        p.close = p.average_height_ratio >= cfg.close_height_ratio;
    }
    *out = p;
    return true;
}

}  // namespace boat
