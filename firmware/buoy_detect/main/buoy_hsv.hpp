#pragma once

#include <cstdint>

namespace buoy {

/**
 * 检测参数。所有阈值都是 OpenCV 口径：H 0~180，S/V 0~255。
 *
 * 2026-12-16 红色浮标改造：
 *   - 默认参数改成红色：R 为最大通道，色相跨 0 环绕（H∈[0,10] ∪ [170,180]）
 *   - 支持两段色相；绿色时期的单段 H[35,80] 用 green_legacy() 保留做回归
 *   - dominant_channel：0=R，1=G，2=B
 *   - 红色默认值只是“起调值”，实际参数必须用红色照片重新网格搜索
 */
struct HsvConfig {
    /** 两段色相（OpenCV 0~180，整数）。红色跨 0 环绕，所以要两段。 */
    int h1_min = 0;
    int h1_max = 10;
    int h2_min = 170;
    int h2_max = 180;
    /** false 时只看 h1 区间（绿色旧参数就是这种情况） */
    bool hue_two_ranges = true;

    int s_min = 70;
    int v_min = 50;
    int v_max = 255;

    /** 主通道：0=R，1=G，2=B。红色=0。 */
    uint8_t dominant_channel = 0;

    /** 最小连通域面积（像素）。<=0 时按 min_area_ratio × 图像面积自动算。 */
    int min_area = 0;
    /** 面积占比下限。4.7e-4 时 320x240 图上约 36 像素（靠时序确认挡噪点）。 */
    float min_area_ratio = 4.7e-4f;
    /** 最大面积占比，防止整片颜色被当成目标（0 表示不限）。 */
    float max_area_ratio = 0.5f;

    /** RGB565 字节序。接相机后必须实测确认。 */
    bool rgb565_big_endian = true;

    /** 红色浮标的起调参数（2026-12-16，尚未用红色照片调参）。 */
    static HsvConfig red_default() { return HsvConfig(); }

    /** 绿色时期参数，仅用于旧图回归，不要用于红色任务。 */
    static HsvConfig green_legacy()
    {
        HsvConfig c;
        c.h1_min = 35;
        c.h1_max = 80;
        c.hue_two_ranges = false;
        c.dominant_channel = 1;
        return c;
    }
};

struct Detection {
    int x = 0, y = 0, w = 0, h = 0;   // 外接框（像素）
    int cx = 0, cy = 0;               // 质心
    int area = 0;                     // 连通域面积
    float score = 0.0f;               // 填充率 = 面积/外接框面积
};

/**
 * 单个像素的 HSV 判据。设备端热循环和 PC 单元测试共用这一个函数。
 *
 * DOM = 0/1/2 分别表示 R/G/B 为主通道。模板参数是编译期常量，
 * 热循环里不会多出分支。H 口径与 OpenCV 0~180 一致：
 *   R 最大：H = 30*(G-B)/Δ，负数加 180
 *   G 最大：H = 60 + 30*(B-R)/Δ
 *   B 最大：H = 120 + 30*(R-G)/Δ
 *
 * 判据顺序：主通道最大 → V 范围 → S 下限 → H 区间。
 */
template <int DOM>
inline bool hsv_accept(int r, int g, int b, const HsvConfig &c)
{
    const int mx = (g >= r) ? ((g >= b) ? g : b) : ((r >= b) ? r : b);
    const int mn = (g <= r) ? ((g <= b) ? g : b) : ((r <= b) ? r : b);
    const int d = mx - mn;

    bool dom;
    if constexpr (DOM == 0) {
        dom = (r >= g && r >= b);
    } else if constexpr (DOM == 1) {
        dom = (g >= r && g >= b);
    } else {
        dom = (b >= r && b >= g);
    }
    if (d <= 0 || !dom) {
        return false;
    }
    if (mx < c.v_min || mx > c.v_max) {
        return false;
    }
    if (255 * d < c.s_min * mx) {
        return false;
    }

    int h;
    if constexpr (DOM == 0) {
        h = (30 * (g - b)) / d;
        if (h < 0) {
            h += 180;
        }
    } else if constexpr (DOM == 1) {
        h = 60 + (30 * (b - r)) / d;
    } else {
        h = 120 + (30 * (r - g)) / d;
    }

    const bool in1 = (h >= c.h1_min && h <= c.h1_max);
    const bool in2 = c.hue_two_ranges && (h >= c.h2_min && h <= c.h2_max);
    return in1 || in2;
}

/**
 * HSV 浮标检测器（纯整数、无形态学、阈值与连通域一遍完成）。
 *
 * 相对 moonwake_camera/hsv_detector.cpp 的改动：
 *   1. 去掉对二值图再做 adaptiveThreshold（实测是空操作）
 *   2. 去掉形态学（PC 实测检出率反而从 0.9920 升到 0.9940）
 *   3. 色相判据整数化，除法只发生在通过前三条判据的少数像素上
 *   4. 阈值计算与连通域第一遍扫描融合，不再需要 mask 缓冲
 *   5. 2026-12-16：支持红色（R 最大 + 两段色相跨 0）、绿色旧参数保留
 */
class HsvDetector {
public:
    HsvDetector() = default;
    ~HsvDetector();

    bool init(int width, int height);
    void set_config(const HsvConfig &cfg) { cfg_ = cfg; }
    const HsvConfig &config() const { return cfg_; }

    /** 检测一帧。返回检出数量；按面积从大到小填入 out[0..n-1]。 */
    int detect(const uint8_t *rgb565, int width, int height,
               Detection *out, int want = 1);

    /** 上一帧的前景像素数，调试用。 */
    int last_foreground() const { return fg_; }

private:
    template <int DOM>
    int label_pass_impl(const uint8_t *src, int w, int h);
    int label_pass(const uint8_t *src, int w, int h);

    int width_ = 0, height_ = 0;
    HsvConfig cfg_;
    int fg_ = 0;

    bool label_in_psram_ = false;
    uint16_t *label_ = nullptr;   // w*h
    uint16_t *parent_ = nullptr;  // blob_cap
    struct Blob {
        uint32_t area, sumx, sumy;
        int16_t minx, miny, maxx, maxy;
    };
    Blob *blob_ = nullptr;
    int blob_cap_ = 0;
};

}  // namespace buoy
