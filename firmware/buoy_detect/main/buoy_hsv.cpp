#include "buoy_hsv.hpp"

#include "esp_heap_caps.h"
#include "esp_log.h"

namespace buoy {

static const char *TAG = "buoy_hsv";
static constexpr int MAX_LABELS = 16384;

static inline uint16_t uf_find(uint16_t *p, uint16_t x)
{
    while (p[x] != x) {
        p[x] = p[p[x]];
        x = p[x];
    }
    return x;
}

static inline void uf_union(uint16_t *p, uint16_t a, uint16_t b)
{
    a = uf_find(p, a);
    b = uf_find(p, b);
    if (a == b) {
        return;
    }
    if (a < b) {
        p[b] = a;
    } else {
        p[a] = b;
    }
}

HsvDetector::~HsvDetector()
{
    if (label_)  { heap_caps_free(label_);  label_ = nullptr; }
    if (parent_) { heap_caps_free(parent_); parent_ = nullptr; }
    if (blob_)   { heap_caps_free(blob_);   blob_ = nullptr; }
}

bool HsvDetector::init(int width, int height)
{
    if (width <= 0 || height <= 0) {
        return false;
    }
    width_ = width;
    height_ = height;
    blob_cap_ = width * height / 2 + 1;
    if (blob_cap_ > MAX_LABELS) {
        blob_cap_ = MAX_LABELS;
    }
    const size_t n = (size_t)width * height;

    // label 是热点（每像素多次随机访问），优先放内部 RAM；放不下再退 PSRAM
    label_ = (uint16_t *)heap_caps_malloc(n * sizeof(uint16_t),
                                          MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    label_in_psram_ = false;
    if (!label_) {
        label_ = (uint16_t *)heap_caps_malloc(n * sizeof(uint16_t),
                                              MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        label_in_psram_ = true;
    }
    parent_ = (uint16_t *)heap_caps_malloc(blob_cap_ * sizeof(uint16_t),
                                           MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!parent_) {
        parent_ = (uint16_t *)heap_caps_malloc(blob_cap_ * sizeof(uint16_t),
                                               MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    blob_ = (Blob *)heap_caps_malloc(blob_cap_ * sizeof(Blob),
                                     MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!blob_) {
        blob_ = (Blob *)heap_caps_malloc(blob_cap_ * sizeof(Blob),
                                         MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (!label_ || !parent_ || !blob_) {
        ESP_LOGE(TAG, "内存分配失败 (%dx%d)", width, height);
        return false;
    }
    ESP_LOGI(TAG, "初始化 %dx%d  label=%u KB(%s)  堆剩余内部 %u KB / PSRAM %u KB",
             width, height, (unsigned)(n * 2 / 1024),
             label_in_psram_ ? "PSRAM" : "内部RAM",
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
    return true;
}

/**
 * 阈值判据 + 连通域第一遍扫描，融合在同一个循环里完成（不需要 mask 缓冲）。
 *
 * 颜色判据由 hsv_accept<DOM>() 完成（DOM = 0/1/2 对应 R/G/B 主通道）。
 * 这里用模板参数把主通道在编译期定死，热循环里没有额外分支。
 */
template <int DOM>
int HsvDetector::label_pass_impl(const uint8_t *src, int w, int h)
{
    const HsvConfig &c = cfg_;
    const bool be = c.rgb565_big_endian;
    uint16_t next = 1;
    fg_ = 0;

    for (int y = 0; y < h; ++y) {
        const uint8_t *row = src + (size_t)y * w * 2;
        for (int x = 0; x < w; ++x) {
            const size_t i = (size_t)y * w + x;
            const uint8_t b0 = row[x * 2 + (be ? 0 : 1)];
            const uint8_t b1 = row[x * 2 + (be ? 1 : 0)];
            const uint16_t px = (uint16_t)((b0 << 8) | b1);

            const int r5 = (px >> 11) & 0x1F;
            const int g6 = (px >> 5) & 0x3F;
            const int b5 = px & 0x1F;
            const int r = (r5 << 3) | (r5 >> 2);
            const int g = (g6 << 2) | (g6 >> 4);
            const int b = (b5 << 3) | (b5 >> 2);

            if (!hsv_accept<DOM>(r, g, b, c)) {
                label_[i] = 0;
                continue;
            }
            ++fg_;

            uint16_t cand[4];
            int nc = 0;
            if (x > 0 && label_[i - 1])                 { cand[nc++] = label_[i - 1]; }
            if (y > 0) {
                if (x > 0 && label_[i - w - 1])         { cand[nc++] = label_[i - w - 1]; }
                if (label_[i - w])                      { cand[nc++] = label_[i - w]; }
                if (x < w - 1 && label_[i - w + 1])     { cand[nc++] = label_[i - w + 1]; }
            }
            if (nc == 0) {
                if (next >= blob_cap_) {
                    label_[i] = 0;
                    continue;
                }
                label_[i] = next;
                parent_[next] = next;
                ++next;
            } else {
                uint16_t m = cand[0];
                for (int k = 1; k < nc; ++k) {
                    if (cand[k] < m) { m = cand[k]; }
                }
                label_[i] = m;
                for (int k = 0; k < nc; ++k) {
                    uf_union(parent_, m, cand[k]);
                }
            }
        }
    }
    return next - 1;
}

int HsvDetector::label_pass(const uint8_t *src, int w, int h)
{
    switch (cfg_.dominant_channel) {
    case 0:  return label_pass_impl<0>(src, w, h);  // 红色
    case 2:  return label_pass_impl<2>(src, w, h);  // 蓝色
    default: return label_pass_impl<1>(src, w, h);  // 绿色
    }
}

int HsvDetector::detect(const uint8_t *rgb565, int width, int height,
                        Detection *out, int want)
{
    if (!rgb565 || !out || want <= 0 || width != width_ || height != height_) {
        return 0;
    }
    const int nlab = label_pass(rgb565, width, height);

    for (int r = 1; r <= nlab; ++r) {
        blob_[r].area = 0;
        blob_[r].sumx = 0;
        blob_[r].sumy = 0;
        blob_[r].minx = 32767;
        blob_[r].miny = 32767;
        blob_[r].maxx = -1;
        blob_[r].maxy = -1;
    }
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const size_t i = (size_t)y * width + x;
            const uint16_t l = label_[i];
            if (!l) {
                continue;
            }
            const uint16_t r = uf_find(parent_, l);
            Blob &b = blob_[r];
            ++b.area;
            b.sumx += (uint32_t)x;
            b.sumy += (uint32_t)y;
            if (x < b.minx) { b.minx = (int16_t)x; }
            if (y < b.miny) { b.miny = (int16_t)y; }
            if (x > b.maxx) { b.maxx = (int16_t)x; }
            if (y > b.maxy) { b.maxy = (int16_t)y; }
        }
    }

    const int total = width * height;
    int min_area = cfg_.min_area;
    if (min_area <= 0) {
        min_area = (int)(cfg_.min_area_ratio * total);
        if (min_area < 16) {
            min_area = 16;
        }
    }
    const int max_area = (cfg_.max_area_ratio > 0)
                             ? (int)(cfg_.max_area_ratio * total)
                             : total;

    struct Cand { Detection d; };
    static Cand cands[64];
    int found = 0;
    for (int r = 1; r <= nlab; ++r) {
        if (blob_[r].area == 0 || parent_[r] != (uint16_t)r) {
            continue;
        }
        const int area = (int)blob_[r].area;
        if (area < min_area || area > max_area) {
            continue;
        }
        if (found >= 64) {
            break;
        }
        Detection &d = cands[found++].d;
        d.x = blob_[r].minx;
        d.y = blob_[r].miny;
        d.w = blob_[r].maxx - blob_[r].minx + 1;
        d.h = blob_[r].maxy - blob_[r].miny + 1;
        d.cx = (int)(blob_[r].sumx / blob_[r].area);
        d.cy = (int)(blob_[r].sumy / blob_[r].area);
        d.area = area;
        d.score = (d.w * d.h > 0) ? (float)area / (float)(d.w * d.h) : 0.0f;
    }

    const int take = (found < want) ? found : want;
    for (int k = 0; k < take; ++k) {
        int best = k;
        for (int j = k + 1; j < found; ++j) {
            if (cands[j].d.area > cands[best].d.area) {
                best = j;
            }
        }
        if (best != k) {
            Detection t = cands[k].d;
            cands[k].d = cands[best].d;
            cands[best].d = t;
        }
        out[k] = cands[k].d;
    }
    return take;
}

}  // namespace buoy
