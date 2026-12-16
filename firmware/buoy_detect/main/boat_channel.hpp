/*
 * 通道左右浮漂配对（视觉侧）
 *
 * 出发通道两侧有两个浮漂，绕行完成后要靠“左右浮漂对称、距离相近”确认
 * 回到通道。这里的输入是 HSV 检测器给出的候选框（按面积降序），
 * 输出是某一对候选的配对结果；方位角/距离换算由相机层负责。
 *
 * 只做几何配对，不依赖画面内容，所以可在 PC 上用合成候选框测试。
 */
#pragma once

#include "buoy_hsv.hpp"

namespace boat {

struct ChannelPairConfig {
    /** 左右两个候选面积相对差上限：|A-B| / max(A,B) */
    float size_tolerance = 0.50f;
    /** 左右垂直位置差上限（相对图像高度） */
    float y_tolerance = 0.20f;
    /** 两个候选的最小水平间距（相对图像宽度） */
    float min_gap_ratio = 0.10f;
    /** 通道中点离画面中心的允许偏差（相对图像宽度） */
    float symmetry_tolerance = 0.08f;
    /**
     * “够近”判断：两个候选平均框高 / 图像高度 >= 该值。
     * 0 表示不启用（对应 MissionConfig::require_channel_close=false）。
     */
    float close_height_ratio = 0.0f;
    /** 同一对候选的填充率差上限（可选；0..1） */
    float fill_tolerance = 0.40f;
};

struct ChannelPair {
    bool visible = false;
    bool symmetric = false;
    bool close = false;
    int left_index = -1;
    int right_index = -1;
    int midpoint_x = 0;
    int midpoint_y = 0;
    float average_area = 0.0f;
    float average_height_ratio = 0.0f;
};

/**
 * 从 HSV 候选里找一对最像“左右通道浮漂”的框。
 *
 * exclude_index：可排除中间浮标的索引（-1 表示不排除）。
 * 相机层通常把当前跟踪到的中间浮标索引传进来，避免把它和一侧浮漂配成一对。
 *
 * 返回 true 表示找到一对满足 size/y/gap 条件的候选，结果写入 out。
 * 是否对称、是否够近只写标志，不参与筛选。
 */
bool find_channel_pair(const buoy::Detection *dets, int n, int img_w, int img_h,
                       int exclude_index, const ChannelPairConfig &cfg,
                       ChannelPair *out);

}  // namespace boat
