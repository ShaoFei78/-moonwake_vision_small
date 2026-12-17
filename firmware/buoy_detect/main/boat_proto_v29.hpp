/*
 * 串口协议 v2.9 · 视觉 → 下位机链路（ESP32 侧协议模块）
 *
 * 与 ESP-IDF 解耦：本文件只做字节编解码、CRC、字节流重同步、序号和状态心跳，
 * 不碰 UART / FreeRTOS，方便在 PC 上用 g++ 做单元测试。
 *
 * 协议要点（详见 protocol/串口协议v2.9.1-精简版.docx）：
 *   - 固定 16 字节，小端
 *   - 命令帧：A5 5A 02 01 | seq | mode | angle(int16,0.1°) | dist(uint16,cm)
 *             | conf(uint8) | speed(int8,%) | flags | timestamp(uint16,ms) | crc
 *   - 状态帧：A5 5A 02 02 | seq | status | actual_mode | reserved
 *             | heading(int16,0.1°) | yaw_rate(int16,0.1°/s) | battery(0.1V)
 *             | flags(cmd_executed) | echo_seq | crc
 *   - CRC-8/SMBUS：多项式 0x07，初值 0，覆盖前 15 字节
 */
#pragma once

#include <cstddef>
#include <cstdint>

namespace boat {
namespace v2 {

constexpr size_t kFrameSize = 16;
constexpr uint8_t kSync0 = 0xA5;
constexpr uint8_t kSync1 = 0x5A;
constexpr uint8_t kVersion = 0x02;
constexpr uint8_t kTypeCommand = 0x01;
constexpr uint8_t kTypeState = 0x02;

/** 命令模式（协议第 3 节） */
enum class Mode : uint8_t {
    kStop = 0,
    kHold = 1,
    kHeading = 2,  // 备用，本任务链不用
    kTrack = 3,
    kReturn = 4,   // 保留，本任务链不用
};

/** 命令帧 flags（字节 12） */
constexpr uint8_t kFlagAngleValid = 1u << 0;
constexpr uint8_t kFlagHoldHeading = 1u << 1;
constexpr uint8_t kFlagOpenLoop = 1u << 2;  // TRACK 专用：无目标盲转/开环，只看 angle

/** 视觉 → 下位机命令帧的字段形式 */
struct Command {
    uint8_t seq = 0;
    Mode mode = Mode::kHold;
    int16_t angle_ddeg = 0;      // 0.1°；TRACK: 相对方位角，右正左负
    uint16_t distance_cm = 0xFFFF;  // 0xFFFF = 无效
    uint8_t confidence = 0;      // 0..100
    int8_t speed_pct = 0;        // -100..+100
    bool angle_valid = false;    // 只有 TRACK 的 "有目标" 有意义
    bool hold_heading = false;   // 仅 TRACK 且 speed=0 时有意义
    bool open_loop = false;      // 仅 TRACK：盲转/开环，angle 有效，distance/confidence 可无效
    uint16_t timestamp_ms = 0;   // 视觉侧毫秒，诊断用
};

/** 下位机 → 视觉状态帧的字段形式 */
struct State {
    uint8_t seq = 0;
    bool armed = false;          // status bit0
    bool fault = false;          // status bit1
    bool estop = false;          // status bit2
    bool auto_mode = false;      // status bit3：1 = 控制权在视觉
    Mode mode = Mode::kStop;     // 实际模式（字节 6）
    int16_t heading_ddeg = 0;    // 相对航向 0..3600，0.1°
    int16_t yaw_rate_ddeg_s = 0; // 0.1°/s
    uint8_t battery_v10 = 0;     // 0.1 V；0 = 传感器未就绪
    bool cmd_executed = false;   // flags bit0；0 时 echo_seq 无意义
    uint8_t echo_seq = 0;
};

inline const char *mode_name(Mode m)
{
    switch (m) {
    case Mode::kStop: return "STOP";
    case Mode::kHold: return "HOLD";
    case Mode::kHeading: return "HEADING";
    case Mode::kTrack: return "TRACK";
    case Mode::kReturn: return "RETURN";
    default: return "?";
    }
}

/** CRC-8/SMBUS：poly=0x07，init=0，MSB first，无反射、无终值异或 */
uint8_t crc8(const uint8_t *data, size_t len);

// ---------------------------------------------------------------------------
// 组帧 / 解帧
// ---------------------------------------------------------------------------

/** 常用命令构造函数。默认值按协议填，避免手写标志位出错。 */
Command make_stop(uint8_t seq, uint16_t timestamp_ms = 0);
Command make_hold(uint8_t seq, int8_t speed_pct = 0, uint16_t timestamp_ms = 0);
Command make_heading(uint8_t seq, int16_t angle_ddeg, uint16_t timestamp_ms = 0);
Command make_track(uint8_t seq, int16_t angle_ddeg, uint16_t distance_cm,
                   uint8_t confidence, int8_t speed_pct, bool hold_heading,
                   uint16_t timestamp_ms = 0, bool open_loop = false);

/**
 * 组一帧命令。flags 由 mode + angle_valid/hold_heading/open_loop 统一生成：
 *   - HEADING：bit0 恒 1
 *   - TRACK：bit0 = angle_valid，bit1 = hold_heading，bit2 = open_loop（盲转）
 *   - STOP / HOLD / RETURN：flags = 0（角度字段写 0）
 * 参数越界返回 false（不会生成非法帧）。
 */
bool encode_command(const Command &cmd, uint8_t out[kFrameSize]);

/** 解一帧命令（自检/回环用）。校验同步字、版本、类型、CRC。 */
bool decode_command(const uint8_t in[kFrameSize], Command *out);

/** 解一帧状态帧。校验同步字、版本、类型、CRC。 */
bool decode_state(const uint8_t in[kFrameSize], State *out);

// ---------------------------------------------------------------------------
// 字节流解析：从半包/噪声/A5 5A 假同步中恢复
// ---------------------------------------------------------------------------

/**
 * 串口是字节流，一次中断可能只来 1 个字节，也可能一次来一包。
 * 每收到 1 字节调用 feed()，凑够 16 字节且校验通过时返回 true。
 *
 * 坏帧只丢 1 字节再重新找同步字（协议 7.1），不会把整段缓存清空；
 * 同步字命中后必须 CRC 通过才算真帧。
 */
class FrameParser {
public:
    bool feed(uint8_t byte, uint8_t out[kFrameSize]);
    void reset() { len_ = 0; }

private:
    void shift_one();

    uint8_t buf_[kFrameSize] = {};
    size_t len_ = 0;
};

// ---------------------------------------------------------------------------
// 序号 / 状态心跳 / echo_seq
// ---------------------------------------------------------------------------

/** 逐帧 +1、回绕的序号发生器；上电从 0 开始。 */
class SeqCounter {
public:
    explicit SeqCounter(uint8_t start = 0) : next_(start) {}
    uint8_t next()
    {
        const uint8_t s = next_;
        next_ = static_cast<uint8_t>(next_ + 1);
        return s;
    }
    uint8_t peek() const { return next_; }
    void reset(uint8_t start = 0) { next_ = start; }

private:
    uint8_t next_;
};

/** 状态帧到达看门狗：协议 5.5，连续约 500 ms（20 Hz × 10 帧）没状态帧 → 链路丢失 */
constexpr uint32_t kStateTimeoutMs = 500;

class StateLink {
public:
    void on_state(const State &st, uint32_t now_ms);
    /** 从未收到过状态帧，或距上次收到 >= 500 ms */
    bool lost(uint32_t now_ms) const;
    bool have_state() const { return have_; }
    uint32_t last_rx_ms() const { return last_ms_; }
    uint32_t frames() const { return frames_; }
    const State &last() const { return last_; }
    void reset();

private:
    State last_{};
    bool have_ = false;
    uint32_t last_ms_ = 0;
    uint32_t frames_ = 0;
};

/** 用 echo_seq 估算“我发出的第 seq 条命令走到哪了” */
struct EchoStatus {
    bool executed = false;   // cmd_executed 且 echo_seq == 发出的 seq
    bool in_flight = false;  // 1..127：还在路上
    bool invalid = false;    // cmd_executed=0（echo 无意义）或差值 >=128
    uint8_t diff = 0;        // (发出的 seq - echo_seq) & 0xFF
};

EchoStatus echo_status(uint8_t sent_seq, const State &st);

/**
 * 确认某条关键命令是否被下位机接受（协议 7.2 的 6 个状态帧规则）。
 *
 * 用法：只在“模式/参数发生变化”的那一帧 arm(seq)，不要对 50 ms 心跳每帧 arm。
 * 每次收到状态帧调用 update()：
 *   - echo_seq 等于本命令序号          → Executed
 *   - echo_seq 已经跳到更新的序号      → Superseded（本帧被跳过/未执行）
 *   - 连续 6 个状态帧（约 300 ms）仍未  → Timeout（未接受 → 视觉应降级 HOLD）
 *   - 期间 ships 处于 MANUAL（bit3=0）  → 不计数，保持 Pending
 */
class AckTracker {
public:
    enum class Result : uint8_t {
        kIdle,
        kPending,
        kExecuted,
        kSuperseded,
        kTimeout,
    };
    static constexpr int kNotAcceptedStateFrames = 6;

    void arm(uint8_t seq);
    Result update(const State &st);
    void clear();
    Result result() const { return result_; }
    uint8_t seq() const { return seq_; }
    int state_frames() const { return frames_; }

private:
    bool armed_ = false;
    bool done_ = false;
    uint8_t seq_ = 0;
    int frames_ = 0;
    Result result_ = Result::kIdle;
};

/**
 * 命令链路看门狗（协议 7.2 的“6 个状态帧没前进”）。
 *
 * 视觉每 50 ms 发一条新序号；只要下位机在正常执行，echo_seq 就会跟着前进。
 * 连续 6 个状态帧（约 300 ms）echo_seq 不前进，或 cmd_executed 一直为 0，
 * 就认为当前命令没有被接受（未实现/参数错/序号窗口拒绝），应降级为 HOLD。
 *
 * 只在 AUTO（bit3=1）且没有故障/急停时计数：MANUAL 下下位机本来就不执行
 * 视觉命令，echo_seq 不动是正常的。
 */
class EchoWatch {
public:
    static constexpr int kStallStateFrames = 6;

    void reset();
    /** 喂入一帧状态；返回 true 表示连续 6 帧没有前进，应该降级 HOLD。 */
    bool on_state(const State &st);
    int stall_frames() const { return stall_frames_; }

private:
    bool have_echo_ = false;
    uint8_t last_echo_ = 0;
    int stall_frames_ = 0;
};

}  // namespace v2
}  // namespace boat
