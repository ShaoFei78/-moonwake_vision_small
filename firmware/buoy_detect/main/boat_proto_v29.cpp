#include "boat_proto_v29.hpp"

#include <cstring>

namespace boat {
namespace v2 {

uint8_t crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = static_cast<uint8_t>((crc << 1) ^ ((crc & 0x80) ? 0x07 : 0));
        }
    }
    return crc;
}

static inline void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = static_cast<uint8_t>(v & 0xFF);
    p[1] = static_cast<uint8_t>(v >> 8);
}

static inline uint16_t get_u16(const uint8_t *p)
{
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

Command make_stop(uint8_t seq, uint16_t timestamp_ms)
{
    Command c;
    c.seq = seq;
    c.mode = Mode::kStop;
    c.timestamp_ms = timestamp_ms;
    return c;
}

Command make_hold(uint8_t seq, int8_t speed_pct, uint16_t timestamp_ms)
{
    Command c;
    c.seq = seq;
    c.mode = Mode::kHold;
    c.speed_pct = speed_pct;
    c.timestamp_ms = timestamp_ms;
    return c;
}

Command make_heading(uint8_t seq, int16_t angle_ddeg, uint16_t timestamp_ms)
{
    Command c;
    c.seq = seq;
    c.mode = Mode::kHeading;
    c.angle_ddeg = angle_ddeg;
    c.angle_valid = true;
    c.timestamp_ms = timestamp_ms;
    return c;
}

Command make_track(uint8_t seq, int16_t angle_ddeg, uint16_t distance_cm,
                   uint8_t confidence, int8_t speed_pct, bool hold_heading,
                   uint16_t timestamp_ms, bool open_loop)
{
    Command c;
    c.seq = seq;
    c.mode = Mode::kTrack;
    c.angle_ddeg = angle_ddeg;
    c.distance_cm = distance_cm;
    c.confidence = confidence;
    c.speed_pct = speed_pct;
    c.angle_valid = true;
    c.hold_heading = hold_heading;
    c.open_loop = open_loop;
    c.timestamp_ms = timestamp_ms;
    return c;
}

bool encode_command(const Command &cmd, uint8_t out[kFrameSize])
{
    if (!out) {
        return false;
    }
    const uint8_t mode = static_cast<uint8_t>(cmd.mode);
    if (mode > 4 || cmd.confidence > 100 ||
        cmd.speed_pct < -100 || cmd.speed_pct > 100) {
        return false;
    }

    int16_t angle = cmd.angle_ddeg;
    if (cmd.mode == Mode::kTrack) {
        if (angle < -1800 || angle > 1800) {
            return false;
        }
    } else if (cmd.mode == Mode::kHeading) {
        if (angle < 0 || angle > 3600) {
            return false;
        }
    } else {
        angle = 0;  // STOP/HOLD/RETURN 的角度字段不被使用，按协议写 0
    }

    uint8_t flags = 0;
    if (cmd.mode == Mode::kHeading) {
        flags |= kFlagAngleValid;  // 协议：HEADING 使用时 bit0 恒置 1
    } else if (cmd.mode == Mode::kTrack) {
        if (cmd.angle_valid) {
            flags |= kFlagAngleValid;
        }
        if (cmd.hold_heading) {
            flags |= kFlagHoldHeading;
        }
        if (cmd.open_loop) {
            flags |= kFlagOpenLoop;
        }
    }

    out[0] = kSync0;
    out[1] = kSync1;
    out[2] = kVersion;
    out[3] = kTypeCommand;
    out[4] = cmd.seq;
    out[5] = mode;
    put_u16(&out[6], static_cast<uint16_t>(angle));
    put_u16(&out[8], cmd.distance_cm);
    out[10] = cmd.confidence;
    out[11] = static_cast<uint8_t>(cmd.speed_pct);
    out[12] = flags;
    put_u16(&out[13], cmd.timestamp_ms);
    out[15] = crc8(out, 15);
    return true;
}

bool decode_command(const uint8_t in[kFrameSize], Command *out)
{
    if (!in || !out) {
        return false;
    }
    if (in[0] != kSync0 || in[1] != kSync1 || in[2] != kVersion ||
        in[3] != kTypeCommand) {
        return false;
    }
    if (crc8(in, 15) != in[15]) {
        return false;
    }
    Command c;
    c.seq = in[4];
    c.mode = static_cast<Mode>(in[5]);
    c.angle_ddeg = static_cast<int16_t>(get_u16(&in[6]));
    c.distance_cm = get_u16(&in[8]);
    c.confidence = in[10];
    c.speed_pct = static_cast<int8_t>(in[11]);
    c.angle_valid = (in[12] & kFlagAngleValid) != 0;
    c.hold_heading = (in[12] & kFlagHoldHeading) != 0;
    c.open_loop = (c.mode == Mode::kTrack) && ((in[12] & kFlagOpenLoop) != 0);
    c.timestamp_ms = get_u16(&in[13]);
    *out = c;
    return true;
}

bool decode_state(const uint8_t in[kFrameSize], State *out)
{
    if (!in || !out) {
        return false;
    }
    if (in[0] != kSync0 || in[1] != kSync1 || in[2] != kVersion ||
        in[3] != kTypeState) {
        return false;
    }
    if (crc8(in, 15) != in[15]) {
        return false;
    }
    State s;
    s.seq = in[4];
    s.armed = (in[5] & (1u << 0)) != 0;
    s.fault = (in[5] & (1u << 1)) != 0;
    s.estop = (in[5] & (1u << 2)) != 0;
    s.auto_mode = (in[5] & (1u << 3)) != 0;
    s.mode = static_cast<Mode>(in[6]);
    s.heading_ddeg = static_cast<int16_t>(get_u16(&in[8]));
    s.yaw_rate_ddeg_s = static_cast<int16_t>(get_u16(&in[10]));
    s.battery_v10 = in[12];
    s.cmd_executed = (in[13] & 0x01) != 0;
    s.echo_seq = in[14];
    *out = s;
    return true;
}

// ---------------------------------------------------------------------------
// FrameParser
// ---------------------------------------------------------------------------

void FrameParser::shift_one()
{
    if (len_ == 0) {
        return;
    }
    if (len_ > 1) {
        memmove(buf_, buf_ + 1, len_ - 1);
    }
    --len_;
}

bool FrameParser::feed(uint8_t byte, uint8_t out[kFrameSize])
{
    if (!out) {
        return false;
    }
    if (len_ >= kFrameSize) {
        // 正常情况下不会到这里；防御性丢 1 字节
        shift_one();
    }
    buf_[len_++] = byte;

    // 把头部挪到最近的 A5 5A
    for (;;) {
        if (len_ == 0) {
            return false;
        }
        if (buf_[0] != kSync0) {
            shift_one();
            continue;
        }
        if (len_ < 2) {
            break;
        }
        if (buf_[1] != kSync1) {
            shift_one();
            continue;
        }
        break;
    }

    if (len_ < kFrameSize) {
        return false;
    }

    const bool valid =
        buf_[2] == kVersion &&
        (buf_[3] == kTypeCommand || buf_[3] == kTypeState) &&
        crc8(buf_, 15) == buf_[15];
    if (valid) {
        memcpy(out, buf_, kFrameSize);
        len_ = 0;
        return true;
    }

    // CRC/版本/类型错：只丢首字节，再重新找同步字
    shift_one();
    return false;
}

// ---------------------------------------------------------------------------
// 状态心跳 / echo
// ---------------------------------------------------------------------------

void StateLink::reset()
{
    last_ = State{};
    have_ = false;
    last_ms_ = 0;
    frames_ = 0;
}

void StateLink::on_state(const State &st, uint32_t now_ms)
{
    last_ = st;
    last_ms_ = now_ms;
    have_ = true;
    ++frames_;
}

bool StateLink::lost(uint32_t now_ms) const
{
    if (!have_) {
        return true;
    }
    return static_cast<uint32_t>(now_ms - last_ms_) >= kStateTimeoutMs;
}

EchoStatus echo_status(uint8_t sent_seq, const State &st)
{
    EchoStatus e;
    e.diff = static_cast<uint8_t>(sent_seq - st.echo_seq);
    if (!st.cmd_executed) {
        e.invalid = true;  // echo_seq 无意义，忽略
        return e;
    }
    e.executed = (e.diff == 0);
    e.in_flight = (e.diff >= 1 && e.diff <= 127);
    e.invalid = (e.diff >= 128);
    return e;
}

void AckTracker::arm(uint8_t seq)
{
    armed_ = true;
    done_ = false;
    seq_ = seq;
    frames_ = 0;
    result_ = Result::kPending;
}

void AckTracker::clear()
{
    armed_ = false;
    done_ = false;
    frames_ = 0;
    result_ = Result::kIdle;
}

AckTracker::Result AckTracker::update(const State &st)
{
    if (!armed_ || done_) {
        return result_;
    }
    // 飞手在 MANUAL 时下位机本来就不执行视觉命令，不算“未接受”
    if (!st.auto_mode) {
        return result_;
    }

    if (st.cmd_executed) {
        if (st.echo_seq == seq_) {
            result_ = Result::kExecuted;
            done_ = true;
            return result_;
        }
        const uint8_t ahead = static_cast<uint8_t>(st.echo_seq - seq_);
        if (ahead >= 1 && ahead <= 127) {
            // 下位机已经执行了更后面的序号 → 这一条被跳过/未被接受
            result_ = Result::kSuperseded;
            done_ = true;
            return result_;
        }
    }

    if (++frames_ >= kNotAcceptedStateFrames) {
        result_ = Result::kTimeout;
        done_ = true;
    }
    return result_;
}

void EchoWatch::reset()
{
    have_echo_ = false;
    last_echo_ = 0;
    stall_frames_ = 0;
}

bool EchoWatch::on_state(const State &st)
{
    if (!st.auto_mode || st.fault || st.estop) {
        reset();
        return false;
    }

    if (!st.cmd_executed) {
        ++stall_frames_;
    } else if (!have_echo_) {
        have_echo_ = true;
        last_echo_ = st.echo_seq;
        stall_frames_ = 0;
    } else if (st.echo_seq != last_echo_) {
        last_echo_ = st.echo_seq;
        stall_frames_ = 0;
    } else {
        ++stall_frames_;
    }

    if (stall_frames_ >= kStallStateFrames) {
        // 重置计数，避免每帧都重复触发；控制任务接到 true 后会降级 HOLD
        stall_frames_ = 0;
        have_echo_ = false;
        return true;
    }
    return false;
}

}  // namespace v2
}  // namespace boat
