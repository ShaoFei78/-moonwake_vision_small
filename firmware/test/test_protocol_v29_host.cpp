// PC 端单元测试：g++ -std=c++17 -Wall -Wextra -I../main test_protocol_v29_host.cpp ../main/boat_proto_v29.cpp -o test_protocol_v29
#include "boat_proto_v29.hpp"

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using boat::v2::Command;
using boat::v2::Mode;
using boat::v2::State;

static int g_fail = 0;
static int g_pass = 0;

#define CHECK(cond)                                                        \
    do {                                                                   \
        if (cond) {                                                        \
            ++g_pass;                                                      \
        } else {                                                           \
            ++g_fail;                                                      \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);    \
        }                                                                  \
    } while (0)

static std::vector<uint8_t> from_hex(const char *hex)
{
    std::vector<uint8_t> out;
    unsigned v = 0;
    int n = 0;
    for (const char *p = hex; *p; ++p) {
        const char c = *p;
        if (c == ' ' || c == '\n' || c == '\t') {
            continue;
        }
        v <<= 4;
        if (c >= '0' && c <= '9') {
            v |= static_cast<unsigned>(c - '0');
        } else if (c >= 'a' && c <= 'f') {
            v |= static_cast<unsigned>(c - 'a' + 10);
        } else if (c >= 'A' && c <= 'F') {
            v |= static_cast<unsigned>(c - 'A' + 10);
        }
        if (++n == 2) {
            out.push_back(static_cast<uint8_t>(v));
            v = 0;
            n = 0;
        }
    }
    return out;
}

static std::string to_hex(const uint8_t *p, size_t n)
{
    static const char *digits = "0123456789ABCDEF";
    std::string s;
    for (size_t i = 0; i < n; ++i) {
        if (i) {
            s.push_back(' ');
        }
        s.push_back(digits[p[i] >> 4]);
        s.push_back(digits[p[i] & 0x0F]);
    }
    return s;
}

struct CmdVector {
    const char *name;
    const char *hex;
    uint8_t seq;
    Mode mode;
    int16_t angle;
    uint16_t dist;
    uint8_t conf;
    int8_t speed;
    bool angle_valid;
    bool hold_heading;
    bool open_loop;
    uint16_t timestamp;
};

static const CmdVector kCmdVectors[] = {
    {"STOP", "A5 5A 02 01 00 00 00 00 FF FF 00 00 00 00 00 50",
     0, Mode::kStop, 0, 0xFFFF, 0, 0, false, false, false, 0},
    {"HOLD", "A5 5A 02 01 01 01 00 00 FF FF 00 00 00 00 00 27",
     1, Mode::kHold, 0, 0xFFFF, 0, 0, false, false, false, 0},
    {"HEADING 180.0", "A5 5A 02 01 02 02 08 07 FF FF 00 00 01 00 00 6D",
     2, Mode::kHeading, 1800, 0xFFFF, 0, 0, true, false, false, 0},
    {"TRACK +12.3", "A5 5A 02 01 03 03 7B 00 52 03 50 1E 01 D2 04 10",
     3, Mode::kTrack, 123, 850, 80, 30, true, false, false, 1234},
    {"TRACK hold_heading", "A5 5A 02 01 04 03 7B 00 52 03 50 00 03 D2 04 38",
     4, Mode::kTrack, 123, 850, 80, 0, true, true, false, 1234},
    {"TRACK stop", "A5 5A 02 01 05 03 7B 00 52 03 50 00 01 D2 04 F1",
     5, Mode::kTrack, 123, 850, 80, 0, true, false, false, 1234},
    {"TRACK reverse", "A5 5A 02 01 06 03 7B 00 52 03 50 E2 01 D2 04 98",
     6, Mode::kTrack, 123, 850, 80, -30, true, false, false, 1234},
    {"TRACK blind -90.0", "A5 5A 02 01 07 03 7C FC FF FF 00 1E 05 D2 04 04",
     7, Mode::kTrack, -900, 0xFFFF, 0, 30, true, false, true, 1234},
};

static const char *kStateVectors[] = {
    "A5 5A 02 02 00 00 00 00 00 00 00 00 78 00 00 6A",
    "A5 5A 02 02 01 09 03 00 69 03 15 00 79 01 03 DD",
    "A5 5A 02 02 02 02 00 00 B0 04 FD FF 6E 00 00 2B",
};

static void test_vectors()
{
    // 1) 10 条官方测试帧 + 1 条盲转 TRACK 帧 CRC 全部通过；8 条命令帧逐字段解析并重新编码后字节完全一致
    for (const CmdVector &v : kCmdVectors) {
        const std::vector<uint8_t> raw = from_hex(v.hex);
        CHECK(raw.size() == 16);
        CHECK(boat::v2::crc8(raw.data(), 15) == raw[15]);

        Command c;
        CHECK(boat::v2::decode_command(raw.data(), &c));
        CHECK(c.seq == v.seq);
        CHECK(c.mode == v.mode);
        CHECK(c.angle_ddeg == v.angle);
        CHECK(c.distance_cm == v.dist);
        CHECK(c.confidence == v.conf);
        CHECK(c.speed_pct == v.speed);
        CHECK(c.angle_valid == v.angle_valid);
        CHECK(c.hold_heading == v.hold_heading);
        CHECK(c.open_loop == v.open_loop);
        CHECK(c.timestamp_ms == v.timestamp);

        uint8_t out[16];
        CHECK(boat::v2::encode_command(c, out));
        CHECK(memcmp(out, raw.data(), 16) == 0);
        if (memcmp(out, raw.data(), 16) != 0) {
            std::printf("  vector %s\n    want %s\n    got  %s\n", v.name,
                        v.hex, to_hex(out, 16).c_str());
        }
    }

    // 2) 3 条状态帧逐字段解析
    {
        State s;
        const std::vector<uint8_t> a = from_hex(kStateVectors[0]);
        CHECK(boat::v2::decode_state(a.data(), &s));
        CHECK(s.seq == 0);
        CHECK(!s.armed && !s.fault && !s.estop && !s.auto_mode);
        CHECK(s.mode == Mode::kStop);
        CHECK(s.heading_ddeg == 0 && s.yaw_rate_ddeg_s == 0);
        CHECK(s.battery_v10 == 0x78);  // 12.0 V
        CHECK(!s.cmd_executed && s.echo_seq == 0);

        const std::vector<uint8_t> b = from_hex(kStateVectors[1]);
        CHECK(boat::v2::decode_state(b.data(), &s));
        CHECK(s.seq == 1);
        CHECK(s.armed && !s.fault && !s.estop && s.auto_mode);
        CHECK(s.mode == Mode::kTrack);
        CHECK(s.heading_ddeg == 873);       // 87.3°
        CHECK(s.yaw_rate_ddeg_s == 21);     // 2.1°/s
        CHECK(s.battery_v10 == 121);        // 12.1 V
        CHECK(s.cmd_executed && s.echo_seq == 3);

        const std::vector<uint8_t> c = from_hex(kStateVectors[2]);
        CHECK(boat::v2::decode_state(c.data(), &s));
        CHECK(s.seq == 2);
        CHECK(!s.armed && s.fault && !s.estop && !s.auto_mode);
        CHECK(s.mode == Mode::kStop);
        CHECK(s.heading_ddeg == 1200);
        CHECK(s.yaw_rate_ddeg_s == -3);
        CHECK(s.battery_v10 == 110);
        CHECK(!s.cmd_executed && s.echo_seq == 0);
    }
}

static void test_builders()
{
    uint8_t out[16];

    // 上电默认发 HOLD（不是 STOP）
    Command h = boat::v2::make_hold(1);
    CHECK(boat::v2::encode_command(h, out));
    CHECK(memcmp(out, from_hex(kCmdVectors[1].hex).data(), 16) == 0);

    // TRACK +12.3° / 850 cm / 80 / +30 % / 带角度
    Command t = boat::v2::make_track(3, 123, 850, 80, 30, false, 1234);
    CHECK(boat::v2::encode_command(t, out));
    CHECK(memcmp(out, from_hex(kCmdVectors[3].hex).data(), 16) == 0);

    // hold_heading 只在 TRACK 生效：HOLD 即使置 true 也要清 0
    Command bad = boat::v2::make_hold(9);
    bad.hold_heading = true;
    bad.angle_valid = true;
    CHECK(boat::v2::encode_command(bad, out));
    CHECK(out[12] == 0);

    // 盲转 TRACK：flags bit2=1，distance/confidence 可以无效
    Command b = boat::v2::make_track(7, -900, 0xFFFF, 0, 30, false, 1234, true);
    CHECK(boat::v2::encode_command(b, out));
    CHECK(out[12] == 0x05);  // bit0 angle_valid + bit2 open_loop
    CHECK(memcmp(out, from_hex(kCmdVectors[7].hex).data(), 16) == 0);

    // 越界参数不生成非法帧
    Command o = boat::v2::make_track(0, 1801, 100, 80, 30, false, 0);
    CHECK(!boat::v2::encode_command(o, out));
    o = boat::v2::make_track(0, 123, 100, 101, 30, false, 0);
    CHECK(!boat::v2::encode_command(o, out));
    o = boat::v2::make_track(0, 123, 100, 80, 101, false, 0);
    CHECK(!boat::v2::encode_command(o, out));

    // 序号回绕
    boat::v2::SeqCounter seq(254);
    CHECK(seq.next() == 254 && seq.next() == 255 &&
          seq.next() == 0 && seq.next() == 1);
}

static void test_parser()
{
    uint8_t frame1[16], frame2[16], state_frame[16];
    // 构造一个 payload 里恰好含 A5 5A 的帧：dist = 0x5AA5 → 字节 8,9 = A5 5A
    Command c1 = boat::v2::make_track(7, 100, 0x5AA5, 80, 30, false, 1234);
    CHECK(boat::v2::encode_command(c1, frame1));
    CHECK(frame1[8] == 0xA5 && frame1[9] == 0x5A);
    Command c2 = boat::v2::make_hold(8, 20, 4321);
    CHECK(boat::v2::encode_command(c2, frame2));
    CHECK(from_hex(kStateVectors[1]).size() == 16);
    memcpy(state_frame, from_hex(kStateVectors[1]).data(), 16);

    std::vector<uint8_t> stream;
    const uint8_t noise[] = {0x00, 0xFF, 0xA5, 0x11, 0xA5, 0xA5, 0x5A, 0xA5};
    stream.insert(stream.end(), noise, noise + sizeof(noise));
    stream.insert(stream.end(), frame1, frame1 + 16);
    // 坏 CRC 帧（改最后一个字节）
    uint8_t bad[16];
    memcpy(bad, frame2, 16);
    bad[15] ^= 0x01;
    stream.insert(stream.end(), bad, bad + 16);
    stream.insert(stream.end(), frame2, frame2 + 16);
    stream.insert(stream.end(), state_frame, state_frame + 16);
    // 尾部半包
    stream.push_back(0xA5);
    stream.push_back(0x5A);

    boat::v2::FrameParser parser;
    std::vector<std::vector<uint8_t>> got;
    for (uint8_t b : stream) {
        uint8_t out[16];
        if (parser.feed(b, out)) {
            got.push_back(std::vector<uint8_t>(out, out + 16));
        }
    }
    CHECK(got.size() == 3);
    if (got.size() == 3) {
        CHECK(memcmp(got[0].data(), frame1, 16) == 0);
        CHECK(memcmp(got[1].data(), frame2, 16) == 0);
        CHECK(memcmp(got[2].data(), state_frame, 16) == 0);
    }

    // 连续两帧无噪声（一字节都不丢）
    parser.reset();
    int n = 0;
    for (size_t i = 0; i < 32; ++i) {
        const uint8_t b = (i < 16) ? frame1[i] : frame2[i - 16];
        uint8_t out[16];
        if (parser.feed(b, out)) {
            ++n;
        }
    }
    CHECK(n == 2);
}

static void test_state_and_ack()
{
    State st;
    st.cmd_executed = true;
    st.echo_seq = 3;
    auto e = boat::v2::echo_status(3, st);
    CHECK(e.executed && !e.in_flight && !e.invalid && e.diff == 0);
    e = boat::v2::echo_status(4, st);
    CHECK(!e.executed && e.in_flight && !e.invalid && e.diff == 1);
    e = boat::v2::echo_status(2, st);
    CHECK(e.invalid && e.diff == 255);
    st.cmd_executed = false;
    e = boat::v2::echo_status(3, st);
    CHECK(e.invalid && !e.executed && !e.in_flight);

    // 状态帧心跳：500 ms
    boat::v2::StateLink link;
    CHECK(link.lost(1000));
    link.on_state(st, 1000);
    CHECK(!link.lost(1499));
    CHECK(link.lost(1500));
    CHECK(link.frames() == 1);
    // uint32 回绕
    link.on_state(st, 0xFFFFFFF0u);
    CHECK(!link.lost(0x00000010u));   // 差值 32 ms
    CHECK(!link.lost(0x000001E0u));   // 差值 496 ms，未超时
    CHECK(link.lost(0x000001E5u));    // 差值 501 ms，超时

    // AckTracker
    boat::v2::AckTracker ack;
    State auto_state;
    auto_state.auto_mode = true;
    auto_state.cmd_executed = true;
    auto_state.echo_seq = 5;
    ack.arm(5);
    CHECK(ack.update(auto_state) == boat::v2::AckTracker::Result::kExecuted);

    auto_state.echo_seq = 6;
    ack.arm(5);
    CHECK(ack.update(auto_state) == boat::v2::AckTracker::Result::kSuperseded);

    auto_state.echo_seq = 4;
    ack.arm(5);
    for (int i = 0; i < 5; ++i) {
        CHECK(ack.update(auto_state) == boat::v2::AckTracker::Result::kPending);
    }
    CHECK(ack.update(auto_state) == boat::v2::AckTracker::Result::kTimeout);

    // MANUAL 下不计数
    State manual_state;
    manual_state.auto_mode = false;
    manual_state.cmd_executed = false;
    ack.arm(5);
    for (int i = 0; i < 10; ++i) {
        CHECK(ack.update(manual_state) == boat::v2::AckTracker::Result::kPending);
    }
    CHECK(ack.state_frames() == 0);
}

static void test_echo_watch()
{
    boat::v2::EchoWatch watch;

    State st;
    st.auto_mode = true;
    st.cmd_executed = true;
    st.echo_seq = 5;

    // 第一次见到 echo_seq 只是建立基准，不算停滞
    CHECK(!watch.on_state(st));
    // 连续 5 帧不动还不触发，第 6 帧触发
    for (int i = 0; i < 5; ++i) {
        CHECK(!watch.on_state(st));
    }
    CHECK(watch.on_state(st));

    // echo 前进就清零
    watch.reset();
    st.echo_seq = 10;
    CHECK(!watch.on_state(st));  // 基准
    st.echo_seq = 11;
    CHECK(!watch.on_state(st));  // 变化，清零
    for (int i = 0; i < 5; ++i) {
        CHECK(!watch.on_state(st));
    }
    CHECK(watch.on_state(st));   // 第 6 帧触发

    // auto=0（MANUAL）下不计数
    watch.reset();
    State manual;
    manual.auto_mode = false;
    for (int i = 0; i < 10; ++i) {
        CHECK(!watch.on_state(manual));
    }
    CHECK(watch.stall_frames() == 0);

    // 下位机故障/急停时也不计数
    watch.reset();
    State fault;
    fault.auto_mode = true;
    fault.cmd_executed = true;
    fault.echo_seq = 5;
    fault.fault = true;
    for (int i = 0; i < 10; ++i) {
        CHECK(!watch.on_state(fault));
    }
    CHECK(watch.stall_frames() == 0);

    // AUTO 但 cmd_executed 一直为 0
    watch.reset();
    State never;
    never.auto_mode = true;
    never.cmd_executed = false;
    for (int i = 0; i < 5; ++i) {
        CHECK(!watch.on_state(never));
    }
    CHECK(watch.on_state(never));
}

int main()
{
    test_vectors();
    test_builders();
    test_parser();
    test_state_and_ack();
    test_echo_watch();
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
