"""串口协议 v2.9（视觉 → 下位机）参考编解码器 / 测试向量。

这个文件是“标准答案”，用来在 PC 上核对 ESP32 固件发出的字节。
它已经替换了 protocol/protocol_v2.py 里 v2.0/v2.4 的旧字段：
  - 命令帧 flags 增加 hold_heading（bit1），并按模式生成
  - 状态帧字节 13 是 flags(cmd_executed)、字节 14 是 echo_seq
  - 状态测试向量更新为 v2.9 的 3 条
旧字段（字节 13 当速度、字节 14 当 echo）虽然 CRC 也能通过，
但字段语义已过期，不能用来验 v2.9。

用法：
    python3 protocol_v29.py            # 自检（10 条官方 + 1 条盲转帧全部复算 CRC）
    from protocol_v29 import *         # 在别的脚本里组帧 / 解帧
"""

from __future__ import annotations

from dataclasses import dataclass

SYNC = bytes([0xA5, 0x5A])
VERSION = 0x02
TYPE_COMMAND = 0x01
TYPE_STATE = 0x02
FRAME_LEN = 16

MODE_STOP, MODE_HOLD, MODE_HEADING, MODE_TRACK, MODE_RETURN = range(5)
MODE_NAMES = {
    MODE_STOP: "STOP",
    MODE_HOLD: "HOLD",
    MODE_HEADING: "HEADING",
    MODE_TRACK: "TRACK",
    MODE_RETURN: "RETURN",
}

FLAG_ANGLE_VALID = 1 << 0
FLAG_HOLD_HEADING = 1 << 1
FLAG_OPEN_LOOP = 1 << 2


def crc8(data: bytes) -> int:
    """CRC-8/SMBUS：多项式 0x07，初值 0，MSB first，无反射、无终值异或。"""
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


@dataclass
class Command:
    seq: int = 0
    mode: int = MODE_HOLD
    angle_ddeg: int = 0          # 0.1°；TRACK 相对方位角，右正左负
    distance_cm: int = 0xFFFF    # 厘米；0xFFFF = 无效
    confidence: int = 0          # 0..100
    speed_pct: int = 0           # -100..+100
    angle_valid: bool = False
    hold_heading: bool = False   # 仅 TRACK 的 speed=0 有意义
    open_loop: bool = False      # 仅 TRACK：盲转/开环，angle 有效，距离/置信度可无效
    timestamp_ms: int = 0        # 16 位回绕


@dataclass
class State:
    seq: int = 0
    armed: bool = False
    fault: bool = False
    estop: bool = False
    auto: bool = False           # bit3：1 = 控制权在视觉
    mode: int = MODE_STOP
    heading_ddeg: int = 0        # 相对航向，0.1°，0..3600
    yaw_rate_ddeg_s: int = 0     # 0.1°/s，有符号
    battery_v10: int = 0         # 0.1 V；0 = 未就绪
    cmd_executed: bool = False   # flags bit0
    echo_seq: int = 0            # cmd_executed=0 时无意义

    @property
    def battery_v(self) -> float:
        return self.battery_v10 / 10.0

    @property
    def heading_deg(self) -> float:
        return self.heading_ddeg / 10.0

    @property
    def yaw_rate_dps(self) -> float:
        return self.yaw_rate_ddeg_s / 10.0


# ---------------------------------------------------------------------------
# 组帧
# ---------------------------------------------------------------------------

def _check(cond: bool, msg: str) -> None:
    if not cond:
        raise ValueError(msg)


def encode_command(cmd: Command) -> bytes:
    """按 v2.9 组一帧命令。参数非法直接抛 ValueError，不生成坏帧。"""
    _check(0 <= cmd.seq <= 255, "seq 必须 0..255")
    _check(cmd.mode in MODE_NAMES, "mode 必须 0..4")
    _check(0 <= cmd.confidence <= 100, "confidence 必须 0..100")
    _check(-100 <= cmd.speed_pct <= 100, "speed 必须 -100..100")

    angle = cmd.angle_ddeg
    flags = 0
    if cmd.mode == MODE_TRACK:
        _check(-1800 <= angle <= 1800, "TRACK 角度必须 -1800..1800")
        flags |= FLAG_ANGLE_VALID if cmd.angle_valid else 0
        flags |= FLAG_HOLD_HEADING if cmd.hold_heading else 0
        flags |= FLAG_OPEN_LOOP if cmd.open_loop else 0
    elif cmd.mode == MODE_HEADING:
        _check(0 <= angle <= 3600, "HEADING 角度必须 0..3600")
        flags |= FLAG_ANGLE_VALID  # 协议：HEADING 使用时 bit0 恒置 1
    else:
        angle = 0  # STOP/HOLD/RETURN 不使用角度字段

    b = bytearray([
        SYNC[0], SYNC[1], VERSION, TYPE_COMMAND,
        cmd.seq & 0xFF, cmd.mode,
    ])
    b += (angle & 0xFFFF).to_bytes(2, "little")
    b += (cmd.distance_cm & 0xFFFF).to_bytes(2, "little")
    b += bytes([cmd.confidence, cmd.speed_pct & 0xFF, flags])
    b += (cmd.timestamp_ms & 0xFFFF).to_bytes(2, "little")
    b.append(crc8(b))
    return bytes(b)


def make_stop(seq: int, timestamp_ms: int = 0) -> bytes:
    return encode_command(Command(seq=seq, mode=MODE_STOP,
                                  timestamp_ms=timestamp_ms))


def make_hold(seq: int, speed_pct: int = 0, timestamp_ms: int = 0) -> bytes:
    return encode_command(Command(seq=seq, mode=MODE_HOLD, speed_pct=speed_pct,
                                  timestamp_ms=timestamp_ms))


def make_heading(seq: int, angle_ddeg: int, timestamp_ms: int = 0) -> bytes:
    return encode_command(Command(seq=seq, mode=MODE_HEADING,
                                  angle_ddeg=angle_ddeg, angle_valid=True,
                                  timestamp_ms=timestamp_ms))


def make_track(seq: int, angle_ddeg: int, distance_cm: int = 0xFFFF,
               confidence: int = 0, speed_pct: int = 0,
               hold_heading: bool = False, timestamp_ms: int = 0,
               open_loop: bool = False) -> bytes:
    return encode_command(Command(seq=seq, mode=MODE_TRACK,
                                  angle_ddeg=angle_ddeg,
                                  distance_cm=distance_cm,
                                  confidence=confidence, speed_pct=speed_pct,
                                  angle_valid=True, hold_heading=hold_heading,
                                  open_loop=open_loop,
                                  timestamp_ms=timestamp_ms))


# ---------------------------------------------------------------------------
# 解帧
# ---------------------------------------------------------------------------

def _check_common(frame: bytes, want_type: int) -> None:
    _check(len(frame) == FRAME_LEN, f"长度必须 16，实际 {len(frame)}")
    _check(frame[0:2] == SYNC, "同步字不是 A5 5A")
    _check(frame[2] == VERSION, f"版本不是 0x02，实际 0x{frame[2]:02X}")
    _check(frame[3] == want_type, f"类型不是 0x{want_type:02X}，实际 0x{frame[3]:02X}")
    _check(crc8(frame[:15]) == frame[15],
           f"CRC 错：算出来 0x{crc8(frame[:15]):02X}，帧里 0x{frame[15]:02X}")


def decode_command(frame: bytes) -> Command:
    _check_common(frame, TYPE_COMMAND)
    return Command(
        seq=frame[4],
        mode=frame[5],
        angle_ddeg=int.from_bytes(frame[6:8], "little", signed=True),
        distance_cm=int.from_bytes(frame[8:10], "little"),
        confidence=frame[10],
        speed_pct=int.from_bytes(frame[11:12], "little", signed=True),
        angle_valid=bool(frame[12] & FLAG_ANGLE_VALID),
        hold_heading=bool(frame[12] & FLAG_HOLD_HEADING),
        open_loop=(frame[5] == MODE_TRACK) and bool(frame[12] & FLAG_OPEN_LOOP),
        timestamp_ms=int.from_bytes(frame[13:15], "little"),
    )


def decode_state(frame: bytes) -> State:
    _check_common(frame, TYPE_STATE)
    st = frame[5]
    return State(
        seq=frame[4],
        armed=bool(st & 0x01),
        fault=bool(st & 0x02),
        estop=bool(st & 0x04),
        auto=bool(st & 0x08),
        mode=frame[6],
        heading_ddeg=int.from_bytes(frame[8:10], "little", signed=True),
        yaw_rate_ddeg_s=int.from_bytes(frame[10:12], "little", signed=True),
        battery_v10=frame[12],
        cmd_executed=bool(frame[13] & 0x01),
        echo_seq=frame[14],
    )


def encode_state(state: State) -> bytes:
    """组一帧状态帧（PC 端模拟下位机、联调工具用）。"""
    _check(0 <= state.seq <= 255, "seq 必须 0..255")
    _check(0 <= state.mode <= 4, "mode 必须 0..4")
    _check(0 <= state.battery_v10 <= 255, "battery 必须 0..255")
    status = ((1 if state.armed else 0) |
              (2 if state.fault else 0) |
              (4 if state.estop else 0) |
              (8 if state.auto else 0))
    flags = 1 if state.cmd_executed else 0
    b = bytearray([
        SYNC[0], SYNC[1], VERSION, TYPE_STATE,
        state.seq & 0xFF, status, state.mode & 0xFF, 0,
    ])
    b += (state.heading_ddeg & 0xFFFF).to_bytes(2, "little")
    b += (state.yaw_rate_ddeg_s & 0xFFFF).to_bytes(2, "little")
    b += bytes([state.battery_v10 & 0xFF, flags, state.echo_seq & 0xFF])
    b.append(crc8(b))
    return bytes(b)


def echo_status(sent_seq: int, state: State) -> dict:
    """看自己发出的第 sent_seq 条命令走到哪了。

    Returns dict(diff, executed, in_flight, invalid)
      diff = (sent_seq - echo_seq) & 0xFF
      cmd_executed=0 时 echo_seq 无意义 → invalid
      0 = 已执行；1..127 = 在途；>=128 = 无效（echo 已经跑过这条）
    """
    diff = (sent_seq - state.echo_seq) & 0xFF
    if not state.cmd_executed:
        return dict(diff=diff, executed=False, in_flight=False, invalid=True)
    return dict(diff=diff, executed=diff == 0,
                in_flight=1 <= diff <= 127, invalid=diff >= 128)


# ---------------------------------------------------------------------------
# 10 条官方测试帧（协议 v2.9 第 6 节）+ 1 条盲转 TRACK 扩展帧
# ---------------------------------------------------------------------------

COMMAND_TEST_VECTORS = {
    "STOP seq=0": "A5 5A 02 01 00 00 00 00 FF FF 00 00 00 00 00 50",
    "HOLD seq=1": "A5 5A 02 01 01 01 00 00 FF FF 00 00 00 00 00 27",
    "HEADING 180.0 seq=2": "A5 5A 02 01 02 02 08 07 FF FF 00 00 01 00 00 6D",
    "TRACK +12.3 seq=3": "A5 5A 02 01 03 03 7B 00 52 03 50 1E 01 D2 04 10",
    "TRACK hold_heading seq=4": "A5 5A 02 01 04 03 7B 00 52 03 50 00 03 D2 04 38",
    "TRACK stop seq=5": "A5 5A 02 01 05 03 7B 00 52 03 50 00 01 D2 04 F1",
    "TRACK reverse seq=6": "A5 5A 02 01 06 03 7B 00 52 03 50 E2 01 D2 04 98",
    "TRACK blind seq=7": "A5 5A 02 01 07 03 7C FC FF FF 00 1E 05 D2 04 04",
}

STATE_TEST_VECTORS = {
    "未解锁 cmd_executed=0": "A5 5A 02 02 00 00 00 00 00 00 00 00 78 00 00 6A",
    "已解锁+AUTO cmd_executed=1 echo=3": "A5 5A 02 02 01 09 03 00 69 03 15 00 79 01 03 DD",
    "故障 cmd_executed=0": "A5 5A 02 02 02 02 00 00 B0 04 FD FF 6E 00 00 2B",
}


def _hex(s: str) -> bytes:
    return bytes(int(x, 16) for x in s.split())


def self_test() -> None:
    """复算 10 条官方测试帧 + 1 条盲转帧的 CRC；命令帧逐字段重编码比对。"""
    ok = 0
    for name, hx in COMMAND_TEST_VECTORS.items():
        raw = _hex(hx)
        calc = crc8(raw[:15])
        assert calc == raw[15], f"{name}: CRC 算 {calc:02X}，帧里 {raw[15]:02X}"
        cmd = decode_command(raw)
        again = encode_command(cmd)
        assert again == raw, f"{name}: 重编码不一致\n  want {hx}\n  got  {again.hex(' ').upper()}"
        ok += 1
        print(f"  [{ok:2d}] 命令 {name:28s} CRC={calc:02X} OK  "
              f"mode={MODE_NAMES.get(cmd.mode, cmd.mode)} angle={cmd.angle_ddeg/10:.1f}° "
              f"dist={cmd.distance_cm} conf={cmd.confidence} speed={cmd.speed_pct}% "
              f"flags=0x{(1 if cmd.angle_valid else 0) | (2 if cmd.hold_heading else 0) | (4 if cmd.open_loop else 0):02X}")

    for name, hx in STATE_TEST_VECTORS.items():
        raw = _hex(hx)
        calc = crc8(raw[:15])
        assert calc == raw[15], f"{name}: CRC 算 {calc:02X}，帧里 {raw[15]:02X}"
        st = decode_state(raw)
        assert encode_state(st) == raw, f"{name}: 状态帧重编码不一致"
        ok += 1
        print(f"  [{ok:2d}] 状态 {name:36s} CRC={calc:02X} OK  "
              f"armed={int(st.armed)} fault={int(st.fault)} auto={int(st.auto)} "
              f"mode={MODE_NAMES.get(st.mode, st.mode)} psi={st.heading_ddeg/10:.1f}° "
              f"yaw={st.yaw_rate_ddeg_s/10:+.1f}°/s batt={st.battery_v:.1f}V "
              f"cmd_executed={int(st.cmd_executed)} echo={st.echo_seq}")

    # 方向 / 符号自检
    raw = _hex(COMMAND_TEST_VECTORS["TRACK reverse seq=6"])
    assert decode_command(raw).speed_pct == -30
    raw = _hex(STATE_TEST_VECTORS["已解锁+AUTO cmd_executed=1 echo=3"])
    st = decode_state(raw)
    assert (st.armed, st.fault, st.estop, st.auto) == (True, False, False, True)
    assert st.heading_ddeg == 873 and st.yaw_rate_ddeg_s == 21
    assert st.battery_v10 == 121 and st.cmd_executed and st.echo_seq == 3
    e = echo_status(4, st)
    assert e == dict(diff=1, executed=False, in_flight=True, invalid=False)
    e = echo_status(3, st)
    assert e["executed"] and not e["invalid"]

    print(f"\n{ok}/11 条测试帧（10 条官方 + 1 条盲转）CRC 全部通过，命令帧重编码逐字节一致。")


if __name__ == "__main__":
    self_test()
