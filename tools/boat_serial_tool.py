#!/usr/bin/env python3
"""v2.9 串口联调工具（只用标准库，不依赖 pyserial）。

三种用法：

1) 模拟下位机（让 ESP32 在没有 STM32 时也能跑状态机）：
    python3 boat_serial_tool.py --sim-lower --port /dev/ttyUSB0

   把 USB-TTL 的 TX 接 ESP32 RX(IO21)、RX 接 ESP32 TX(IO14)、GND 共地。
   终端里按 u 解锁、a 切 AUTO，就能看到 ESP32 发的 HOLD/TRACK 命令。

2) 模拟上位机（用 PC 直接测 STM32 的 v2.9 实现）：
    python3 boat_serial_tool.py --sim-esp32 --port /dev/ttyUSB0 --mode hold
    python3 boat_serial_tool.py --sim-esp32 --port /dev/ttyUSB0 --mode track --angle 123 --speed 30

   把 USB-TTL 的 TX 接 STM32 PB11、RX 接 PB10、GND 共地。

3) 只监听：
    python3 boat_serial_tool.py --decode --port /dev/ttyUSB0

自检（不需要串口/硬件）：
    python3 boat_serial_tool.py --self-test
"""

from __future__ import annotations

import argparse
import os
import select
import sys
import termios
import time
import tty
from typing import Optional

from protocol_v29 import (
    COMMAND_TEST_VECTORS,
    MODE_HOLD,
    MODE_NAMES,
    MODE_STOP,
    MODE_TRACK,
    Command,
    State,
    crc8,
    decode_command,
    decode_state,
    encode_state,
    make_hold,
    make_stop,
    make_track,
    make_heading,
)


VECTOR_NAMES = {
    "stop": "STOP seq=0",
    "hold": "HOLD seq=1",
    "heading": "HEADING 180.0 seq=2",
    "track": "TRACK +12.3 seq=3",
    "track-hold": "TRACK hold_heading seq=4",
    "track-stop": "TRACK stop seq=5",
    "track-reverse": "TRACK reverse seq=6",
}


class RawSerial:
    """Linux 普通串口，115200 8N1，无流控，非阻塞读。"""

    def __init__(self, port: str, baud: int = 115200):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd)
        attrs = termios.tcgetattr(self.fd)
        speed = getattr(termios, f"B{baud}", None)
        if speed is None:
            os.close(self.fd)
            raise ValueError(f"不支持的波特率：{baud}")
        attrs[4] = speed
        attrs[5] = speed
        cflag = attrs[2]
        cflag &= ~(termios.PARENB | termios.CSTOPB | termios.CSIZE)
        cflag &= ~getattr(termios, "CRTSCTS", 0)
        cflag |= termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[2] = cflag
        iflag = attrs[0]
        iflag &= ~(termios.IXON | termios.IXOFF | termios.IXANY)
        attrs[0] = iflag
        lflag = attrs[3]
        lflag &= ~(termios.ECHO | termios.ICANON | termios.ISIG | termios.IEXTEN)
        attrs[3] = lflag
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)

    def read(self, n: int = 4096) -> bytes:
        try:
            return os.read(self.fd, n)
        except BlockingIOError:
            return b""

    def write(self, data: bytes) -> None:
        view = memoryview(data)
        while view:
            try:
                n = os.write(self.fd, view)
            except BlockingIOError:
                select.select([], [self.fd], [], 0.01)
                continue
            view = view[n:]

    def close(self) -> None:
        try:
            os.close(self.fd)
        except OSError:
            pass


class FrameReader:
    """16 字节 v2.9 帧的字节流解析，坏帧只丢 1 字节再找同步。"""

    def __init__(self) -> None:
        self.buf = bytearray()

    def feed(self, data: bytes) -> list[bytes]:
        self.buf.extend(data)
        frames: list[bytes] = []
        while len(self.buf) >= 16:
            if (self.buf[0] != 0xA5 or self.buf[1] != 0x5A or
                    self.buf[2] != 0x02 or self.buf[3] not in (0x01, 0x02)):
                del self.buf[0]
                continue
            if crc8(bytes(self.buf[:15])) != self.buf[15]:
                del self.buf[0]
                continue
            frames.append(bytes(self.buf[:16]))
            del self.buf[:16]
        if len(self.buf) > 4096:
            self.buf = self.buf[-16:]
        return frames


def state_line(st: State) -> str:
    return (f"seq={st.seq} armed={int(st.armed)} fault={int(st.fault)} "
            f"estop={int(st.estop)} auto={int(st.auto)} "
            f"mode={MODE_NAMES.get(st.mode, st.mode)} "
            f"psi={st.heading_ddeg / 10:.1f}° "
            f"yaw={st.yaw_rate_ddeg_s / 10:+.1f}°/s "
            f"batt={st.battery_v10 / 10:.1f}V "
            f"cmd_executed={int(st.cmd_executed)} echo={st.echo_seq}")


def cmd_line(cmd: Command) -> str:
    return (f"seq={cmd.seq} mode={MODE_NAMES.get(cmd.mode, cmd.mode)} "
            f"angle={cmd.angle_ddeg / 10:+.1f}° dist={cmd.distance_cm} "
            f"conf={cmd.confidence} speed={cmd.speed_pct:+d}% "
            f"flags=0x{(1 if cmd.angle_valid else 0) | (2 if cmd.hold_heading else 0):02X}")


class LowerSim:
    """假下位机：收命令、回状态帧、可选择 echo 延迟/航向积分。"""

    def __init__(self, auto: bool = False, armed: bool = False,
                 heading_ddeg: int = 0, turn_dps: float = 30.0,
                 echo_delay: int = 1):
        self.auto = auto
        self.armed = armed
        self.fault = False
        self.estop = False
        self.mode = MODE_STOP
        self.heading_ddeg = heading_ddeg % 3600
        self.yaw_rate_ddeg_s = 0
        self.battery_v10 = 121
        self.seq = 0
        self.cmd_executed = False
        self.echo_seq = 0
        self.last_cmd: Optional[Command] = None
        self.pending_echo: Optional[int] = None
        self.echo_delay = max(0, echo_delay)
        self.echo_countdown = 0
        self.last_cmd_speed = 0
        self.last_cmd_angle = 0
        self.turn_dps = turn_dps
        self.rx_count = 0
        self.last_state: Optional[State] = None

    def on_command(self, frame: bytes) -> Optional[Command]:
        cmd = decode_command(frame)
        self.rx_count += 1
        if not self.auto or self.fault or self.estop:
            return None

        self.last_cmd = cmd
        self.last_cmd_speed = cmd.speed_pct
        self.last_cmd_angle = cmd.angle_ddeg
        self.mode = cmd.mode
        self.pending_echo = cmd.seq
        self.echo_countdown = self.echo_delay

        if cmd.mode == MODE_STOP:
            self.auto = False
            self.armed = False
            self.mode = MODE_STOP
        return cmd

    def tick(self, dt_ms: int = 50) -> bytes:
        if self.pending_echo is not None:
            if self.echo_countdown > 0:
                self.echo_countdown -= 1
            if self.echo_countdown == 0:
                self.echo_seq = self.pending_echo
                self.cmd_executed = True
                self.pending_echo = None

        if self.auto and self.mode == MODE_TRACK and self.last_cmd_speed != 0:
            sign = -1 if self.last_cmd_angle < 0 else 1
            self.yaw_rate_ddeg_s = int(sign * self.turn_dps * 10)
            self.heading_ddeg = (
                self.heading_ddeg + int(self.yaw_rate_ddeg_s * dt_ms / 1000)) % 3600
        else:
            self.yaw_rate_ddeg_s = 0

        st = State(
            seq=self.seq,
            armed=self.armed,
            fault=self.fault,
            estop=self.estop,
            auto=self.auto,
            mode=self.mode if self.auto else MODE_STOP,
            heading_ddeg=self.heading_ddeg,
            yaw_rate_ddeg_s=self.yaw_rate_ddeg_s,
            battery_v10=self.battery_v10,
            cmd_executed=self.cmd_executed,
            echo_seq=self.echo_seq,
        )
        self.seq = (self.seq + 1) & 0xFF
        self.last_state = st
        return encode_state(st)


def _set_cbreak(fd: int):
    if not os.isatty(fd):
        return None
    old = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    return old


def _restore_term(fd: int, old) -> None:
    if old is not None:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def run_sim_lower(args) -> int:
    ser = RawSerial(args.port, args.baud)
    reader = FrameReader()
    sim = LowerSim(auto=args.auto, armed=args.armed,
                   heading_ddeg=args.heading_ddeg, turn_dps=args.turn_dps,
                   echo_delay=args.echo_delay)
    stdin_fd = sys.stdin.fileno()
    old_term = _set_cbreak(stdin_fd)

    print("模拟下位机：u 解锁/上锁，a 切 AUTO/MANUAL，f 故障，e 急停，h 归零航向，q 退出")
    print("把 USB-TTL 的 TX→ESP32 RX(IO21)，RX→ESP32 TX(IO14)，GND 共地。")
    print(f"串口：{args.port} @ {args.baud} 8N1")

    next_tx = time.monotonic()
    next_log = 0.0
    try:
        while True:
            now = time.monotonic()

            for frame in reader.feed(ser.read()):
                if frame[3] == 0x01:
                    cmd = sim.on_command(frame)
                    if cmd is None:
                        print(f"忽略命令（auto={int(sim.auto)} fault={int(sim.fault)} "
                              f"estop={int(sim.estop)}）")
                    else:
                        print(f"RX  {cmd_line(cmd)}")

            r, _, _ = select.select([stdin_fd], [], [], 0)
            if r:
                ch = sys.stdin.read(1)
                if ch in ("q", "Q", "\x1b"):
                    break
                if ch == "u":
                    sim.armed = not sim.armed
                    if not sim.armed:
                        sim.auto = False
                elif ch == "a":
                    if sim.fault or sim.estop:
                        print("故障/急停中，先按 f/e 清除")
                    else:
                        sim.auto = not sim.auto
                elif ch == "m":
                    sim.auto = False
                elif ch == "f":
                    sim.fault = not sim.fault
                    if sim.fault:
                        sim.auto = False
                        sim.armed = False
                elif ch == "e":
                    sim.estop = not sim.estop
                    if sim.estop:
                        sim.auto = False
                        sim.armed = False
                elif ch == "h":
                    sim.heading_ddeg = 0
                else:
                    continue
                print(f"SIM auto={int(sim.auto)} armed={int(sim.armed)} "
                      f"fault={int(sim.fault)} estop={int(sim.estop)} "
                      f"heading={sim.heading_ddeg / 10:.1f}°")

            if now >= next_tx:
                ser.write(sim.tick(50))
                next_tx += 0.05
                if next_tx < now - 0.1:
                    next_tx = now + 0.05
                if now >= next_log and sim.last_state is not None:
                    next_log = now + 1.0
                    print(f"TX  {state_line(sim.last_state)}")

            time.sleep(0.002)
    finally:
        _restore_term(stdin_fd, old_term)
        ser.close()
    return 0


def _make_command(args, seq: int, timestamp_ms: int) -> bytes:
    if args.mode == "stop":
        return make_stop(seq, timestamp_ms)
    if args.mode == "hold":
        return make_hold(seq, args.speed, timestamp_ms)
    if args.mode == "heading":
        return make_heading(seq, args.angle, timestamp_ms)
    return make_track(seq, args.angle, args.distance, args.confidence,
                      args.speed, args.hold_heading, timestamp_ms)


def run_sim_esp32(args) -> int:
    if args.vector:
        name = VECTOR_NAMES[args.vector]
        frame = bytes(int(x, 16) for x in COMMAND_TEST_VECTORS[name].split())
    else:
        frame = _make_command(args, args.seq_start, 0)

    ser = RawSerial(args.port, args.baud)
    reader = FrameReader()
    print(f"模拟上位机：发送 {'官方测试帧 ' + args.vector if args.vector else args.mode}，"
          f"{args.rate:g} Hz，持续 {args.duration:g} s")
    print("STOP 会锁存，测完要重新解锁/切模式；注意别让船真的跑起来。")
    print(f"串口：{args.port} @ {args.baud} 8N1")

    seq = args.seq_start
    next_tx = time.monotonic()
    end = next_tx + args.duration
    next_log = 0.0
    last_state: Optional[State] = None
    sent = 0
    vector_sent = False
    try:
        while time.monotonic() < end:
            now = time.monotonic()
            for f in reader.feed(ser.read()):
                if f[3] == 0x02:
                    try:
                        last_state = decode_state(f)
                        if now >= next_log:
                            next_log = now + 0.5
                            print(f"RX  {state_line(last_state)}")
                    except Exception as exc:  # 坏帧已被 CRC 挡住，这里仅防字段异常
                        print(f"状态帧解析失败：{exc}")

            if now >= next_tx:
                if args.vector:
                    if not vector_sent:
                        ser.write(frame)
                        vector_sent = True
                        sent += 1
                else:
                    ts = int(now * 1000) & 0xFFFF
                    ser.write(_make_command(args, seq, ts))
                    seq = (seq + 1) & 0xFF
                    sent += 1
                next_tx += 1.0 / args.rate
                if next_tx < now:
                    next_tx = now

            time.sleep(0.002)
    finally:
        ser.close()

    print(f"发送结束：共 {sent} 帧")
    if last_state is not None:
        print(f"最后状态：{state_line(last_state)}")
    return 0


def run_decode(args) -> int:
    ser = RawSerial(args.port, args.baud)
    reader = FrameReader()
    print(f"只监听 {args.port} @ {args.baud} 8N1，Ctrl-C 退出")
    try:
        while True:
            for f in reader.feed(ser.read()):
                try:
                    if f[3] == 0x02:
                        print("STATE", state_line(decode_state(f)))
                    elif f[3] == 0x01:
                        print("CMD  ", cmd_line(decode_command(f)))
                except Exception as exc:
                    print(f"解析失败：{exc}")
            time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
    return 0


def self_test() -> int:
    # 1) 10 条官方测试帧 CRC + 状态帧编码往返
    for name, hx in COMMAND_TEST_VECTORS.items():
        raw = bytes(int(x, 16) for x in hx.split())
        assert len(raw) == 16 and crc8(raw[:15]) == raw[15], name
        assert decode_command(raw) is not None
    for hx in (
        "A5 5A 02 02 00 00 00 00 00 00 00 00 78 00 00 6A",
        "A5 5A 02 02 01 09 03 00 69 03 15 00 79 01 03 DD",
        "A5 5A 02 02 02 02 00 00 B0 04 FD FF 6E 00 00 2B",
    ):
        raw = bytes(int(x, 16) for x in hx.split())
        assert encode_state(decode_state(raw)) == raw

    # 2) FrameReader：噪声 + 坏 CRC + 两帧连在一起
    hold = make_hold(7)
    state = encode_state(State(seq=9, armed=True, auto=True, heading_ddeg=1234,
                               cmd_executed=True, echo_seq=7))
    bad = bytearray(hold)
    bad[15] ^= 1
    data = b"\x00\xff\xa5\x11" + hold + bytes(bad) + state
    reader = FrameReader()
    frames = []
    for b in data:
        frames += reader.feed(bytes([b]))
    assert frames == [hold, state], frames

    # 3) 假下位机：echo / 忽略 / TRACK 航向积分
    sim = LowerSim(auto=True, armed=True, turn_dps=30.0, echo_delay=1)
    cmd = sim.on_command(make_track(5, -900, 850, 80, 30, False, 1234))
    assert cmd is not None and cmd.seq == 5
    st = decode_state(sim.tick(50))
    assert st.cmd_executed and st.echo_seq == 5
    h0 = st.heading_ddeg
    st = decode_state(sim.tick(50))
    assert st.heading_ddeg != h0  # TRACK 下航向在变

    sim.auto = False
    before = sim.echo_seq
    assert sim.on_command(make_hold(9)) is None
    sim.tick(50)
    assert sim.echo_seq == before

    # 4) command 构造的字段
    f = make_track(3, 123, 850, 80, 30, False, 1234)
    assert f == bytes(int(x, 16) for x in
                      COMMAND_TEST_VECTORS["TRACK +12.3 seq=3"].split())

    # 5) 盲转 TRACK：bit2 open_loop=1，angle 有效，distance/confidence 可无效
    b = make_track(7, -900, 0xFFFF, 0, 30, False, 1234, True)
    assert b == bytes(int(x, 16) for x in
                      COMMAND_TEST_VECTORS["TRACK blind seq=7"].split())
    bc = decode_command(b)
    assert bc.open_loop and bc.angle_valid and not bc.hold_heading
    assert not decode_command(f).open_loop

    print("self-test OK：10 条官方 + 盲转帧 / 状态帧往返 / 字节流解析 / 假下位机 / 命令构造")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="v2.9 串口联调工具")
    ap.add_argument("--port", help="串口设备，例如 /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--sim-lower", action="store_true", help="模拟 STM32 下位机")
    ap.add_argument("--sim-esp32", action="store_true", help="模拟 ESP32 上位机")
    ap.add_argument("--decode", action="store_true", help="只监听并解码")
    ap.add_argument("--auto", action="store_true")
    ap.add_argument("--armed", action="store_true")
    ap.add_argument("--heading-ddeg", type=int, default=0)
    ap.add_argument("--turn-dps", type=float, default=30.0)
    ap.add_argument("--echo-delay", type=int, default=1)
    ap.add_argument("--mode", choices=["hold", "track", "stop", "heading"], default="hold")
    ap.add_argument("--angle", type=int, default=0, help="0.1° 单位")
    ap.add_argument("--speed", type=int, default=0)
    ap.add_argument("--distance", type=int, default=0xFFFF)
    ap.add_argument("--confidence", type=int, default=0)
    ap.add_argument("--hold-heading", action="store_true")
    ap.add_argument("--rate", type=float, default=20.0, help="发送频率 Hz")
    ap.add_argument("--duration", type=float, default=10.0, help="持续秒数")
    ap.add_argument("--seq-start", type=int, default=0)
    ap.add_argument("--vector", choices=list(VECTOR_NAMES), help="发送某条官方测试帧")
    ap.add_argument("--self-test", action="store_true")
    args = ap.parse_args()

    if args.self_test:
        return self_test()

    if not args.port:
        ap.error("需要 --port，或者用 --self-test")
    if sum([args.sim_lower, args.sim_esp32, args.decode]) != 1:
        ap.error("--sim-lower / --sim-esp32 / --decode 三选一")

    if args.sim_lower:
        return run_sim_lower(args)
    if args.sim_esp32:
        return run_sim_esp32(args)
    return run_decode(args)


if __name__ == "__main__":
    sys.exit(main())
