# ESP32 ↔ STM32 视觉串口链路（v2.9）与联调

> 2026-12-16 · 固件：`firmware/buoy_detect`
> 协议：16 字节，USART3 115200 8N1，CRC-8/SMBUS
> 引脚：`main/boat_uart_pins.hpp`

---

## 1. 接线（默认）

ESP32 侧默认用 **IO14 = TX，IO21 = RX**，UART1：

```c
#define BOAT_UART_PORT     UART_NUM_1
#define BOAT_UART_TX_GPIO  14
#define BOAT_UART_RX_GPIO  21
#define BOAT_UART_BAUDRATE 115200
```

| ESP32 | STM32 |
|---|---|
| IO14 (TX) | **PB11 (USART3 RX)** |
| IO21 (RX) | **PB10 (USART3 TX)** |
| GND | GND |

> 注意这里是交叉：ESP32 的 TX 接 STM32 的 RX（PB11），ESP32 的 RX 接 STM32 的 TX（PB10）。

选脚原因：

- 相机占用 IO4~IO13、IO15~IO18；IO14 不在里面。
- IO0 是 BOOT，IO2 接 LED，IO19/20 是 USB，IO43/44 是 UART0/CH340。
- **这只是默认建议；实际如果接的不是 IO14/IO21，改 `boat_uart_pins.hpp` 两个宏即可。**

---

## 2. 固件里的结构

```text
app_main
  ├─ 创建视觉共享 mutex
  ├─ 初始化 UART1（IO14/IO21）→ 创建 50 ms 控制任务（core1，优先级 6）
  └─ 初始化相机 → camera_main（主任务，core1）
```

### 2.1 50 ms 控制任务

每个 50 ms 做四件事：

1. **收**：`uart_read_bytes` 读串口字节 → `FrameParser` 找 16 字节帧 → `decode_state` → `mission.on_state`
2. **取观测**：从共享变量拿相机任务最新的 `TargetObservation` / `ChannelObservation`；
   如果观测时间戳超过 `target_lost_ms` / `channel_lost_ms`，强制 `visible=false`
3. **状态机**：`mission.tick(now)` → 一条 `Command`
4. **发**：`cmd.seq = seq.next()` → `encode_command` → `uart_write_bytes`

上电后不管有没有 AUTO，都会持续发 `HOLD`：

- 下位机 MANUAL 时忽略，但保持“最近 200 ms 有帧级有效 v2 帧”，这样飞手切 AUTO 时能直接进；
- 进入 AUTO 后，状态机按 OUTBOUND / ORBIT / RETURN / 停车握手走。

### 2.2 相机任务

每个相机帧：

- HSV → `Confirmer` → 目标框 → 方位角 + 距离（距离用 `object_height_cm=60` 初值估算，标定后更准）
- HSV → `find_channel_pair` → 左右通道浮漂配对
- 把两个观测带时间戳写进共享变量

`Confirmer` 已改成**优先跟上一帧位置附近、尺寸相近的候选**；
找不到匹配才用面积最大的候选重新起轨迹。这样画面里同时有中间浮标和通道浮漂时，
不会因为某个浮漂变大就把目标切过去。

通道配对排除中间浮标的规则：

- `OUTBOUND` / `ORBIT`：把当前跟踪的中间浮标（最大候选）排除；
- `RETURN` 及之后：不再排除，因为这时候画面里主要就是左右通道浮漂。

> 这个规则是启发式，还没有用真实红浮标照片/相机帧验证；需要看日志再调。

---

## 3. 烧录后看什么

```bash
source ~/esp/esp-idf/export.sh
cd firmware/buoy_detect
idf.py -p /dev/ttyACM0 flash monitor
```

正常应看到：

```text
boat_link: UART1 TX=IO14 RX=IO21 115200 8N1; 50 ms control task on core1
boat_cam: camera init ok, QVGA RGB565 320x240
boat_cam: sensor PID=0x3660 (OV3660)
boat_link: status: state_frames=123 auto=0 armed=0 fault=0 estop=0 psi=... target=0 channel=0
boat_link: phase STANDBY -> OUTBOUND (auto=1 armed=1 link_lost=0)
```

排查：

| 现象 | 先看什么 |
|---|---|
| `state_frames` 一直是 0 | 接线（TX/RX 交叉）、共地、STM32 USART3 是否在发、波特率 |
| `auto=0` | 飞手还没切 AUTO |
| `phase` 一直 STANDBY | 未解锁/未 AUTO；状态帧 bit3/bit0 |
| `phase` OUTBOUND 但 `target=0` | 红色 HSV 没确认到浮标；看 `boat_cam` 候选日志 |
| 一直 TARGET_HOLD | 浮标丢了 >250 ms，且盲转被关掉 |
| 一直 ORBIT_BLIND | 浮标丢了，正在按最后方向盲转到半周；看目标是否会回来 |
| 一直 RETURN_SEARCH | 半周完成但通道还没进视野，正在直线返航等待 |
| 一直 RETURN | 已转满 180°，但左右通道浮漂还不居中/不对称 |
| STOP_HANDSHAKE 不退出 | 飞手还没切回 MANUAL（状态帧 bit3 仍为 1） |
| LINK_LOST | 状态帧 500 ms 没来；看接线/下位机是否在发 |
| 相机 `camera init failed` | 排线/供电/IO4、IO5 被占；会回退绿色自测 |

---

## 4. 安全行为

- 上电/ MANUAL：持续 `HOLD`（speed=0）
- AUTO + 没看到浮标：`HOLD` speed=30% 直行
- 看到浮标：`TRACK` speed=30%，角度 = 浮标读数 − θ_cam − 绕行偏置（默认 90°）
- 丢浮标 >250 ms：默认 `ORBIT_BLIND` 按最后方向继续转到半周；目标回来恢复 `ORBIT`；关掉盲转则 `HOLD` 等回来
- 状态帧 500 ms 没来：`HOLD`
- 下位机故障/急停：`HOLD`
- AUTO 下连续 6 个状态帧 `echo_seq` 不前进（或 `cmd_executed` 一直 0）：
  判定命令未被接受 → `COMMAND_REJECT`，降级 `HOLD`，等飞手切 MANUAL
- 绕满 180° 且通道对称：`TRACK` speed=0、hold_heading=0，50 ms 重发到 bit3=0
- 半周后没看到通道：`RETURN_SEARCH` 先 `HOLD` speed=30% 直线返航；超时仍无通道 → `CHANNEL_HOLD`
- 视觉急停接口 `request_emergency_stop()` 保留；BOOT/IO0 不用于急停（实测会被 USB 转串口自动下载电路拉低，误触发）

---

## 5. PC 串口联调工具

脚本：`tools/boat_serial_tool.py`（只用标准库，不依赖 pyserial）

### 5.1 没有 STM32 时，模拟下位机测 ESP32

```bash
python3 tools/boat_serial_tool.py --sim-lower --port /dev/ttyUSB0
```

USB-TTL：TX→ESP32 RX(IO21)，RX→ESP32 TX(IO14)，GND 共地。

终端里按：

- `u`：解锁/上锁
- `a`：切 AUTO/MANUAL
- `m`：回 MANUAL
- `f`：故障；`e`：急停
- `h`：航向归零
- `q`：退出

模拟器会 20 Hz 回状态帧，收到视觉命令后会按 `echo_delay` 回显序号；
TRACK 且 speed≠0 时按 `--turn-dps`（默认 30°/s）积分航向，方便测 180° 半周判圈。
用它可以让 ESP32 在没有 STM32 的情况下跑完整任务状态机。

### 5.2 用 PC 直接测 STM32 的 v2.9 实现

```bash
python3 tools/boat_serial_tool.py --sim-esp32 --port /dev/ttyUSB0 --mode hold
python3 tools/boat_serial_tool.py --sim-esp32 --port /dev/ttyUSB0 \
    --mode track --angle 123 --speed 30 --duration 5
python3 tools/boat_serial_tool.py --sim-esp32 --port /dev/ttyUSB0 \
    --vector track-hold --duration 2
```

- `--mode hold|track|stop|heading`，20 Hz 发；
- `--angle` 单位 0.1°，`--speed` 百分比；
- `--vector` 发一条官方测试帧（只发一次，不连发）；
- STOP 会锁存，测完要重新解锁；注意别让船真的跑起来。

### 5.3 只监听

```bash
python3 tools/boat_serial_tool.py --decode --port /dev/ttyUSB0
```

### 5.4 自检

```bash
python3 tools/boat_serial_tool.py --self-test
```

测 10 条官方帧 + 1 条盲转 TRACK 帧、状态帧编码往返、字节流解析、假下位机 echo/忽略/航向积分、
命令构造和官方 TRACK 帧逐字节一致。

---

## 6. 还没做/待确认

- ⏳ **没连开发板**：还没烧录验证 UART/相机/状态机
- ⏳ **UART 引脚**：默认 IO14/IO21，需确认实际接线
- ⏳ 红色 HSV 阈值还没用红色实物照片调
- ⏳ 目标选择/通道配对是启发式，需真实画面验证
- ⏳ HFOV、θ_cam、距离（`distance_cm`）标定
- ⏳ 绕行半径控制（目前固定 90° 切线，半径≈初始距离）
