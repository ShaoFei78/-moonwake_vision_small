# ESP32 浮标视觉（Moonwake）

> 2026-12-16 · 协议 v2.9
> 固件主工程：`firmware/buoy_detect`
> 协议文档：`protocol/串口协议v2.9.1-精简版.docx`（v2.9 + TRACK flags bit2 `open_loop` 盲转；帧格式/CRC 不变）
> 本仓库包含两份 ESP-IDF 固件工程、PC 端工具、host 测试和文档。
> 硬件参考：`hardware/图片.png`（相机插座/引脚定义）、
> `hardware/1794186803420280.pdf`（ESP32-S3-CAM 原理图）、`hardware/1795051251746169.pdf`（OV3660 datasheet）。

---

> **当前任务形态**：`hardware/任务流程图.png` 的最终任务是“直行出发 → 绕浮标半周（180°）→ 沿平行返航线返回起点”，
> 起点/终点有两颗红色通道浮漂。状态机已改为半周，并加了：
> - `ORBIT_BLIND`：转弯丢目标时按最后方向盲转，等目标回来或转满半周；
> - `RETURN_SEARCH`：半周后没看到通道就先直线返航等待；
> - `orbit_complete_ddeg=1800`、`orbit_max_ddeg=2400`、`return_search_timeout_ms=15000`。
> - 首次转弯距离 `start_orbit_distance_cm=200`（2.0 m，可调；0=看到就转）；初值按“船长 1.5 m + 浮漂半径 0.25 m + 0.25 m 余量”估，实船要再测。
> - 浮标可见高度初值 `object_height_cm=60`（图上约 600 mm），用于把框高换成 `distance_cm`；实拍后要标定。
> 注意：90° 切线与 60° 视场的相机可见性仍需实拍/镜头确认；如果 HFOV 只有 60°，见
> [相机标定-操作步骤.md](docs/相机标定-操作步骤.md) 里的安装建议。

## 0. 当前进度（速览）

| 事项 | 状态 |
|---|---|
| v2.9.1 协议测试帧 CRC 复算 | ✅ 11/11 通过（10 官方 + 1 盲转 TRACK；帧格式/CRC 不变） |
| ESP32 侧 v2.9.1 协议模块 | ✅ 已写入固件工程；PC 单元测试 238 项通过 |
| 红色浮标设备端判据 | ✅ R 最大 + 两段色相跨 0；PC 24 项 + 65536 色逐色比对通过 |
| 红色浮标调参工具 | ✅ `tools/hsv_tune.py`（含合成演示图） |
| 相机标定工具 | ✅ `tools/calibrate_camera.py`：角度样本反算焦距/HFOV、距离样本反算浮标高度、θ_cam 换算；自检通过 |
| 相机视频流（调机） | ✅ 独立工程 `buoy_cam_stream`：板子开 WiFi `buoy-cam`，浏览器看 MJPEG |
| 固件构建 | ✅ `idf.py build` 通过（esp32-camera；app 约 701 KB，分区 91% 空闲；TF 存图已移除） |
| 任务状态机核心 | ✅ 已写入固件工程；PC 测试 123 项通过；半周 180°、按距离开始转弯、盲转/返航搜索、停车握手、丢目标/丢链路/故障/急停、命令未被 echo → HOLD |
| 绕行半径控制 | ✅ `orbit_radius_control`（默认关闭）；用 `distance_cm` 偏差调整偏置，夹在 40°~140°；测试通过，等距离标定 |
| 控制胶水层 ControlCore | ✅ `boat_control_core.{hpp,cpp}`；PC 测试 55 项通过；覆盖字节流、状态帧、视觉过期、echo 降级、链路恢复 |
| 视觉胶水层 VisionCore | ✅ `boat_vision_core.{hpp,cpp}`；PC 测试 43 项通过；覆盖目标确认/方位角/距离、通道配对与目标排除、时间戳 |
| 全流程软件在环 | ✅ `test_mission_sil`：ControlCore + 假下位机闭环，OUTBOUND → ORBIT → 转满 180° → 停车握手 → DONE |
| 视觉急停接口 | ✅ `Mission::request_emergency_stop` 保留；BOOT/IO0 不用于急停（上板实测会被自动下载电路拉低） |
| 通道左右浮漂配对 | ✅ `boat_channel.{hpp,cpp}`；PC 测试 25 项通过；输出中点/对称/够近 |
| 像素→方位角/距离 | ✅ `boat_camera.hpp`；PC 测试 15 项通过；HFOV 默认 60° 是占位，需实物标定 |
| 目标跟踪/确认器 | ✅ 多候选时优先跟上一帧位置附近的目标；输出 `last_index()` 给通道配对排除；PC 测试 26 项通过 |
| 红色浮标照片 | ⏳ 未采（由外部设备采集；固件只做检测） |
| OV3660 相机引脚 | ✅ 已确认（ESP32-S3-CAM / CAMERA_MODEL_ESP32S3_EYE） |
| 相机驱动 / HSV bring-up | ✅ 上板实测：OV3660 PID 0x3660、QVGA RGB565、11 FPS、检测约 22 ms |
| UART v2.9 收发（代码） | ✅ 50 ms 控制任务：收状态帧/发命令；默认 IO14/IO21；STM32 还没接，state_frames=0 |
| PC 串口联调工具 | ✅ `tools/boat_serial_tool.py`；可模拟下位机/上位机；自检通过 |
| 上板联调/标定 | ⏳ 下一步 |

---

## 1. CRC 复算结果

协议 v2.9 第 6 节 7 条命令 + 3 条状态帧逐条重算 CRC-8/SMBUS
（poly=0x07，init=0，覆盖前 15 字节），与文档第 16 字节全部一致。
本次没有改协议，只把参考实现更新到 v2.9。

| # | 帧 | 文档 CRC | 复算 CRC |
|---|---|---|---|
| 1 | STOP seq=0 | 50 | 50 |
| 2 | HOLD seq=1 | 27 | 27 |
| 3 | HEADING 180.0° seq=2 | 6D | 6D |
| 4 | TRACK +12.3° seq=3 | 10 | 10 |
| 5 | TRACK hold_heading seq=4 | 38 | 38 |
| 6 | TRACK 到位停车 seq=5 | F1 | F1 |
| 7 | TRACK 后退 −30% seq=6 | 98 | 98 |
| 8 | 状态：未解锁 | 6A | 6A |
| 9 | 状态：已解锁+AUTO | DD | DD |
| 10 | 状态：故障 | 2B | 2B |

**发现的旧问题**：`protocol/protocol_v2.py` 原来还是 v2.0/v2.4 字段
（状态帧字节 13 当速度、字节 14 当 echo），自带旧状态向量的 CRC 虽然能过，
字段含义已经过期。现在已替换为 v2.9 版（`tools/protocol_v29.py` 是同一份内容）。
以后改协议字段，先跑一次 `python3 tools/protocol_v29.py`。

---

## 2. 固件工程里已经改了什么

### 2.1 新增协议模块

- `main/boat_proto_v29.hpp`
- `main/boat_proto_v29.cpp`

内容：

- `crc8()`：与协议 C 参考实现一致
- 命令帧组/解帧；按模式自动生成 flags
  - TRACK：bit0 = 有效角度，bit1 = hold_heading
  - HEADING：bit0 恒 1；STOP/HOLD/RETURN：flags 清零
  - 参数越界拒绝组帧
- 状态帧解析：status、AUTO、实际模式、航向、偏航角速度、电池、
  `cmd_executed`、`echo_seq`
- `FrameParser`：逐字节喂入、半包、噪声、`A5 5A` 假同步、payload 内出现同步字
- `SeqCounter`：+1、255→0 回绕
- `StateLink`：状态帧 500 ms 心跳
- `echo_status()`：`(发出 seq − echo_seq) & 0xFF` 的 0 / 1..127 / ≥128
- `AckTracker`：协议 7.2 的“连续 6 个状态帧未 echo → 未接受”
  - MANUAL 下不计数
  - echo 已跳到更新的 seq → `Superseded`
  - 建议只对“模式/参数变化”的帧 arm，不要对 50 ms 心跳每帧 arm

`main/CMakeLists.txt` 是 `SRC_DIRS ./`，所以新 `.cpp` 自动编译，不用改 CMake。
这个模块不碰 UART/FreeRTOS，接串口时再加 50 ms 发帧任务和 UART 收包调用即可。

### 2.2 红色浮标判据

`main/buoy_hsv.hpp` / `main/buoy_hsv.cpp`：

- `HsvConfig` 增加：
  - `h1_min/h1_max`、`h2_min/h2_max`、`hue_two_ranges`（红色跨 0，两段）
  - `dominant_channel`：0=R，1=G，2=B
- 默认参数改为红色：R 最大、`H[0,10] ∪ [170,180]`、`S≥70`、`V≥50`。
  **这些只是起调值，必须用红色照片重调。**
- 绿色旧参数保留为 `HsvConfig::green_legacy()`。
- 判据抽成 `hsv_accept<DOM>()`，设备端热循环和 PC 测试共用。
- 主通道用模板参数在编译期定死，热循环没有额外分支。
- 连通域、面积过滤、3 帧确认的框架不变。
- 红色默认值下 320×240 最小面积约 36 px；`min_area_ratio` 仍是 4.7e-4。

`main/app_main.cpp` 的内嵌自测图是绿色浮标，所以自测明确使用
`green_legacy()`，不要误以为它验证了红色。接相机后换成红色配置和实际帧。

### 2.3 参考编解码器

`protocol/protocol_v2.py` 已更新为 v2.9：命令 flags 含 `hold_heading`，
状态帧字节 13 = flags（`cmd_executed`）、字节 14 = `echo_seq`，
10 条官方测试向量 + 1 条盲转 TRACK 向量随文件自带自检。

### 2.4 任务状态机

- `main/boat_mission.hpp`
- `main/boat_mission.cpp`

状态：STANDBY / OUTBOUND / ORBIT / ORBIT_BLIND / TARGET_HOLD / RETURN_SEARCH / RETURN /
CHANNEL_HOLD / STOP_HANDSHAKE / LINK_LOST / FAULT / EMERGENCY_STOP / ABORT_HOLD / DONE。

核心规则：

- 状态帧 500 ms 心跳；丢链路发 HOLD，恢复后从 OUTBOUND 重来
- 航向 unwrap，单帧 |Δψ| > 90° 丢弃；累计 |ΣΔψ| ≥ 180° 判“绕浮标半周”
- 半周后要视觉确认通道对称才停车；通道可见但不居中 → RETURN 对准通道中点；通道还没看到 → RETURN_SEARCH 直线返航搜索
- 停车用 TRACK speed=0、hold_heading=0，50 ms 重发直到 bit3=0，然后停发
- 转弯丢目标 → ORBIT_BLIND 按最后方向盲转到半周（可关）；未开盲转 → TARGET_HOLD；下位机故障/急停 → HOLD；视觉主动急停 → STOP
- 默认绕行偏置 90°（旧计划 40° 的几何问题见 4.1）；θ_cam 默认 0，标定后填；半周后走 RETURN_SEARCH/RETURN
- 首次转弯距离 `start_orbit_distance_cm=200`；0=关闭。距离必须有效（`object_height_cm>0`）且 `distance_cm<=阈值` 才从 OUTBOUND 进 ORBIT
- 半径反馈 `orbit_radius_control` 默认关闭；开启后 `偏置 = 90° − k×(距离−目标半径)`，夹在 40°~140°；
  距离无效（0xFFFF）自动退回固定 90°
- 默认 `require_channel_close=false`：先按“左右对称”停车；距离标定后再加“够近”条件
- 半周 blind 默认开：`blind_orbit_enabled=true`；要纯视觉、丢目标就停，可设 false

状态机只吃观测/状态帧、吐命令；相机像素到方位角、目标跟踪、UART 收发已经接上。
`main/boat_control_core.{hpp,cpp}` 把“串口字节 → 状态帧 → mission/EchoWatch → 视觉观测
→ 命令/seq”这段 50 ms 胶水抽成了不依赖 ESP-IDF 的类，PC 上可用假状态帧/假视觉测试。
通道左右浮漂的配对已经有单独的几何函数。设计说明见
[任务状态机设计.md](<docs/任务状态机设计.md>)。

### 2.5 通道左右浮漂配对

- `main/boat_channel.hpp`
- `main/boat_channel.cpp`

输入 HSV 候选框，找一对最像“左右通道浮漂”的框，输出：左右索引、中点像素坐标、
平均面积/框高、是否对称、是否够近。

- 可传入 `exclude_index` 排除当前跟踪的中间浮标
  - 相机任务现在用 `Confirmer::last_index()` 传入被跟踪目标在原始候选中的下标，
    不再写死排除 `raw[0]`（面积最大的那个）；目标不是最大时也能正确排除
- 过滤条件：面积差 ≤ 50%、垂直差 ≤ 20% 图高、水平间距 ≥ 10% 图宽、填充率差 ≤ 0.4
- 对称判据：左右中点在画面中心 ±8% 图宽内
- “够近”：平均框高 / 图高 ≥ `close_height_ratio`（默认 0=不启用）
- 取满足条件里“较小候选面积”最大的一对

这些比例都是起调值，需要红色实物照片/相机帧再调。它只做几何配对；
像素→方位角的公式在 `boat_camera.hpp`，但 FOV/焦距还要标定。

### 2.6 像素 → 方位角 / 距离

- `main/boat_camera.hpp`

针孔模型：`f = (图宽/2) / tan(水平视场角/2)`，
`方位角 = atan((cx - 图宽/2) / f)`，右正左负，输出 0.1°。
现在默认 `object_height_cm=60`（图上约 600 mm），`distance_cm` 已经是有效值但还只是估算；用 `calibrate_camera.py --height-sample` 标定后更准。

默认 `horizontal_fov_deg = 60°` **只是占位值**，必须用实物标定；
也支持直接填 `focal_length_px`。`flip_horizontal` 用于画面左右镜像。
θ_cam 不在这里扣，由状态机的 `MissionConfig::theta_cam_ddeg` 处理。

标定步骤见 [相机标定与方向验证.md](<docs/相机标定与方向验证.md>)。

### 2.7 OV3660 相机接入

- `main/camera_pins.hpp`：ESP32-S3-CAM / `CAMERA_MODEL_ESP32S3_EYE` 引脚
  - XCLK=15，SIOD/SIOC=4/5，VSYNC=6，HREF=7，PCLK=13
  - Y2~Y9 = 11/9/8/10/12/18/17/16（对应 D0~D7）
  - PWDN/RESET = -1（板子自己处理）
- `main/idf_component.yml`：增加 `espressif/esp32-camera`（实际 2.2.0，支持 OV3660）
- `main/app_main.cpp`：先起 **UART + 50 ms 控制任务**（持续发 HOLD），再初始化相机
  - 相机：QVGA 320×240 RGB565、PSRAM 双缓冲、`CAMERA_GRAB_LATEST`
  - 相机任务把目标/通道观测带时间戳写进共享变量；控制任务喂给状态机
  - 成功：每 500 ms 打印帧率、检测候选、框、方位角、检测耗时、前 4 个候选、通道配对
  - 失败：打印 `camera init failed`，回退旧的绿色浮标自测
- 目标确认/跟踪用 `Confirmer`（连续 3 帧；多候选时优先跟上一帧附近的目标）
- 视觉胶水层 `main/boat_vision_core.{hpp,cpp}`：HSV 候选 → 跟踪/确认 → 方位角/距离
  → 通道配对（按阶段排除目标）→ 带时间戳的观测；相机循环只负责取帧/检测/日志
- 方位角用 `boat_camera.hpp`
- 目前 HFOV 还是 60° 占位；`object_height_cm` 用 60 cm 初值，距离有效但仍是估算，未标定
- **还没烧到板上验证**：当前环境没有连接开发板，只完成了编译

接入说明：[相机接入-ESP32S3-CAM.md](<docs/相机接入-ESP32S3-CAM.md>)。

### 2.8 UART 链路 + 50 ms 控制任务

- `main/boat_uart_pins.hpp`：默认 **UART1，TX=IO14，RX=IO21**，115200 8N1
  - 接线：ESP32 TX(IO14) → STM32 PB11，ESP32 RX(IO21) → STM32 PB10，共地
  - 如果实际接线不同，改这两个宏即可
- 控制任务（core1，优先级 6，50 ms）：
  - 读串口字 → `FrameParser` → `decode_state` → `mission.on_state`
  - 从共享变量取相机观测；时间戳超时就降级成 `visible=false`
  - `mission.tick()` → 填 `seq` → `encode_command` → UART 发送
- 上电就持续发 HOLD；MANUAL 下被忽略，但保持“最近 200 ms 有有效帧”，飞手切 AUTO 时能直接进
- 状态帧 500 ms 没来、故障/急停、丢目标都有 HOLD 兜底
- **命令看门狗**：AUTO 下连续 6 个状态帧 `echo_seq` 不前进（或 `cmd_executed` 一直为 0）
  → `COMMAND_REJECT`，降级 HOLD，等飞手切 MANUAL 再重进 AUTO
- 停车握手持续发 TRACK speed=0/hold_heading=0，直到状态帧 bit3=0
- **视觉急停接口保留**（`Mission::request_emergency_stop`），但 **BOOT/IO0 不用于急停**：
  上板实测 IO0 会被 USB 转串口自动下载电路拉低，导致误触发；急停用遥控器或后续独立按键
- **UART 引脚、状态帧到达、AUTO 切换都还没在实物上验证**

联调说明：[UART链路与联调.md](<docs/UART链路与联调.md>)。

### 2.9 采图（外部设备）

- 按你的要求，ESP32 固件不再保存照片；TF 卡 / SD / FATFS 代码已移除（省 Flash/RAM，启动也不再等卡）。
- 红色浮标照片由另一台设备采集；用 `tools/hsv_tune.py --images <目录>` 调参。
- 最终阈值建议再在 OV3660 的实拍画面上核对一次：不同相机/镜头/白平衡会有差异。

---

## 3. PC 工具

### 3.1 红色 HSV 调参：`tools/hsv_tune.py`

```bash
cd moonwake_vision
python3 tools/hsv_tune.py --images ~/red_photos
python3 tools/hsv_tune.py --images ~/red_photos --resize 320x240
python3 tools/hsv_tune.py --images samples          # 合成演示图，先熟悉工具
```

- `n/p` 切图，`s` 保存参数并打印 C++ 片段，`w` 存带框图和 mask，`r` 恢复默认，`q` 退出
- 默认模拟 RGB565 量化；`--no-rgb565` 可关闭
- `--check` 无界面批处理；`--config` 载入 JSON
- 判据与固件是同一套整数公式：全部 65536 种 RGB565 颜色已逐色比对一致

### 3.2 核心与生成

- `tools/hsv_core.py`：Python 版判据（numpy + OpenCV），供工具和测试复用
- `tools/protocol_v29.py`：v2.9 参考编解码器（含状态帧编码，PC 模拟下位机用）
- `tools/boat_serial_tool.py`：PC 串口联调工具（模拟下位机/上位机/监听）
- `tools/calibrate_camera.py`：相机标定（角度样本→焦距/HFOV，距离样本→浮标高度，正前方读数→θ_cam）
- `tools/gen_demo_red.py`：生成 `samples/` 里的合成演示图
- `tools/orbit_sim.py`：绕行偏置的几何检查（40° vs 90°）
- `docs/红色浮标采图与调参.md`：采图清单、调参顺序、验收指标
- `docs/任务状态机设计.md`：状态流转、默认参数、还没做的部分
- `docs/相机标定与方向验证.md`：HFOV/θ_cam/左右方向/距离的标定原理
- `docs/相机标定-操作步骤.md`：**红浮标+卷尺的逐步操作文档**（不需要棋盘格）
- `docs/相机接入-ESP32S3-CAM.md`：引脚、配置、烧录后应看到的日志、RGB565 字节序排查
- `docs/UART链路与联调.md`：UART 接线、50 ms 控制任务、状态机联调日志和排查
- `docs/相机视频流.md`：独立视频流工程、WiFi AP、浏览器地址、烧回识别固件

`samples/` 是合成图，只能练手，**不能当标定数据**。

---

## 4. 测试怎么跑

```bash
cd moonwake_vision
make test
```

当前结果：

```text
C++ 协议测试       238 passed, 0 failed
C++ HSV 判据测试    24 passed, 0 failed
C++ 任务状态机测试  123 passed, 0 failed
C++ 通道配对测试    25 passed, 0 failed
C++ 相机换算测试    15 passed, 0 failed
C++ 目标跟踪测试    26 passed, 0 failed
C++ 控制胶水测试    55 passed, 0 failed
C++ 视觉胶水测试    43 passed, 0 failed
C++ 软件在环测试    12 passed, 0 failed
RGB565 逐色比对     65536 种颜色全部一致（红接受 7396，绿接受 15603）
Python 协议自检    11/11 条（10 官方 + 1 盲转）CRC 通过
Python HSV 测试     22 项检查 + 合成图检出 1 框
Python 串口工具自检  通过（假下位机/字节流解析/状态帧往返）
Python 相机标定自检  通过（焦距/HFOV/浮标高度/符号检查）
```

测试编译的是固件工程 `firmware/buoy_detect/main` 里的真实源码，
不是副本。

固件构建：

```bash
source ~/esp/esp-idf/export.sh
cd firmware/buoy_detect
# 仓库不带 sdkconfig，首次 clone 先设 target
idf.py set-target esp32s3
idf.py build
```

加相机、UART 控制任务、移除了 TF/SD/FATFS 后构建通过，app 约 701 KB、分区剩余 91%。
已上板实测：OV3660 PID 0x3660、QVGA RGB565、约 11 FPS、检测约 22 ms。
当前板子上运行识别/控制固件；STM32 还没接，`state_frames=0`。烧录和预期日志见
[相机接入-ESP32S3-CAM.md](<docs/相机接入-ESP32S3-CAM.md>)。

---

## 4.1 一个需要尽快确认的控制律问题

协议 §3.3 原计划用“TRACK + (β − 40°)”绕行，让浮标保持在船头右侧 40°。
在理想航向环下，这会让船走**向内的螺旋**，不是等半径圆：

| 偏置 | 航向转 90° 后距离 | 转 180° 后距离 | 转 350° 后距离 |
|---|---|---|---|
| 40°（旧计划） | 1.31 m | 0.20 m | 0.01 m |
| 80° | 6.44 m | 4.88 m | 2.89 m |
| 90° | 8.50 m | 8.50 m | 8.50 m |

（假设初始距离 8.5 m。脚本：`tools/orbit_sim.py`。）

原因：船头指向“浮标方向左偏 40°”时，前进速度仍有 cos40°≈77% 是指向浮标的，
所以每前进一点就靠近一点。真正保持半径的切入角是 90°；如果想控制绕行半径，
还需要用 `distance_cm`（或像素尺寸估距）做半径反馈。

这只是理想公式检查，真实航向环有延迟；但这是上水前必须和队友确认的点。
状态机默认先用 90°，要改回 40° 只需改 `MissionConfig::orbit_offset_ddeg`；
代码里已经加了 `orbit_radius_control`（默认关闭，等 `distance_cm`/浮标高度标定后再开），
用距离偏差动态调整偏置，太远就切进去、太近就往外让，偏置夹在 40°~140°。

---

## 5. 下一步

1. 相机已上板验证：`sensor PID=0x3660`、`camera init ok`、帧率 11 FPS、检测约 22 ms；
   还要接 STM32 确认 `boat_link: state_frames` 增长
2. **确认 UART 接线**：默认 IO14=TX→STM32 PB11，IO21=RX→STM32 PB10，共地
2.5 没有 STM32 时：用 `boat_serial_tool.py --sim-lower` 通过 USB-TTL 接 ESP32 UART1，
   先测 ESP32 的状态机；或用 `--sim-esp32` 直接测 STM32 的 v2.9 实现
3. **用外部设备采红色照片**：远/中/近、晴/阴/逆光、负样本、通道两个浮漂同框
4. 用 `hsv_tune.py --images <照片目录>` 调一版红色参数，检查负样本和远距离小目标
5. 用真实画面验证目标选择/通道配对：中间浮标 vs 通道浮漂的区分目前是启发式
6. 标定：HFOV/焦距、θ_cam、方向符号（TRACK +30° 船右转、ψ 增大）、端到端耗时
7. 台架 → 水池 → 和下位机联调

阻塞项：STM32 接线/状态帧、红色照片（外部设备采）、UART 引脚确认、真实画面下的目标区分。
（通道浮漂已确认也是红色、同一种，后续需要同框照片验证。）
