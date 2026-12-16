# OV3660 相机接入（ESP32-S3-CAM / CAMERA_MODEL_ESP32S3_EYE）

> 2026-12-16 · 来源：用户提供的原理图、相机插座引脚图、OV3660 datasheet
> 固件：`firmware/buoy_detect`
> 引脚定义：`main/camera_pins.hpp`

---

## 1. 引脚（已确认）

板子：**ESP32-S3-CAM-开发板**，ESP32-S3-WROOM-1-N16R8。
相机插座 24pin，图上写的是 `CAMERA_MODEL_ESP32S3_EYE`。

| 相机信号 | ESP32 GPIO |
|---|---|
| PWDN | **-1**（不接 ESP32，板子处理） |
| RESET | **-1**（不接 ESP32，板子处理） |
| XCLK | **15** |
| SIOD / SDA | **4** |
| SIOC / SCL | **5** |
| VSYNC | **6** |
| HREF | **7** |
| PCLK | **13** |
| Y2 / D0 | **11** |
| Y3 / D1 | **9** |
| Y4 / D2 | **8** |
| Y5 / D3 | **10** |
| Y6 / D4 | **12** |
| Y7 / D5 | **18** |
| Y8 / D6 | **17** |
| Y9 / D7 | **16** |

注意：

- SCCB 和板上的 I2C_SDA/I2C_SCL 共用 IO4/IO5，接相机时这两个脚不要再挂别的 I2C 设备。
- PWDN/RESET 是 -1，代码里不要再给它们配 GPIO。
- 相机数据线用的是 Y2~Y9（8 位），不是 Y0/Y1，也不是 10 位并行。
- 板上的 SD 卡插座走 IO38/39/40 附近，和相机脚不冲突；但 SD 卡驱动还没接。

---

## 2. 固件里加了什么

### 2.1 依赖

`main/idf_component.yml` 增加了：

```yaml
espressif/esp32-camera: ^2.0.0
```

实际下载到 **2.2.0**，支持 OV3660（Kconfig 里 `CONFIG_OV3660_SUPPORT=y`）。
构建依赖另有 `esp_jpeg`、`esp_new_jpeg`，是相机组件带的。

### 2.2 相机配置

`main/app_main.cpp` 里：

```cpp
c.pixel_format = PIXFORMAT_RGB565;  // 检测用 RGB565，不用 JPEG
c.frame_size = FRAMESIZE_QVGA;      // 320x240
c.fb_count = 2;
c.fb_location = CAMERA_FB_IN_PSRAM;
c.grab_mode = CAMERA_GRAB_LATEST;
c.xclk_freq_hz = 20000000;
```

- QVGA 320×240 RGB565，一帧 153,600 字节
- 两块帧缓冲放 PSRAM
- 采样模式 `GRAB_LATEST`：主循环处理慢时拿最新帧，不排队旧帧
- 相机驱动任务固定 core0；主任务/视觉算法通过 sdkconfig 移到 core1，避免抢核

### 2.3 启动流程

```text
app_main
  ├─ 起 UART1 + 50 ms 控制任务（持续发 HOLD，核心1）
  ├─ esp_camera_init() 成功 → camera_main()
  │     ├─ HsvDetector init(320,240)，默认红色参数
  │     ├─ Confirmer 连续 3 帧确认（多候选时优先跟上一帧附近的目标）
  │     ├─ 每 500 ms 打印：帧率、候选数、前 4 个候选、方位角、检测耗时、通道配对
  │     ├─ 把 TargetObservation / ChannelObservation 写进共享变量
  │     ├─ 插了卡：每 2 秒存一张 /sdcard/snap_XXXX.bmp
  │     └─ 控制任务拿观测喂给 boat_mission，并每 50 ms 发 v2 命令
  └─ 失败 → 打印 camera init failed，回退绿色旧自测
```

- 控制任务在相机初始化之前就起来，所以相机初始化期间也会持续发 HOLD。
- 相机没接/排线松时，会退回旧的绿色浮标自测，不会卡死在初始化。
- 目标确认用 `Confirmer`（连续 3 帧、位置门限画面宽 10%）。
- 方位角用 `boat_camera.hpp`，**HFOV 暂时填 60°**（占位）。
- 距离字段现在用 `object_height_cm=60` 初值估算；还没标定浮标实际高度，所以是近似值。
- 通道配对规则：OUTBOUND/ORBIT/ORBIT_BLIND/TARGET_HOLD 排除当前目标，RETURN/RETURN_SEARCH 不排除（启发式，待实拍验证）。

---

## 3. 烧录后应该看到什么

```bash
source ~/esp/esp-idf/export.sh
cd firmware/buoy_detect
idf.py -p /dev/ttyACM0 flash monitor
```

正常日志（示意）：

```text
I (xxx) boat_link: UART1 TX=IO14 RX=IO21 115200 8N1; 50 ms control task on core1
I (xxx) buoy_cam: camera init ok, QVGA RGB565 320x240
I (xxx) buoy_cam: sensor PID=0x3660 (OV3660)
I (xxx) buoy_cam: frame 123 fps~10 det=1 box[...] area=... fill=... bearing=... det_time=... ms
I (xxx) buoy_cam:   cand[0] box[...] area=... fill=...
I (xxx) buoy_cam: frame 240 fps~... det=... not confirmed (hits=...)
I (xxx) buoy_cam: channel pair: L=... R=... midx=... symmetric=... close=...
I (xxx) boat_link: phase STANDBY -> OUTBOUND (auto=1 armed=1 link_lost=0)
I (xxx) boat_link: status: state_frames=... auto=... armed=... psi=... target=... channel=...
```

判断：

| 日志 | 含义 |
|---|---|
| `sensor PID=0x3660 (OV3660)` | 传感器认到了 |
| `sensor PID=... (other)` | 不是 OV3660 或驱动认错，检查排线/型号 |
| `camera init failed` | 没通信上：查 24pin 排线方向、3.3V/2.8V/1.2V 供电、IO4/5 是否被占 |
| `unexpected frame` | 不是 320×240 RGB565，检查配置/驱动 |
| `fps~10` 左右 | OV3660 在 QVGA 下的帧率；如果远低于 10，要查检测耗时/内存 |
| `bearing=...` | 方位角（0.1° 单位换算后的度数），HFOV 还没标定，先看方向对不对 |
| `not confirmed` | 检测到了候选但连续 3 帧没稳定 |
| `channel pair` | 找到左右两个相似红框；`symmetric=1` 才表示中点接近画面中心 |

**还没有在硬件上验证**：当前环境没有连开发板，所以只完成了编译；
上面这些日志是接上后预期会看到的。

---

## 4. RGB565 字节序

`HsvConfig::red_default()` 默认 `rgb565_big_endian = true`。
如果接上后红色检测明显不对（例如红色浮标检测不到，反而水面/蓝色物体乱出框），
先把 `camera_main()` 里的配置改成：

```cpp
auto red = buoy::HsvConfig::red_default();
red.rgb565_big_endian = false;  // 试另一个字节序
det.set_config(red);
```

因为相机输出是 16 位 RGB565，字节序错了颜色会整体错位。
这一步要等实物看一眼/看日志才能确定。

---

## 5. 红色照片怎么采

- ESP32 固件**不再保存照片**；TF 卡 / SD / FATFS 代码已移除（省 Flash/RAM，启动不等卡）。
- 红色浮标照片由另一台设备采集；用 `tools/hsv_tune.py --images <照片目录>` 调参。
- 最终阈值建议再在 OV3660 的实拍画面上核对一次：不同相机/镜头/白平衡会有差异。

## 6. 还没做的

- 真正烧到板上验证 PID、帧率、RGB565 字节序、UART 状态帧到达
- 目标选择/通道配对的真实画面验证（中间浮标 vs 通道浮漂）
- 红色阈值重调（等红色照片）
- HFOV/θ_cam 标定、方向符号验证
