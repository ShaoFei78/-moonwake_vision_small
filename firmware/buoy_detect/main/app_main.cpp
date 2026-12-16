/*
 * 浮标视觉板级入口
 *
 * 默认走摄像头：OV3660 + QVGA RGB565（320×240）→ HSV 检测 → 目标确认/方位角。
 * 如果摄像头初始化失败（例如还没接排线），会回退到旧的绿色浮标自测。
 *
 * 相机引脚来自用户提供的 ESP32-S3-CAM 原理图（CAMERA_MODEL_ESP32S3_EYE）：
 * PWDN/RESET=-1，XCLK=15，SIOD/SCL=4/5，Y2..Y9=11/9/8/10/12/18/17/16，
 * VSYNC=6，HREF=7，PCLK=13。
 */
#include <cstdlib>
#include <cstring>

#include "boat_camera.hpp"
#include "boat_channel.hpp"
#include "boat_control_core.hpp"
#include "boat_mission.hpp"
#include "boat_uart_pins.hpp"
#include "boat_vision_core.hpp"
#include "buoy_hsv.hpp"
#include "buoy_track.hpp"
#include "camera_pins.hpp"
#include "dl_image_jpeg.hpp"
#include "esp_camera.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

extern const uint8_t buoy_jpg_start[] asm("_binary_buoy_jpg_start");
extern const uint8_t buoy_jpg_end[] asm("_binary_buoy_jpg_end");
static const char *TAG = "buoy_test";
static const char *TAG_CAM = "buoy_cam";
static const char *TAG_LINK = "boat_link";

// 相机任务和 50 ms 控制任务共享的最新视觉观测
static boat::TargetObservation g_target_obs;
static boat::ChannelObservation g_channel_obs;
static SemaphoreHandle_t g_vision_mutex = nullptr;
// 控制任务把当前任务阶段告诉相机任务：ORBIT 时把中间浮标从通道配对里排除，
// RETURN 时不再排除（此时画面里主要是左右通道浮漂）。
static volatile boat::MissionPhase g_mission_phase = boat::MissionPhase::kStandby;

// TF 卡存图（采红色浮标照片用）

static constexpr int DW = 320;
static constexpr int DH = 200;
static constexpr int REPS = 20;
static constexpr int FRAMES = 6;

/** 从 RGB888 的矩形区域降采样到 DW×DH，并转成 RGB565 大端。 */
static void build_rgb565(const uint8_t *src, int sw, int sh,
                         int rx, int ry, int rw, int rh, uint8_t *dst)
{
    for (int y = 0; y < DH; ++y) {
        const int sy0 = ry + y * rh / DH;
        const int sy1 = ry + (y + 1) * rh / DH;
        for (int x = 0; x < DW; ++x) {
            const int sx0 = rx + x * rw / DW;
            const int sx1 = rx + (x + 1) * rw / DW;
            uint32_t r = 0, g = 0, b = 0, n = 0;
            for (int sy = sy0; sy < sy1; ++sy) {
                const uint8_t *row = src + ((size_t)sy * sw + sx0) * 3;
                for (int sx = sx0; sx < sx1; ++sx, row += 3) {
                    r += row[0]; g += row[1]; b += row[2]; ++n;
                }
            }
            if (!n) { n = 1; }
            const uint8_t rr = (uint8_t)(r / n), gg = (uint8_t)(g / n), bb = (uint8_t)(b / n);
            const uint16_t v = (uint16_t)(((rr & 0xF8) << 8) | ((gg & 0xFC) << 3) | (bb >> 3));
            dst[((size_t)y * DW + x) * 2 + 0] = (uint8_t)(v >> 8);   // 大端
            dst[((size_t)y * DW + x) * 2 + 1] = (uint8_t)(v & 0xFF);
        }
    }
}

/** 在 RGB565 缓冲上画一个纯绿色小方块，用来模拟随机噪点。 */
static void draw_green_block(uint8_t *buf, int x, int y, int w, int h)
{
    for (int j = 0; j < h; ++j) {
        for (int i = 0; i < w; ++i) {
            const int px = x + i, py = y + j;
            if (px < 0 || py < 0 || px >= DW || py >= DH) { continue; }
            const uint16_t g = 0x07E0;   // RGB565 纯绿
            buf[((size_t)py * DW + px) * 2 + 0] = (uint8_t)(g >> 8);
            buf[((size_t)py * DW + px) * 2 + 1] = (uint8_t)(g & 0xFF);
        }
    }
}

static void run_scenario(const char *name, buoy::HsvDetector &det,
                         uint8_t *base, uint8_t *buf, bool inject_noise)
{
    static buoy::Confirmer conf;
    conf.config(3, 0.10f);          // 连续 3 帧确认，允许位移 = 画面宽 10%
    conf.reset();

    buoy::Detection raw[4];
    buoy::Detection confirmed;
    ESP_LOGI(TAG, "===== 场景 %s =====", name);
    for (int f = 1; f <= FRAMES; ++f) {
        if (inject_noise) {
            // 每帧先从干净底图重画，避免噪点累积
            memcpy(buf, base, (size_t)DW * DH * 2);
            // 再在几个相距很远的固定位置轮流画 7x7 绿块，模拟"位置乱跳的噪点"
            static const int nx[4] = {20, 270, 30, 250};
            static const int ny[4] = {20, 30, 160, 150};
            const int k = (f - 1) % 4;
            draw_green_block(buf, nx[k], ny[k], 7, 7);
        }
        const int n = det.detect(buf, DW, DH, raw, 4);
        const bool ok = conf.update(raw, n, DW, confirmed);
        ESP_LOGI(TAG, "  帧%d: 原始候选 %d，连续命中 %d，%s",
                 f, n, conf.hits(), ok ? "已确认" : "未确认");
        if (ok) {
            ESP_LOGI(TAG, "       输出框 [%d,%d,%d,%d] 面积 %d 填充率 %.2f",
                     confirmed.x, confirmed.y, confirmed.x + confirmed.w,
                     confirmed.y + confirmed.h, confirmed.area, confirmed.score);
        }
    }
}

static void legacy_green_self_test(void)
{
    dl::image::jpeg_img_t jpeg = {.data = (void *)buoy_jpg_start,
                                  .data_len = (size_t)(buoy_jpg_end - buoy_jpg_start)};
    auto img = dl::image::sw_decode_jpeg(jpeg, dl::image::DL_IMAGE_PIX_TYPE_RGB888);
    const uint8_t *src = (const uint8_t *)img.data;
    ESP_LOGI(TAG, "JPEG 解码: %dx%d", img.width, img.height);

    uint8_t *buf = (uint8_t *)heap_caps_malloc((size_t)DW * DH * 2, MALLOC_CAP_SPIRAM);
    uint8_t *base = (uint8_t *)heap_caps_malloc((size_t)DW * DH * 2, MALLOC_CAP_SPIRAM);
    if (!buf || !base) {
        ESP_LOGE(TAG, "缓冲分配失败");
        return;
    }

    static buoy::HsvDetector det;
    if (!det.init(DW, DH)) {
        return;
    }
    // 这张嵌入图是绿色浮标，所以回归自测明确使用绿色旧参数。
    // 红色任务参数是 HsvConfig::red_default()（也是默认值），接相机后切换到它。
    det.set_config(buoy::HsvConfig::green_legacy());

    // 场景 A：完整图（含浮标）
    build_rgb565(src, img.width, img.height, 0, 0, img.width, img.height, buf);
    memcpy(base, buf, (size_t)DW * DH * 2);
    run_scenario("A 含浮标", det, base, buf, false);

    // 计时：只测检测本身
    buoy::Detection tmp[4];
    int64_t t0 = esp_timer_get_time();
    for (int i = 0; i < REPS; ++i) {
        det.detect(buf, DW, DH, tmp, 4);
    }
    const int64_t dt = esp_timer_get_time() - t0;
    ESP_LOGI(TAG, "单帧检测 %.2f ms，折算 %.2f FPS（不含相机采集）",
             (float)dt / REPS / 1000.0f, REPS * 1e6f / (float)dt);

    // 场景 B：右半部分（船 + 水面，无浮标）
    const int rx = img.width / 2;
    build_rgb565(src, img.width, img.height, rx, 0, img.width - rx, img.height, buf);
    memcpy(base, buf, (size_t)DW * DH * 2);
    run_scenario("B 无浮标(含船和浪花)", det, base, buf, false);

    // 场景 C：无浮标区域 + 每帧随机位置的绿色噪点（演示时序确认挡噪点）
    build_rgb565(src, img.width, img.height, rx, 0, img.width - rx, img.height, buf);
    memcpy(base, buf, (size_t)DW * DH * 2);
    run_scenario("C 只有随机噪点", det, base, buf, true);

    heap_caps_free(buf);
    heap_caps_free(base);
    heap_caps_free(img.data);
}

// ---------------------------------------------------------------------------
// 摄像头路径：OV3660 + QVGA RGB565
// ---------------------------------------------------------------------------

static camera_config_t make_camera_config(void)
{
    camera_config_t c = {};
    c.pin_pwdn = CAM_PIN_PWDN;
    c.pin_reset = CAM_PIN_RESET;
    c.pin_xclk = CAM_PIN_XCLK;
    c.pin_sccb_sda = CAM_PIN_SIOD;
    c.pin_sccb_scl = CAM_PIN_SIOC;
    c.pin_d7 = CAM_PIN_D7;
    c.pin_d6 = CAM_PIN_D6;
    c.pin_d5 = CAM_PIN_D5;
    c.pin_d4 = CAM_PIN_D4;
    c.pin_d3 = CAM_PIN_D3;
    c.pin_d2 = CAM_PIN_D2;
    c.pin_d1 = CAM_PIN_D1;
    c.pin_d0 = CAM_PIN_D0;
    c.pin_vsync = CAM_PIN_VSYNC;
    c.pin_href = CAM_PIN_HREF;
    c.pin_pclk = CAM_PIN_PCLK;

    c.xclk_freq_hz = 20000000;
    c.ledc_timer = LEDC_TIMER_0;
    c.ledc_channel = LEDC_CHANNEL_0;

    c.pixel_format = PIXFORMAT_RGB565;  // 检测用 RGB565，不用 JPEG
    c.frame_size = FRAMESIZE_QVGA;      // 320x240
    c.jpeg_quality = 12;               // RGB565 下不使用
    c.fb_count = 2;
    c.fb_location = CAMERA_FB_IN_PSRAM;
    c.grab_mode = CAMERA_GRAB_LATEST;
    c.sccb_i2c_port = 0;
    c.jpeg_buffer_size = 0;
    return c;
}

static void camera_main(void)
{
    static buoy::HsvDetector det;
    if (!det.init(320, 240)) {
        ESP_LOGE(TAG_CAM, "HSV detector init failed");
        return;
    }
    det.set_config(buoy::HsvConfig::red_default());

    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor) {
        ESP_LOGI(TAG_CAM, "sensor PID=0x%04X (%s)",
                 (unsigned)sensor->id.PID,
                 sensor->id.PID == 0x3660 ? "OV3660" : "other");
    }

    static boat::VisionCore vision;
    boat::CameraModel cam;
    cam.width = 320;
    cam.height = 240;
    cam.horizontal_fov_deg = 60.0f;  // 占位；标定后修改
    cam.flip_horizontal = false;     // 如果画面左右反了改 true
    cam.object_height_cm = 60.0f;    // 初值：浮标可见高度约 60 cm；实测后标定
    boat::ChannelPairConfig pair_cfg;
    vision.init(cam, 3, 0.10f, pair_cfg);

    uint32_t frames = 0;
    uint32_t frames_at_last_log = 0;
    int64_t last_log_us = 0;

    while (true) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            ESP_LOGW(TAG_CAM, "esp_camera_fb_get failed");
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        if (fb->format != PIXFORMAT_RGB565 || fb->width != 320 || fb->height != 240) {
            ESP_LOGW(TAG_CAM, "unexpected frame: fmt=%d %ux%u",
                     (int)fb->format, (unsigned)fb->width, (unsigned)fb->height);
            esp_camera_fb_return(fb);
            continue;
        }

        const int64_t t0 = esp_timer_get_time();
        buoy::Detection raw[8];
        const int n = det.detect(fb->buf, fb->width, fb->height, raw, 8);
        const int64_t t1 = esp_timer_get_time();

        ++frames;

        const int64_t now_us = esp_timer_get_time();
        const uint32_t now_ms = (uint32_t)(now_us / 1000);

        boat::TargetObservation tgt;
        boat::ChannelObservation ch;
        vision.update(raw, n, now_ms, g_mission_phase, &tgt, &ch);
        const bool confirmed_ok = vision.target_confirmed();
        const bool pair_found = vision.channel_found();
        const buoy::Detection &confirmed = vision.confirmed();
        const boat::ChannelPair &pair = vision.pair();

        if (g_vision_mutex) {
            xSemaphoreTake(g_vision_mutex, portMAX_DELAY);
            g_target_obs = tgt;
            g_channel_obs = ch;
            xSemaphoreGive(g_vision_mutex);
        }

        const uint32_t elapsed_ms = (uint32_t)((now_us - last_log_us) / 1000);
        if (elapsed_ms >= 500) {
            const uint32_t fps = elapsed_ms ? (frames - frames_at_last_log) * 1000u / elapsed_ms : 0;
            frames_at_last_log = frames;
            last_log_us = now_us;

            if (confirmed_ok) {
                const int16_t bearing = tgt.bearing_ddeg;
                const int abs_b = (bearing < 0) ? -bearing : bearing;
                ESP_LOGI(TAG_CAM,
                         "frame %u fps~%u det=%d box[%d,%d,%d,%d] area=%d fill=%.2f "
                         "bearing=%s%d.%d deg dist=%u cm conf=%d det_time=%.2f ms",
                         (unsigned)frames, (unsigned)fps, n,
                         confirmed.x, confirmed.y, confirmed.x + confirmed.w,
                         confirmed.y + confirmed.h, confirmed.area, confirmed.score,
                         bearing < 0 ? "-" : "", abs_b / 10, abs_b % 10,
                         (unsigned)tgt.distance_cm, (int)tgt.confidence,
                         (float)(t1 - t0) / 1000.0f);
            } else {
                ESP_LOGI(TAG_CAM,
                         "frame %u fps~%u det=%d not confirmed (hits=%d fg=%d) "
                         "det_time=%.2f ms",
                         (unsigned)frames, (unsigned)fps, n, vision.hits(),
                         det.last_foreground(), (float)(t1 - t0) / 1000.0f);
            }

            for (int i = 0; i < n && i < 4; ++i) {
                ESP_LOGI(TAG_CAM, "  cand[%d] box[%d,%d,%d,%d] area=%d fill=%.2f",
                         i, raw[i].x, raw[i].y, raw[i].x + raw[i].w,
                         raw[i].y + raw[i].h, raw[i].area, raw[i].score);
            }

            if (pair_found) {
                ESP_LOGI(TAG_CAM,
                         "channel pair: L=%d R=%d midx=%d symmetric=%d close=%d",
                         pair.left_index, pair.right_index, pair.midpoint_x,
                         (int)pair.symmetric, (int)pair.close);
            } else if (n >= 2) {
                ESP_LOGI(TAG_CAM, "no channel pair (det=%d)", n);
            }
        }

        esp_camera_fb_return(fb);
    }
}

// ---------------------------------------------------------------------------
// v2.9 UART 链路 + 50 ms 控制任务
// ---------------------------------------------------------------------------

static bool init_boat_uart(void)
{
    uart_config_t cfg = {};
    cfg.baud_rate = BOAT_UART_BAUDRATE;
    cfg.data_bits = UART_DATA_8_BITS;
    cfg.parity = UART_PARITY_DISABLE;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;

    esp_err_t err = uart_param_config(BOAT_UART_PORT, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG_LINK, "uart_param_config failed: %s", esp_err_to_name(err));
        return false;
    }
    err = uart_set_pin(BOAT_UART_PORT, BOAT_UART_TX_GPIO, BOAT_UART_RX_GPIO,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG_LINK, "uart_set_pin failed: %s", esp_err_to_name(err));
        return false;
    }
    err = uart_driver_install(BOAT_UART_PORT, 2048, 256, 0, NULL, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG_LINK, "uart_driver_install failed: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}

static void boat_control_task(void *arg)
{
    (void)arg;

    boat::ControlCore core;
    uint8_t rxbuf[64];
    uint32_t last_status_ms = 0;
    uint32_t last_reject_count = 0;
    boat::MissionPhase last_phase = core.phase();
    TickType_t last_wake = xTaskGetTickCount();

    while (true) {
        const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);

        // 收：状态帧（低字节流，可能一次读到多帧）
        const int nread = uart_read_bytes(BOAT_UART_PORT, rxbuf, sizeof(rxbuf), 0);
        core.feed_uart(rxbuf, nread, now_ms);

        // 取相机任务的最新观测；视觉任务卡住时按超时降级为“不可见”
        boat::TargetObservation tgt;
        boat::ChannelObservation ch;
        if (g_vision_mutex) {
            xSemaphoreTake(g_vision_mutex, portMAX_DELAY);
            tgt = g_target_obs;
            ch = g_channel_obs;
            xSemaphoreGive(g_vision_mutex);
        }

        core.set_vision(tgt, ch);

        // 50 ms 一拍：状态机出命令 → 填 seq → 组帧 → 发
        boat::v2::Command cmd;
        const bool send = core.tick(now_ms, &cmd);
        g_mission_phase = core.phase();
        if (send) {
            uint8_t out[16];
            if (boat::v2::encode_command(cmd, out)) {
                uart_write_bytes(BOAT_UART_PORT, (const char *)out, 16);
            } else {
                ESP_LOGE(TAG_LINK, "encode_command failed");
            }
        }

        if (core.command_reject_count() != last_reject_count) {
            last_reject_count = core.command_reject_count();
            ESP_LOGW(TAG_LINK,
                     "command echo stalled for %d state frames; downgrade to HOLD",
                     boat::v2::EchoWatch::kStallStateFrames);
        }

        if (core.phase() != last_phase) {
            const boat::v2::State &st = core.last_state();
            ESP_LOGI(TAG_LINK, "phase %s -> %s (auto=%d armed=%d link_lost=%d)",
                     boat::mission_phase_name(last_phase),
                     boat::mission_phase_name(core.phase()),
                     (int)st.auto_mode, (int)st.armed, (int)core.link_lost());
            last_phase = core.phase();
        }

        if ((uint32_t)(now_ms - last_status_ms) >= 1000) {
            last_status_ms = now_ms;
            const boat::v2::State &st = core.last_state();
            ESP_LOGI(TAG_LINK,
                     "status: state_frames=%u auto=%d armed=%d fault=%d estop=%d "
                     "psi=%d.%d deg target=%d channel=%d",
                     (unsigned)core.state_frames(), (int)st.auto_mode, (int)st.armed,
                     (int)st.fault, (int)st.estop,
                     st.heading_ddeg / 10, st.heading_ddeg % 10,
                     (int)core.last_target_visible(),
                     (int)core.last_channel_visible());
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(50));
    }
}

extern "C" void app_main(void)
{
    g_vision_mutex = xSemaphoreCreateMutex();
    if (!g_vision_mutex) {
        ESP_LOGE(TAG_LINK, "vision mutex create failed");
    }

    // UART 和控制任务先起来：这样在相机初始化期间也持续发 HOLD，
    // 不会让已经处于 AUTO 的下位机 200 ms 超时停机。
    if (init_boat_uart()) {
        const BaseType_t ok = xTaskCreatePinnedToCore(
            boat_control_task, "boat_ctrl", 4096, NULL, 6, NULL, 1);
        if (ok != pdPASS) {
            ESP_LOGE(TAG_LINK, "control task create failed");
        } else {
            ESP_LOGI(TAG_LINK,
                     "UART%d TX=IO%d RX=IO%d %d 8N1; 50 ms control task on core1",
                     (int)BOAT_UART_PORT, BOAT_UART_TX_GPIO, BOAT_UART_RX_GPIO,
                     BOAT_UART_BAUDRATE);
        }
    } else {
        ESP_LOGE(TAG_LINK, "UART init failed; camera still runs, but no command link");
    }

    camera_config_t config = make_camera_config();
    ESP_LOGI(TAG_CAM, "starting camera init (OV3660, QVGA RGB565)");
    esp_err_t err = esp_camera_init(&config);
    if (err == ESP_OK) {
        ESP_LOGI(TAG_CAM, "camera init ok, QVGA RGB565 320x240");
        camera_main();
        return;
    }

    ESP_LOGE(TAG_CAM, "camera init failed: %s; fallback to green self-test",
             esp_err_to_name(err));
    legacy_green_self_test();
}
