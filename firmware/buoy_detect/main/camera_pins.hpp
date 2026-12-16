/*
 * ESP32-S3-CAM / CAMERA_MODEL_ESP32S3_EYE 相机引脚
 *
 * 来源：用户提供的 ESP32-S3-CAM 原理图 + 相机插座图：
 *   - 相机插座 24pin，DVP 8 位（Y2~Y9）
 *   - PWDN / RESET 由板子处理，不接 ESP32 GPIO（-1）
 *   - SCCB 与板上的 I2C_SDA/I2C_SCL 共用 IO4/IO5
 *
 * 与 esp32-camera 例子里的 BOARD_ESP32S3_WROOM 数据脚一致：
 *   D0=Y2=11, D1=Y3=9, D2=Y4=8, D3=Y5=10,
 *   D4=Y6=12, D5=Y7=18, D6=Y8=17, D7=Y9=16
 */
#pragma once

#define CAM_PIN_PWDN  (-1)
#define CAM_PIN_RESET (-1)
#define CAM_PIN_XCLK  15
#define CAM_PIN_SIOD  4
#define CAM_PIN_SIOC  5

#define CAM_PIN_Y2 11
#define CAM_PIN_Y3 9
#define CAM_PIN_Y4 8
#define CAM_PIN_Y5 10
#define CAM_PIN_Y6 12
#define CAM_PIN_Y7 18
#define CAM_PIN_Y8 17
#define CAM_PIN_Y9 16

#define CAM_PIN_D0 CAM_PIN_Y2
#define CAM_PIN_D1 CAM_PIN_Y3
#define CAM_PIN_D2 CAM_PIN_Y4
#define CAM_PIN_D3 CAM_PIN_Y5
#define CAM_PIN_D4 CAM_PIN_Y6
#define CAM_PIN_D5 CAM_PIN_Y7
#define CAM_PIN_D6 CAM_PIN_Y8
#define CAM_PIN_D7 CAM_PIN_Y9

#define CAM_PIN_VSYNC 6
#define CAM_PIN_HREF  7
#define CAM_PIN_PCLK  13
