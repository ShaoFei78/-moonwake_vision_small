/*
 * ESP32 ↔ STM32 视觉链路（v2.9）UART 引脚
 *
 * STM32 侧：USART3，PB10=TX，PB11=RX，115200 8N1。
 * 接线：ESP32 TX → STM32 PB11，ESP32 RX → STM32 PB10，共地。
 *
 * ESP32 侧默认选 IO14(TX) / IO21(RX)：
 *   - 相机占用 IO4~IO13、IO15~IO18；IO14 不在相机列表里
 *   - IO0 是 BOOT，IO2 接 LED，IO19/20 是 USB，IO43/44 是 UART0/CH340
 *   - 如果实际接线不是这两个脚，改下面两个宏即可。
 */
#pragma once

#include "driver/uart.h"

#define BOAT_UART_PORT     UART_NUM_1
#define BOAT_UART_TX_GPIO  14
#define BOAT_UART_RX_GPIO  21
#define BOAT_UART_BAUDRATE 115200
