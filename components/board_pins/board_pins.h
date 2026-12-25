#pragma once

#include "driver/gpio.h"

// Board pin map for standard emotion_ultra hardware
// (ESP32-S3, 16 MB Flash, 2 MB Quad PSRAM).

// ==================== Button ====================
// User button on GPIO18: active HIGH with internal pulldown enabled.
#define BOARD_PIN_KEY1              GPIO_NUM_18
#define BOARD_PIN_KEY_ACTIVE_LEVEL  1
#define BOARD_PIN_KEY2              GPIO_NUM_NC
#define BOARD_PIN_KEY3              GPIO_NUM_NC

// ==================== Infrared ====================
#define BOARD_PIN_IR_SEND           GPIO_NUM_9
#define BOARD_PIN_IR_RECEIVE        GPIO_NUM_15

// ==================== Single RGB Status LED (Active HIGH) ====================
#define BOARD_PIN_LED_RED           GPIO_NUM_35
#define BOARD_PIN_LED_GREEN         GPIO_NUM_36
#define BOARD_PIN_LED_BLUE          GPIO_NUM_37
#define BOARD_PIN_LED1_RED          BOARD_PIN_LED_RED
#define BOARD_PIN_LED1_GREEN        BOARD_PIN_LED_GREEN
#define BOARD_PIN_LED1_BLUE         BOARD_PIN_LED_BLUE
#define BOARD_PIN_LED2_RED          BOARD_PIN_LED_RED
#define BOARD_PIN_LED2_GREEN        BOARD_PIN_LED_GREEN
#define BOARD_PIN_LED2_BLUE         BOARD_PIN_LED_BLUE
#define BOARD_PIN_LED_ACTIVE_LEVEL  1

// ==================== Sensors ====================
// OPT3004 Ambient Light Sensor (I2C0)
#define BOARD_PIN_OPT3004_SDA       GPIO_NUM_17
#define BOARD_PIN_OPT3004_SCL       GPIO_NUM_16

// SHTxx Temperature/Humidity Sensor (Soft I2C, shared with USB Serial/JTAG)
#define BOARD_PIN_SHTXX_SDA         GPIO_NUM_19
#define BOARD_PIN_SHTXX_SCL         GPIO_NUM_20

// ==================== 60 GHz mmWave Radar (Andar UART2 + Optional SPI) ====================
#define BOARD_PIN_RADAR_PWR         GPIO_NUM_5
#define BOARD_PIN_RADAR_UART_TX     GPIO_NUM_6
#define BOARD_PIN_RADAR_UART_RX     GPIO_NUM_7
// Verified on hardware: radar CS is wired to the ESP32-S3 native FSPICS0 pin
// (GPIO10), while the radar P29 status/handshake line goes to GPIO14.
#define BOARD_PIN_RADAR_SPI_P29     GPIO_NUM_14
#define BOARD_PIN_RADAR_SPI_MOSI    GPIO_NUM_11
#define BOARD_PIN_RADAR_SPI_CLK     GPIO_NUM_12
#define BOARD_PIN_RADAR_SPI_MISO    GPIO_NUM_13
#define BOARD_PIN_RADAR_SPI_CS      GPIO_NUM_10
