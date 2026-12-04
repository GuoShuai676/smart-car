/*******************************************************************************
 * ESP32-S3-Zero 双向 WiFi-SPI 固件骨架（图传 + 无线调参）
 *
 * 硬件接线（双方 3.3V 信号直连，共地，ESP32 用独立 5V 供电）：
 *   RT1064 D12 (SPI1_SCK)   --->  ESP32 GPIO9  (SCK)
 *   RT1064 D13 (软件 CS)    --->  ESP32 GPIO10 (CS)
 *   RT1064 D14 (SPI1_MOSI)  --->  ESP32 GPIO11 (MOSI)
 *   RT1064 D15 (SPI1_MISO)  <---  ESP32 GPIO12 (MISO)
 *   RT1064 B17 (READY 输入) <---  ESP32 GPIO7  (READY)
 *   RT1064 GND              ----  ESP32 GND
 *   车上 5V 稳压            --->  ESP32 5V
 *
 * 当前为归零后的干净骨架，后续在此填充图传与无线调参协议。
 ******************************************************************************/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include "driver/spi_slave.h"
#include "driver/gpio.h"

#define AP_SSID     "SmartCar-WiFi"
#define AP_PASS     "12345678"

#define PIN_SCK     9
#define PIN_CS      10
#define PIN_MOSI    11
#define PIN_MISO    12
#define PIN_READY   7

void setup()
{
    Serial.begin(115200);
    pinMode(PIN_READY, OUTPUT);
    digitalWrite(PIN_READY, LOW);

    /* TODO: 后续在此初始化 SPI2 从机全双工、WiFi SoftAP 与 Web 调参/图传服务 */
}

void loop()
{
    /* TODO: 后续在此处理 SPI 双向帧交换与 HTTP 请求 */
    delay(10);
}
