#ifndef WIFI_LINK_H
#define WIFI_LINK_H

#include "zf_common_headfile.h"

/* ============================================================================
 * RT1064 <-> ESP32-S3-Zero 双向全双工 SPI 通信接口（图传 + 无线调参）
 *
 * 硬件接线（双方 3.3V 信号直连，必须共地，ESP32 用独立 5V 供电）：
 *   RT1064 D12 (SPI1_SCK)   --->  ESP32-S3-Zero GPIO9  (SCK)
 *   RT1064 D13 (软件 CS)    --->  ESP32-S3-Zero GPIO10 (CS)
 *   RT1064 D14 (SPI1_MOSI)  --->  ESP32-S3-Zero GPIO11 (MOSI)
 *   RT1064 D15 (SPI1_MISO)  <---  ESP32-S3-Zero GPIO12 (MISO)
 *   RT1064 B17 (READY 输入) <---  ESP32-S3-Zero GPIO7  (READY)
 *   RT1064 GND              ----  ESP32-S3-Zero GND
 *   车上 5V 稳压            --->  ESP32-S3-Zero 5V
 * ============================================================================ */

#define WIFI_LINK_SPI           (SPI_1)
#define WIFI_LINK_SPI_SPEED     (10 * 1000 * 1000)  /* 10 MHz，短线稳定后可提至 20 MHz */

#define WIFI_LINK_SCK_PIN       (SPI1_SCK_D12)
#define WIFI_LINK_CS_PIN        (D13)               /* 软件控制片选 */
#define WIFI_LINK_MOSI_PIN      (SPI1_MOSI_D14)
#define WIFI_LINK_MISO_PIN      (SPI1_MISO_D15)
#define WIFI_LINK_READY_PIN     (B17)               /* ESP32 准备好接收/有调参下发时拉高 */

/* eDMA 通道与中断优先级（优先级 7，低于 PIT=4 和 CSI=6） */
#define WIFI_LINK_DMA_RX_CH     (2U)
#define WIFI_LINK_DMA_TX_CH     (3U)
#define WIFI_LINK_DMA_IRQ_PRIO  (7U)
#define WIFI_LINK_DMA_TIMEOUT_MS (50U)              /* 单次 DMA 超时复位阈值（ms） */

/* 双向帧协议常量 */
#define WIFI_PROTO_VERSION      (1U)
#define WIFI_TX_MAGIC0          (0xA5U)
#define WIFI_TX_MAGIC1          (0x5AU)
#define WIFI_RX_MAGIC0          (0x5AU)
#define WIFI_RX_MAGIC1          (0xA5U)

#define WIFI_PKT_WAVE_ONLY      (1U)                /* 仅 64B 波形包（高速实时发 VOFA+） */
#define WIFI_PKT_IMAGE_WAVE     (2U)                /* 64B 帧头 + 188x120 补线灰度图 */

#define WIFI_IMG_W              (MT9V03X_W)         /* 188 */
#define WIFI_IMG_H              (MT9V03X_H)         /* 120 */
#define WIFI_IMG_BYTES          (WIFI_IMG_W * WIFI_IMG_H)   /* 22560 */
#define WIFI_WAVE_MAX_CH        (12U)               /* 每包最多 12 路 float 波形 */

#define WIFI_HEADER_BYTES       (64U)
#define WIFI_FRAME_MAX_BYTES    (WIFI_HEADER_BYTES + WIFI_IMG_BYTES) /* 22624 */

/* 下行无线调参指令类型 */
#define WIFI_CMD_NONE           (0U)
#define WIFI_CMD_SET_PARAM      (1U)                /* 修改单个参数（param_id + value） */
#define WIFI_CMD_SAVE_FLASH     (2U)                /* 保存参数到 Flash */
#define WIFI_CMD_RUN_STATE      (3U)                /* 启停 / 急停控制 */
#define WIFI_CMD_ESP_INFO       (4U)                /* ESP32 上报自身 IPv4（extra[0..3]） */
#define WIFI_CMD_VIS_MODE       (5U)                /* 切换图像底图模式：GRAY(1) / BIN(0) */

/* RT1064 -> ESP32 上行帧头（固定 64 字节，小端） */
typedef struct __attribute__((packed))
{
    uint8  magic[2];                    /* 0xA5, 0x5A */
    uint8  version;                     /* WIFI_PROTO_VERSION */
    uint8  pkt_type;                    /* WIFI_PKT_WAVE_ONLY / WIFI_PKT_IMAGE_WAVE */
    uint16 img_w;                       /* 188（纯波形包时为 0） */
    uint16 img_h;                       /* 120（纯波形包时为 0） */
    uint16 frame_seq;                   /* 上行帧序号 */
    uint8  wave_count;                  /* 有效波形通道数（0..12） */
    uint8  reserved;                    /* 保留 */
    uint16 timestamp_ms;                /* 毫秒时间戳低 16 位 */
    uint16 header_sum;                  /* 除本字段外其余 62 字节累加和 */
    float  waves[WIFI_WAVE_MAX_CH];     /* 12 路 VOFA+ JustFloat 波形通道（48 字节） */
} WifiTxHeader;

/* ESP32 -> RT1064 下行调参包（固定 64 字节，小端，随全双工 MISO 返回） */
typedef struct __attribute__((packed))
{
    uint8  magic[2];                    /* 0x5A, 0xA5 */
    uint8  version;                     /* WIFI_PROTO_VERSION */
    uint8  cmd_type;                    /* WIFI_CMD_* */
    uint16 seq;                         /* 指令序号（防重复执行） */
    uint16 param_id;                    /* 参数 ID */
    float  value;                       /* 单参数值（cmd_type == SET_PARAM） */
    uint8  extra[50];                   /* 预留扩展（后续可作批量调参） */
    uint16 checksum;                    /* 前 62 字节累加和 */
} WifiRxCmd;

_Static_assert(sizeof(WifiTxHeader) == WIFI_HEADER_BYTES, "WifiTxHeader must be 64 bytes");
_Static_assert(sizeof(WifiRxCmd) == WIFI_HEADER_BYTES, "WifiRxCmd must be 64 bytes");

void  WifiLink_Init(void);
uint8 WifiLink_IsReady(void);
uint8 WifiLink_IsBusy(void);
uint8 WifiLink_SendWaveDMA(const float *waves, uint8 count, uint32 timestamp_ms);
uint8 WifiLink_SendImageAndWaveDMA(const uint8 *gray_img, const float *waves, uint8 count, uint32 timestamp_ms);
uint8 WifiLink_PollCmd(WifiRxCmd *out_cmd);

#endif /* WIFI_LINK_H */
