#include "wifi_link.h"
#include "fsl_dmamux.h"
#include "fsl_edma.h"
#include "fsl_lpspi_edma.h"
#include <string.h>

/* eDMA0 无法访问 Cortex-M7 私有 DTCM(0x20000000)，句柄(含软件TCD)与收发缓冲必须放在 SDRAM_NonCache 区 */
AT_SDRAM_NONCACHE_SECTION_ALIGN(static lpspi_master_edma_handle_t s_lpspi_edma_handle, 32);
static edma_handle_t s_edma_rx_handle;
static edma_handle_t s_edma_tx_handle;

AT_SDRAM_NONCACHE_SECTION_ALIGN(static uint8 s_tx_buf[WIFI_FRAME_MAX_BYTES], 32);
AT_SDRAM_NONCACHE_SECTION_ALIGN(static uint8 s_rx_buf[WIFI_FRAME_MAX_BYTES], 32);

static volatile uint8  s_dma_busy = 0U;
static volatile uint8  s_rx_cmd_ready = 0U;
static uint32          s_dma_start_ms = 0U;
static uint16          s_tx_seq = 0U;
static uint16          s_last_rx_seq = 0U;
static WifiRxCmd       s_latest_cmd;

static uint16 WifiLink_SumBytes(const uint8 *data, uint32 len)
{
    uint16 sum = 0U;
    uint32 i;
    for (i = 0U; i < len; i++)
    {
        sum = (uint16)(sum + data[i]);
    }
    return sum;
}

static uint16 WifiLink_CalcTxHeaderSum(const WifiTxHeader *hdr)
{
    const uint8 *raw = (const uint8 *)hdr;
    uint16 sum = WifiLink_SumBytes(raw, 14U);
    sum = (uint16)(sum + WifiLink_SumBytes(raw + 16U, WIFI_HEADER_BYTES - 16U));
    return sum;
}

static void WifiLink_EdmaCallback(LPSPI_Type *base,
                                  lpspi_master_edma_handle_t *handle,
                                  status_t status,
                                  void *userData)
{
    (void)base;
    (void)handle;
    (void)userData;

    /* 本次全双工 SPI-DMA 事务结束，拉高软件片选 */
    gpio_set_level(WIFI_LINK_CS_PIN, GPIO_HIGH);

    if (status == kStatus_Success)
    {
        WifiRxCmd rx_cmd;
        memcpy(&rx_cmd, s_rx_buf, sizeof(WifiRxCmd));

        if (rx_cmd.magic[0] == WIFI_RX_MAGIC0 &&
            rx_cmd.magic[1] == WIFI_RX_MAGIC1 &&
            rx_cmd.version == WIFI_PROTO_VERSION &&
            rx_cmd.cmd_type != WIFI_CMD_NONE)
        {
            uint16 calc_sum = WifiLink_SumBytes((const uint8 *)&rx_cmd, WIFI_HEADER_BYTES - 2U);
            if (calc_sum == rx_cmd.checksum && rx_cmd.seq != s_last_rx_seq)
            {
                s_last_rx_seq = rx_cmd.seq;
                s_latest_cmd = rx_cmd;
                s_rx_cmd_ready = 1U;
            }
        }
    }

    s_dma_busy = 0U;
}

static void WifiLink_CheckTimeout(uint32 now_ms)
{
    if (s_dma_busy && (uint32)(now_ms - s_dma_start_ms) >= WIFI_LINK_DMA_TIMEOUT_MS)
    {
        uint32 primask = interrupt_global_disable();
        if (s_dma_busy)
        {
            LPSPI_MasterTransferAbortEDMA(LPSPI1, &s_lpspi_edma_handle);
            gpio_set_level(WIFI_LINK_CS_PIN, GPIO_HIGH);
            s_dma_busy = 0U;
        }
        interrupt_global_enable(primask);
    }
}

static uint8 WifiLink_StartDMA(uint32 total_len, uint32 now_ms)
{
    lpspi_transfer_t xfer;
    status_t st;

    WifiLink_CheckTimeout(now_ms);
    if (s_dma_busy || !WifiLink_IsReady() || total_len == 0U || total_len > WIFI_FRAME_MAX_BYTES)
    {
        return 0U;
    }

    s_dma_busy     = 1U;
    s_dma_start_ms = now_ms;
    memset(s_rx_buf, 0, WIFI_HEADER_BYTES);

    xfer.txData      = s_tx_buf;
    xfer.rxData      = s_rx_buf;
    xfer.dataSize    = total_len;
    xfer.configFlags = kLPSPI_MasterPcs0 | kLPSPI_MasterPcsContinuous;

    gpio_set_level(WIFI_LINK_CS_PIN, GPIO_LOW);
    st = LPSPI_MasterTransferEDMA(LPSPI1, &s_lpspi_edma_handle, &xfer);
    if (st != kStatus_Success)
    {
        gpio_set_level(WIFI_LINK_CS_PIN, GPIO_HIGH);
        s_dma_busy = 0U;
        return 0U;
    }

    return 1U;
}

static void WifiLink_FillHeader(WifiTxHeader *hdr,
                                uint8 pkt_type,
                                uint16 img_w,
                                uint16 img_h,
                                const float *waves,
                                uint8 count,
                                uint32 timestamp_ms)
{
    uint8 n = (count > WIFI_WAVE_MAX_CH) ? WIFI_WAVE_MAX_CH : count;

    memset(hdr, 0, sizeof(WifiTxHeader));
    hdr->magic[0]     = WIFI_TX_MAGIC0;
    hdr->magic[1]     = WIFI_TX_MAGIC1;
    hdr->version      = WIFI_PROTO_VERSION;
    hdr->pkt_type     = pkt_type;
    hdr->img_w        = img_w;
    hdr->img_h        = img_h;
    hdr->frame_seq    = ++s_tx_seq;
    hdr->wave_count   = n;
    hdr->reserved     = (uint8)(s_last_rx_seq & 0xFFU);
    hdr->timestamp_ms = (uint16)(timestamp_ms & 0xFFFFU);

    if (waves != NULL && n > 0U)
    {
        memcpy(hdr->waves, waves, (size_t)n * sizeof(float));
    }

    hdr->header_sum = WifiLink_CalcTxHeaderSum(hdr);
}

void WifiLink_Init(void)
{
    edma_config_t edma_cfg;

    /* 1. 初始化硬件 SPI1（模式 0，全双工，软件片选） */
    spi_init(WIFI_LINK_SPI,
             SPI_MODE0,
             WIFI_LINK_SPI_SPEED,
             WIFI_LINK_SCK_PIN,
             WIFI_LINK_MOSI_PIN,
             WIFI_LINK_MISO_PIN,
             SPI_CS_NULL);

    /* 2. 软件 CS 默认拉高，READY 输入下拉 */
    gpio_init(WIFI_LINK_CS_PIN, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    gpio_init(WIFI_LINK_READY_PIN, GPI, GPIO_LOW, GPI_PULL_DOWN);

    /* 3. 初始化 DMAMUX 与 eDMA0（Ch2=LPSPI1_RX, Ch3=LPSPI1_TX） */
    DMAMUX_Init(DMAMUX);
    DMAMUX_SetSource(DMAMUX, WIFI_LINK_DMA_RX_CH, (uint8)kDmaRequestMuxLPSPI1Rx);
    DMAMUX_EnableChannel(DMAMUX, WIFI_LINK_DMA_RX_CH);
    DMAMUX_SetSource(DMAMUX, WIFI_LINK_DMA_TX_CH, (uint8)kDmaRequestMuxLPSPI1Tx);
    DMAMUX_EnableChannel(DMAMUX, WIFI_LINK_DMA_TX_CH);

    EDMA_GetDefaultConfig(&edma_cfg);
    EDMA_Init(DMA0, &edma_cfg);
    EDMA_CreateHandle(&s_edma_rx_handle, DMA0, WIFI_LINK_DMA_RX_CH);
    EDMA_CreateHandle(&s_edma_tx_handle, DMA0, WIFI_LINK_DMA_TX_CH);

    /* 4. 降低 eDMA 中断优先级，确保不抢占 PIT(4) 与 CSI(6) */
    interrupt_set_priority(DMA2_DMA18_IRQn, WIFI_LINK_DMA_IRQ_PRIO);
    interrupt_set_priority(DMA3_DMA19_IRQn, WIFI_LINK_DMA_IRQ_PRIO);

    /* 5. 绑定 LPSPI1 主机 eDMA 句柄与完成回调 */
    LPSPI_MasterTransferCreateHandleEDMA(LPSPI1,
                                         &s_lpspi_edma_handle,
                                         WifiLink_EdmaCallback,
                                         NULL,
                                         &s_edma_rx_handle,
                                         &s_edma_tx_handle);

    s_dma_busy     = 0U;
    s_rx_cmd_ready = 0U;
    s_tx_seq       = 0U;
    s_last_rx_seq  = 0U;
}

uint8 WifiLink_IsReady(void)
{
    return (uint8)(gpio_get_level(WIFI_LINK_READY_PIN) != 0);
}

uint8 WifiLink_IsBusy(void)
{
    return s_dma_busy;
}

uint8 WifiLink_SendWaveDMA(const float *waves, uint8 count, uint32 timestamp_ms)
{
    WifiTxHeader hdr;

    WifiLink_CheckTimeout(timestamp_ms);
    if (s_dma_busy || !WifiLink_IsReady())
    {
        return 0U;
    }

    WifiLink_FillHeader(&hdr, WIFI_PKT_WAVE_ONLY, 0U, 0U, waves, count, timestamp_ms);
    memcpy(s_tx_buf, &hdr, WIFI_HEADER_BYTES);

    return WifiLink_StartDMA(WIFI_HEADER_BYTES, timestamp_ms);
}

uint8 WifiLink_SendImageAndWaveDMA(const uint8 *gray_img, const float *waves, uint8 count, uint32 timestamp_ms)
{
    WifiTxHeader hdr;

    WifiLink_CheckTimeout(timestamp_ms);
    if (gray_img == NULL || s_dma_busy || !WifiLink_IsReady())
    {
        return 0U;
    }

    WifiLink_FillHeader(&hdr, WIFI_PKT_IMAGE_WAVE, WIFI_IMG_W, WIFI_IMG_H, waves, count, timestamp_ms);
    memcpy(s_tx_buf, &hdr, WIFI_HEADER_BYTES);
    memcpy(s_tx_buf + WIFI_HEADER_BYTES, gray_img, WIFI_IMG_BYTES);

    return WifiLink_StartDMA(WIFI_FRAME_MAX_BYTES, timestamp_ms);
}

uint8 WifiLink_PollCmd(WifiRxCmd *out_cmd)
{
    uint32 primask;

    if (!s_rx_cmd_ready || out_cmd == NULL)
    {
        return 0U;
    }

    primask = interrupt_global_disable();
    *out_cmd = s_latest_cmd;
    s_rx_cmd_ready = 0U;
    interrupt_global_enable(primask);

    return 1U;
}
