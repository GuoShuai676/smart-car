#ifndef SWD_WIFI_BRIDGE_H
#define SWD_WIFI_BRIDGE_H

#include <WiFi.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "soc/gpio_struct.h"
#include "esp_rom_sys.h"

/* ============================================================================
 * ESP32-S3 高速流水线 Wi-Fi SWD 远程烧录桥（TCP 8082，协议 SWD2）
 *   GPIO4 -> RT1064 nRST  (低电平复位，空闲高阻)
 *   GPIO5 -> RT1064 SWCLK (空闲高阻)
 *   GPIO6 -> RT1064 SWDIO (空闲高阻)
 *
 * 提速特性：
 *   1. 可调 NOP 级半周期延时（默认 24 NOP ≈ 1.5~2 MHz SWD 时钟，比之前快 ~10x）
 *   2. 写操作支持无应答流水线（NR 指令连续发送，仅在读/SYNC 时统一返回粘滞 ACK）
 *   3. 单块支持 2048 字（8 KB）批量写入，且烧录期间暂停 loop() 的 delay(1) 与图传
 * ============================================================================ */
#define SWD_TCP_PORT        8082
#define PIN_SWD_RST         4
#define PIN_SWD_CLK         5
#define PIN_SWD_DIO         6

#define SWD_MASK_RST        (1UL << PIN_SWD_RST)
#define SWD_MASK_CLK        (1UL << PIN_SWD_CLK)
#define SWD_MASK_DIO        (1UL << PIN_SWD_DIO)

#define SWD_ACK_OK          1U
#define SWD_ACK_WAIT        2U
#define SWD_ACK_FAULT       4U
#define SWD_ACK_PARITY_ERR  8U
#define SWD_WAIT_RETRIES    256U
#define SWD_MAX_BLOCK_WORDS 2048U

/* DP RDBUFF (0x0C) 读请求字节 */
#define SWD_REQ_DP_RDBUFF   0xBDU

enum SwdBridgeCmd : uint8_t
{
    SWD_CMD_PING              = 0x01,
    SWD_CMD_CONNECT           = 0x02,
    SWD_CMD_DISCONNECT        = 0x03,
    SWD_CMD_RESET             = 0x04,
    SWD_CMD_SWJ_SEQ           = 0x05,
    SWD_CMD_XFER              = 0x06,
    SWD_CMD_READ_AP_BLOCK     = 0x07,
    SWD_CMD_WRITE_AP_BLOCK    = 0x08,
    SWD_CMD_SET_DELAY         = 0x09, /* 参数为半周期 NOP 计数 (0..255)，默认 24 ≈ 1.5MHz */
    /* 流水线无应答高速指令（不回包，错误记录到 s_swd_pipe_ack，由 SYNC 一次性取回） */
    SWD_CMD_SWJ_SEQ_NR        = 0x15,
    SWD_CMD_XFER_WRITE_NR     = 0x16,
    SWD_CMD_WRITE_AP_BLOCK_NR = 0x18,
    SWD_CMD_SYNC              = 0x1F
};

static WiFiServer s_swd_server(SWD_TCP_PORT);
static WiFiClient s_swd_client;
static uint8_t    s_swd_delay_nops = 24U;
static bool       s_swd_active     = false;
static uint8_t    s_swd_pipe_ack   = SWD_ACK_OK;
static uint32_t   s_swd_blk_buf[SWD_MAX_BLOCK_WORDS];

static inline void IRAM_ATTR swd_delay(void)
{
    uint32_t n = s_swd_delay_nops;
    while (n--)
    {
        __asm__ __volatile__("nop");
    }
}

static inline void IRAM_ATTR swd_clk_lo(void) { GPIO.out_w1tc = SWD_MASK_CLK; }
static inline void IRAM_ATTR swd_clk_hi(void) { GPIO.out_w1ts = SWD_MASK_CLK; }
static inline void IRAM_ATTR swd_dio_lo(void) { GPIO.out_w1tc = SWD_MASK_DIO; }
static inline void IRAM_ATTR swd_dio_hi(void) { GPIO.out_w1ts = SWD_MASK_DIO; }
static inline void IRAM_ATTR swd_dio_out(void) { GPIO.enable_w1ts = SWD_MASK_DIO; }
static inline void IRAM_ATTR swd_dio_in(void)  { GPIO.enable_w1tc = SWD_MASK_DIO; }
static inline uint32_t IRAM_ATTR swd_dio_read(void) { return (GPIO.in >> PIN_SWD_DIO) & 1UL; }

static void swd_pins_release(void)
{
    gpio_reset_pin((gpio_num_t)PIN_SWD_CLK);
    gpio_reset_pin((gpio_num_t)PIN_SWD_DIO);
    gpio_reset_pin((gpio_num_t)PIN_SWD_RST);

    gpio_set_direction((gpio_num_t)PIN_SWD_CLK, GPIO_MODE_INPUT);
    gpio_set_pull_mode((gpio_num_t)PIN_SWD_CLK, GPIO_FLOATING);

    gpio_set_direction((gpio_num_t)PIN_SWD_DIO, GPIO_MODE_INPUT);
    gpio_set_pull_mode((gpio_num_t)PIN_SWD_DIO, GPIO_FLOATING);

    gpio_set_direction((gpio_num_t)PIN_SWD_RST, GPIO_MODE_INPUT);
    gpio_set_pull_mode((gpio_num_t)PIN_SWD_RST, GPIO_FLOATING);
    s_swd_active = false;
}

static void swd_pins_acquire(void)
{
    gpio_config_t cfg = {};
    cfg.pin_bit_mask = (1ULL << PIN_SWD_CLK) | (1ULL << PIN_SWD_DIO);
    cfg.mode         = GPIO_MODE_INPUT_OUTPUT;
    cfg.pull_up_en   = GPIO_PULLUP_ENABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    gpio_config(&cfg);

    swd_clk_lo();
    swd_dio_hi();
    swd_dio_out();

    gpio_set_direction((gpio_num_t)PIN_SWD_RST, GPIO_MODE_INPUT);
    gpio_set_pull_mode((gpio_num_t)PIN_SWD_RST, GPIO_PULLUP_ONLY);
    s_swd_active   = true;
    s_swd_pipe_ack = SWD_ACK_OK;
}

static void swd_set_reset(uint8_t mode)
{
    if (mode == 1U)
    {
        gpio_set_level((gpio_num_t)PIN_SWD_RST, 0);
        gpio_set_direction((gpio_num_t)PIN_SWD_RST, GPIO_MODE_OUTPUT);
        gpio_set_level((gpio_num_t)PIN_SWD_RST, 0);
    }
    else if (mode == 2U)
    {
        gpio_set_level((gpio_num_t)PIN_SWD_RST, 0);
        gpio_set_direction((gpio_num_t)PIN_SWD_RST, GPIO_MODE_OUTPUT);
        gpio_set_level((gpio_num_t)PIN_SWD_RST, 0);
        delay(20);
        gpio_set_direction((gpio_num_t)PIN_SWD_RST, GPIO_MODE_INPUT);
        gpio_set_pull_mode((gpio_num_t)PIN_SWD_RST, GPIO_PULLUP_ONLY);
    }
    else
    {
        gpio_set_direction((gpio_num_t)PIN_SWD_RST, GPIO_MODE_INPUT);
        gpio_set_pull_mode((gpio_num_t)PIN_SWD_RST, GPIO_PULLUP_ONLY);
    }
}

static inline void IRAM_ATTR swd_write_bit(uint32_t bit)
{
    swd_clk_lo();
    if (bit & 1UL) swd_dio_hi(); else swd_dio_lo();
    swd_delay();
    swd_clk_hi();
    swd_delay();
}

static inline uint32_t IRAM_ATTR swd_read_bit(void)
{
    swd_clk_lo();
    swd_delay();
    uint32_t bit = swd_dio_read();
    swd_clk_hi();
    swd_delay();
    return bit;
}

static inline void IRAM_ATTR swd_turnaround(void)
{
    swd_clk_lo();
    swd_delay();
    swd_clk_hi();
    swd_delay();
}

static inline void IRAM_ATTR swd_idle_clocks(uint8_t n)
{
    swd_dio_out();
    swd_dio_lo();
    for (uint8_t i = 0; i < n; i++)
    {
        swd_write_bit(0U);
    }
    swd_clk_lo();
}

static void swd_swj_sequence(uint16_t bit_count, const uint8_t *data)
{
    if (!s_swd_active) swd_pins_acquire();
    swd_dio_out();
    for (uint16_t i = 0; i < bit_count; i++)
    {
        uint8_t b = (data[i >> 3] >> (i & 7U)) & 1U;
        swd_write_bit(b);
    }
    swd_clk_lo();
}

static uint8_t IRAM_ATTR swd_transfer_raw(uint8_t req, uint32_t wdata, uint32_t *rdata, bool add_idle)
{
    bool is_read = ((req & 0x04U) != 0U);

    for (uint16_t retry = 0; retry < SWD_WAIT_RETRIES; retry++)
    {
        swd_dio_out();
        for (uint8_t i = 0; i < 8U; i++)
        {
            swd_write_bit((req >> i) & 1U);
        }

        swd_dio_in();
        swd_turnaround();

        uint8_t ack = 0;
        ack |= (uint8_t)(swd_read_bit() << 0);
        ack |= (uint8_t)(swd_read_bit() << 1);
        ack |= (uint8_t)(swd_read_bit() << 2);

        if (ack == SWD_ACK_OK)
        {
            if (is_read)
            {
                uint32_t val = 0;
                for (uint8_t i = 0; i < 32U; i++)
                {
                    val |= (swd_read_bit() << i);
                }
                uint32_t parity = swd_read_bit();

                swd_turnaround();
                swd_dio_out();
                if (add_idle) swd_idle_clocks(8U); else swd_clk_lo();

                if (rdata) *rdata = val;
                if ((uint32_t)__builtin_parity(val) != parity)
                {
                    return SWD_ACK_PARITY_ERR;
                }
                return SWD_ACK_OK;
            }
            else
            {
                swd_turnaround();
                swd_dio_out();

                for (uint8_t i = 0; i < 32U; i++)
                {
                    swd_write_bit((wdata >> i) & 1UL);
                }
                swd_write_bit((uint32_t)__builtin_parity(wdata));

                if (add_idle) swd_idle_clocks(8U); else swd_clk_lo();
                return SWD_ACK_OK;
            }
        }

        swd_turnaround();
        swd_dio_out();
        swd_clk_lo();

        if (ack == SWD_ACK_WAIT)
        {
            esp_rom_delay_us(2);
            continue;
        }
        return ack;
    }

    return SWD_ACK_WAIT;
}

static bool swd_tcp_read_exact(uint8_t *buf, size_t len, uint32_t timeout_ms = 3000U)
{
    size_t got = 0;
    uint32_t t0 = millis();
    while (got < len)
    {
        if (!s_swd_client || !s_swd_client.connected()) return false;
        int avail = s_swd_client.available();
        if (avail > 0)
        {
            int n = s_swd_client.read(buf + got, len - got);
            if (n > 0)
            {
                got += (size_t)n;
                t0 = millis();
                continue;
            }
        }
        if (millis() - t0 > timeout_ms) return false;
        esp_rom_delay_us(50);
    }
    return true;
}

static bool swd_tcp_write_exact(const uint8_t *buf, size_t len)
{
    size_t sent = 0;
    uint32_t t0 = millis();
    while (sent < len)
    {
        if (!s_swd_client || !s_swd_client.connected()) return false;
        size_t chunk = len - sent;
        if (chunk > 1436U) chunk = 1436U;
        size_t n = s_swd_client.write(buf + sent, chunk);
        if (n > 0)
        {
            sent += n;
            t0 = millis();
        }
        else
        {
            if (millis() - t0 > 2000U) return false;
            esp_rom_delay_us(100);
        }
    }
    return true;
}

static void swd_bridge_init(void)
{
    swd_pins_release();
    s_swd_server.begin();
    s_swd_server.setNoDelay(true);
    Serial.printf("SWD WiFi Bridge v2 ready on TCP %u (RST=GPIO%d CLK=GPIO%d DIO=GPIO%d)\n",
                  SWD_TCP_PORT, PIN_SWD_RST, PIN_SWD_CLK, PIN_SWD_DIO);
}

static bool swd_bridge_is_connected(void)
{
    return (s_swd_client && s_swd_client.connected());
}

static void swd_bridge_poll(void)
{
    if (s_swd_server.hasClient())
    {
        if (s_swd_client) s_swd_client.stop();
        s_swd_client = s_swd_server.available();
        s_swd_client.setNoDelay(true);
        s_swd_pipe_ack = SWD_ACK_OK;
    }

    if (!s_swd_client || !s_swd_client.connected())
    {
        if (s_swd_active)
        {
            swd_pins_release();
        }
        return;
    }

    while (s_swd_client && s_swd_client.connected() && s_swd_client.available() > 0)
    {
        uint8_t cmd = 0;
        if (!swd_tcp_read_exact(&cmd, 1U)) break;

        if (cmd == SWD_CMD_PING)
        {
            const uint8_t rsp[5] = { 0x00, 'S', 'W', 'D', '2' };
            swd_tcp_write_exact(rsp, sizeof(rsp));
        }
        else if (cmd == SWD_CMD_CONNECT)
        {
            swd_pins_acquire();
            uint8_t ok = 0x00;
            swd_tcp_write_exact(&ok, 1U);
        }
        else if (cmd == SWD_CMD_DISCONNECT)
        {
            swd_pins_release();
            uint8_t ok = 0x00;
            swd_tcp_write_exact(&ok, 1U);
        }
        else if (cmd == SWD_CMD_RESET)
        {
            uint8_t mode = 0;
            if (!swd_tcp_read_exact(&mode, 1U)) break;
            swd_set_reset(mode);
            uint8_t ok = 0x00;
            swd_tcp_write_exact(&ok, 1U);
        }
        else if (cmd == SWD_CMD_SET_DELAY)
        {
            uint8_t d = 24;
            if (!swd_tcp_read_exact(&d, 1U)) break;
            s_swd_delay_nops = d;
            uint8_t ok = 0x00;
            swd_tcp_write_exact(&ok, 1U);
        }
        else if (cmd == SWD_CMD_SYNC)
        {
            uint8_t ack = s_swd_pipe_ack;
            s_swd_pipe_ack = SWD_ACK_OK;
            swd_tcp_write_exact(&ack, 1U);
        }
        else if (cmd == SWD_CMD_SWJ_SEQ || cmd == SWD_CMD_SWJ_SEQ_NR)
        {
            uint8_t hdr[2];
            if (!swd_tcp_read_exact(hdr, 2U)) break;
            uint16_t bits = (uint16_t)hdr[0] | ((uint16_t)hdr[1] << 8);
            uint16_t nbytes = (uint16_t)((bits + 7U) >> 3);
            uint8_t seq_buf[64];
            if (nbytes > sizeof(seq_buf) || !swd_tcp_read_exact(seq_buf, nbytes)) break;
            swd_swj_sequence(bits, seq_buf);
            if (cmd == SWD_CMD_SWJ_SEQ)
            {
                uint8_t ok = 0x00;
                swd_tcp_write_exact(&ok, 1U);
            }
        }
        else if (cmd == SWD_CMD_XFER || cmd == SWD_CMD_XFER_WRITE_NR)
        {
            uint8_t req_buf[5];
            if (!swd_tcp_read_exact(req_buf, 5U)) break;
            uint8_t req = req_buf[0];
            uint32_t wval = (uint32_t)req_buf[1]
                          | ((uint32_t)req_buf[2] << 8)
                          | ((uint32_t)req_buf[3] << 16)
                          | ((uint32_t)req_buf[4] << 24);
            uint32_t rval = 0;
            uint8_t ack = swd_transfer_raw(req, wval, &rval, true);
            if (cmd == SWD_CMD_XFER)
            {
                uint8_t rsp[5] = {
                    ack,
                    (uint8_t)(rval & 0xFFU),
                    (uint8_t)((rval >> 8) & 0xFFU),
                    (uint8_t)((rval >> 16) & 0xFFU),
                    (uint8_t)((rval >> 24) & 0xFFU)
                };
                swd_tcp_write_exact(rsp, sizeof(rsp));
            }
            else if (ack != SWD_ACK_OK && s_swd_pipe_ack == SWD_ACK_OK)
            {
                s_swd_pipe_ack = ack;
            }
        }
        else if (cmd == SWD_CMD_READ_AP_BLOCK)
        {
            uint8_t hdr[3];
            if (!swd_tcp_read_exact(hdr, 3U)) break;
            uint8_t req = hdr[0];
            uint16_t cnt = (uint16_t)hdr[1] | ((uint16_t)hdr[2] << 8);
            if (cnt == 0U || cnt > SWD_MAX_BLOCK_WORDS)
            {
                uint8_t rsp[3] = { SWD_ACK_FAULT, 0, 0 };
                swd_tcp_write_exact(rsp, 3U);
                continue;
            }
            uint32_t dummy = 0;
            uint8_t ack = swd_transfer_raw(req, 0U, &dummy, false);
            uint16_t got = 0;
            if (ack == SWD_ACK_OK)
            {
                for (uint16_t i = 0; i + 1U < cnt; i++)
                {
                    ack = swd_transfer_raw(req, 0U, &s_swd_blk_buf[i], false);
                    if (ack != SWD_ACK_OK) break;
                    got++;
                }
                if (ack == SWD_ACK_OK)
                {
                    ack = swd_transfer_raw(SWD_REQ_DP_RDBUFF, 0U, &s_swd_blk_buf[cnt - 1U], true);
                    if (ack == SWD_ACK_OK) got++;
                }
            }
            uint8_t rsp[3] = { ack, (uint8_t)(got & 0xFFU), (uint8_t)(got >> 8) };
            swd_tcp_write_exact(rsp, 3U);
            if (got > 0U)
            {
                swd_tcp_write_exact((const uint8_t *)s_swd_blk_buf, (size_t)got * 4U);
            }
        }
        else if (cmd == SWD_CMD_WRITE_AP_BLOCK || cmd == SWD_CMD_WRITE_AP_BLOCK_NR)
        {
            uint8_t hdr[3];
            if (!swd_tcp_read_exact(hdr, 3U)) break;
            uint8_t req = hdr[0];
            uint16_t cnt = (uint16_t)hdr[1] | ((uint16_t)hdr[2] << 8);
            if (cnt == 0U || cnt > SWD_MAX_BLOCK_WORDS)
            {
                if (cmd == SWD_CMD_WRITE_AP_BLOCK)
                {
                    uint8_t rsp[3] = { SWD_ACK_FAULT, 0, 0 };
                    swd_tcp_write_exact(rsp, 3U);
                }
                else if (s_swd_pipe_ack == SWD_ACK_OK)
                {
                    s_swd_pipe_ack = SWD_ACK_FAULT;
                }
                continue;
            }
            if (!swd_tcp_read_exact((uint8_t *)s_swd_blk_buf, (size_t)cnt * 4U)) break;
            uint8_t ack = SWD_ACK_OK;
            uint16_t done = 0;
            for (uint16_t i = 0; i < cnt; i++)
            {
                ack = swd_transfer_raw(req, s_swd_blk_buf[i], NULL, (i + 1U == cnt));
                if (ack != SWD_ACK_OK) break;
                done++;
            }
            if (cmd == SWD_CMD_WRITE_AP_BLOCK)
            {
                uint8_t rsp[3] = { ack, (uint8_t)(done & 0xFFU), (uint8_t)(done >> 8) };
                swd_tcp_write_exact(rsp, 3U);
            }
            else if (ack != SWD_ACK_OK && s_swd_pipe_ack == SWD_ACK_OK)
            {
                s_swd_pipe_ack = ack;
            }
        }
        else
        {
            s_swd_client.stop();
            break;
        }
    }
}

#endif /* SWD_WIFI_BRIDGE_H */
