/*******************************************************************************
 * ESP32-S3-Zero 双向 WiFi-SPI 固件（SPI2 DMA 从机 + UDP VOFA+ JustFloat + 无线调参）
 *
 * 硬件接线（双方 3.3V 信号直连，共地）：
 *   RT1064 D12 (SPI1_SCK)   --->  ESP32 GPIO9  (SCK)
 *   RT1064 D13 (软件 CS)    --->  ESP32 GPIO10 (CS)
 *   RT1064 D14 (SPI1_MOSI)  --->  ESP32 GPIO11 (MOSI)
 *   RT1064 D15 (SPI1_MISO)  <---  ESP32 GPIO12 (MISO)
 *   RT1064 B17 (READY 输入) <---  ESP32 GPIO7  (READY)
 *   RT1064 GND              ----  ESP32 GND
 *
 * 板载 WS2812 状态灯（GPIO21）：
 *   红灯：启动中 / 初始化失败
 *   黄灯：热点已开启，等待 RT1064 的 SPI 数据
 *   蓝灯：SPI 有数据进来，但校验失败
 *   绿灯：SPI 正常收帧（广播模式）
 *   青灯：SPI 正常收帧 + 电脑 VOFA+ 已联通单播
 ******************************************************************************/

#include <WiFi.h>
#include <string.h>
#include <stdio.h>
#include "swd_wifi_bridge.h"

#include "driver/spi_slave.h"
#include "driver/gpio.h"
#include "esp_heap_caps.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

/* ------------------------------ 基础配置 ------------------------------ */
#define STA_SSID                "OnePlus 13T 57A4"  /* 你的 2.4GHz 手机热点名 */
#define STA_PASS                "gs060724"  /* 请填入手机热点密码 */
#define TCP_PORT                8080                /* VOFA+ 专用端口（图传+波形+调参） */
#define TELEM_TCP_PORT          8081                /* 独立遥测端口（CSV 波形，不抢 VOFA+ 连接） */
#define TCP_CHUNK_BYTES         1436U               /* 单个 TCP MSS，避免撑爆 5744B 发送缓冲导致错位 */
#define TCP_IMG_MIN_PERIOD_MS   40U                 /* 图传上限 25 FPS */

#define PIN_SCK                 9
#define PIN_CS                  10
#define PIN_MOSI                11
#define PIN_MISO                12
#define PIN_READY               7
#define PIN_RGB                 21

/* ------------------------------ 双向协议（与 RT1064 wifi_link.h 一致） ------------------------------ */
#define WIFI_PROTO_VERSION      1U
#define WIFI_TX_MAGIC0          0xA5U
#define WIFI_TX_MAGIC1          0x5AU
#define WIFI_RX_MAGIC0          0x5AU
#define WIFI_RX_MAGIC1          0xA5U

#define WIFI_PKT_WAVE_ONLY      1U
#define WIFI_PKT_IMAGE_WAVE     2U

#define WIFI_IMG_W              188U
#define WIFI_IMG_H              120U
#define WIFI_IMG_BYTES          (WIFI_IMG_W * WIFI_IMG_H)
#define WIFI_WAVE_MAX_CH        12U
#define WIFI_HEADER_BYTES       64U
#define WIFI_FRAME_MAX_BYTES    (WIFI_HEADER_BYTES + WIFI_IMG_BYTES)

#define WIFI_CMD_NONE           0U
#define WIFI_CMD_SET_PARAM      1U
#define WIFI_CMD_SAVE_FLASH     2U
#define WIFI_CMD_RUN_STATE      3U
#define WIFI_CMD_ESP_INFO       4U
#define WIFI_CMD_VIS_MODE       5U

#define VOFA_IMG_FORMAT_GRAY8   24

typedef struct __attribute__((packed))
{
    uint8_t  magic[2];
    uint8_t  version;
    uint8_t  pkt_type;
    uint16_t img_w;
    uint16_t img_h;
    uint16_t frame_seq;
    uint8_t  wave_count;
    uint8_t  ack_seq;
    uint16_t timestamp_ms;
    uint16_t header_sum;
    float    waves[WIFI_WAVE_MAX_CH];
} WifiTxHeader;

typedef struct __attribute__((packed))
{
    uint8_t  magic[2];
    uint8_t  version;
    uint8_t  cmd_type;
    uint16_t seq;
    uint16_t param_id;
    float    value;
    uint8_t  extra[50];
    uint16_t checksum;
} WifiRxCmd;

/* ------------------------------ 全局状态 ------------------------------ */
static WiFiServer        s_server(TCP_PORT);
static WiFiClient        s_client;
static WiFiServer        s_telem_server(TELEM_TCP_PORT);
static WiFiClient        s_telem_client;
static bool              s_pc_locked     = false;
static uint32_t          s_last_img_ms   = 0;

static uint8_t          *s_spi_rx_buf = NULL;
static uint8_t          *s_spi_tx_buf = NULL;

static SemaphoreHandle_t s_data_mtx = NULL;
static SemaphoreHandle_t s_cmd_mtx  = NULL;

static bool              s_wave_pending = false;
static float             s_wave_buf[WIFI_WAVE_MAX_CH];
static uint8_t           s_wave_count   = 0;

static bool              s_img_pending  = false;
static uint8_t           s_img_buf[2][WIFI_IMG_BYTES];  /* 图像双缓冲：SPI 写一槽、UDP 发另一槽 */
static int8_t            s_img_ready_idx   = -1;
static int8_t            s_img_sending_idx = -1;
static uint16_t          s_img_w        = WIFI_IMG_W;
static uint16_t          s_img_h        = WIFI_IMG_H;



static volatile uint32_t s_stat_rx_ok     = 0;
static volatile uint32_t s_stat_rx_bad    = 0;
static volatile uint32_t s_stat_wave_sent = 0;
static volatile uint32_t s_stat_img_sent  = 0;

/* ------------------------------ 辅助函数 ------------------------------ */
static void set_led(uint8_t r, uint8_t g, uint8_t b)
{
    rgbLedWrite(PIN_RGB, r, g, b);
}

static uint16_t sum_bytes(const uint8_t *data, size_t len)
{
    uint16_t sum = 0;
    for (size_t i = 0; i < len; i++)
    {
        sum = (uint16_t)(sum + data[i]);
    }
    return sum;
}

static uint16_t calc_tx_header_sum(const WifiTxHeader *hdr)
{
    const uint8_t *raw = (const uint8_t *)hdr;
    uint16_t sum = sum_bytes(raw, 14U);
    sum = (uint16_t)(sum + sum_bytes(raw + 16U, WIFI_HEADER_BYTES - 16U));
    return sum;
}

static void IRAM_ATTR spi_post_setup_cb(spi_slave_transaction_t *trans)
{
    (void)trans;
    gpio_set_level((gpio_num_t)PIN_READY, 1);
}

static void IRAM_ATTR spi_post_trans_cb(spi_slave_transaction_t *trans)
{
    (void)trans;
    gpio_set_level((gpio_num_t)PIN_READY, 0);
}

/* ------------------------------ SPI-DMA 从机任务（Core 1） ------------------------------ */
#include "downlink_queue.h"
static DownlinkQueue s_downlink;

static void spi_slave_task(void *arg)
{
    (void)arg;
    spi_slave_transaction_t t;

    for (;;)
    {
        xSemaphoreTake(s_cmd_mtx, portMAX_DELAY);
        WifiRxCmd sent = s_downlink.front(millis());
        memcpy(s_spi_tx_buf, &sent, sizeof(sent));
        xSemaphoreGive(s_cmd_mtx);

        memset(&t, 0, sizeof(t));
        t.length    = WIFI_FRAME_MAX_BYTES * 8U;
        t.tx_buffer = s_spi_tx_buf;
        t.rx_buffer = s_spi_rx_buf;

        if (spi_slave_transmit(SPI2_HOST, &t, portMAX_DELAY) != ESP_OK)
        {
            continue;
        }

        size_t rx_bytes = t.trans_len / 8U;
        if (rx_bytes < WIFI_HEADER_BYTES)
        {
            s_stat_rx_bad++;
            continue;
        }

        WifiTxHeader hdr;
        memcpy(&hdr, s_spi_rx_buf, sizeof(WifiTxHeader));
        if (hdr.magic[0] != WIFI_TX_MAGIC0 ||
            hdr.magic[1] != WIFI_TX_MAGIC1 ||
            hdr.version  != WIFI_PROTO_VERSION ||
            calc_tx_header_sum(&hdr) != hdr.header_sum)
        {
            s_stat_rx_bad++;
            continue;
        }

        s_stat_rx_ok++;
        xSemaphoreTake(s_cmd_mtx, portMAX_DELAY);
        s_downlink.acknowledge(sent.seq, hdr.ack_seq);
        xSemaphoreGive(s_cmd_mtx);

        xSemaphoreTake(s_data_mtx, portMAX_DELAY);
        if (hdr.wave_count > 0 && hdr.wave_count <= WIFI_WAVE_MAX_CH)
        {
            s_wave_count = hdr.wave_count;
            memcpy(s_wave_buf, hdr.waves, (size_t)s_wave_count * sizeof(float));
            s_wave_pending = true;
        }
        if (hdr.pkt_type == WIFI_PKT_IMAGE_WAVE &&
            hdr.img_w == WIFI_IMG_W &&
            hdr.img_h == WIFI_IMG_H &&
            rx_bytes >= WIFI_FRAME_MAX_BYTES)
        {
            /* 选择当前未被 UDP 发送占用的缓冲槽写入（双缓冲零阻塞） */
            int8_t wr_idx = (s_img_sending_idx == 0) ? 1 : 0;
            xSemaphoreGive(s_data_mtx);

            memcpy(s_img_buf[wr_idx], s_spi_rx_buf + WIFI_HEADER_BYTES, WIFI_IMG_BYTES);

            xSemaphoreTake(s_data_mtx, portMAX_DELAY);
            s_img_w         = hdr.img_w;
            s_img_h         = hdr.img_h;
            s_img_ready_idx = wr_idx;
            s_img_pending   = true;
        }
        xSemaphoreGive(s_data_mtx);
    }
}

/* ------------------------------ TCP -> VOFA+ 直连 JustFloat（1436B 分块，零错位零闪屏） ------------------------------ */
static bool tcp_write_all(const uint8_t *buf, size_t len)
{
    size_t sent = 0;
    uint32_t t0 = millis();
    while (sent < len)
    {
        if (!s_client || !s_client.connected()) return false;
        size_t chunk = len - sent;
        if (chunk > TCP_CHUNK_BYTES) chunk = TCP_CHUNK_BYTES;
        size_t n = s_client.write(buf + sent, chunk);
        if (n > 0)
        {
            sent += n;
            t0 = millis();
        }
        else
        {
            if (millis() - t0 > 500U)
            {
                s_client.stop();
                return false;
            }
            delay(1);
        }
    }
    return true;
}

static void send_telem_csv_tcp(const float *waves, uint8_t count)
{
    if (s_telem_server.hasClient())
    {
        if (s_telem_client) s_telem_client.stop();
        s_telem_client = s_telem_server.available();
        s_telem_client.setNoDelay(true);
    }
    if (!s_telem_client || !s_telem_client.connected() || count == 0) return;

    char line[160];
    int pos = snprintf(line, sizeof(line), "%lu", (unsigned long)millis());
    for (uint8_t i = 0; i < count && pos < (int)sizeof(line) - 16; i++)
    {
        pos += snprintf(line + pos, sizeof(line) - (size_t)pos, ",%.3f", waves[i]);
    }
    if (pos < (int)sizeof(line) - 2)
    {
        line[pos++] = '\n';
        s_telem_client.write((const uint8_t *)line, (size_t)pos);
    }
}

static void send_vofa_wave_tcp(const float *waves, uint8_t count)
{
    static const uint8_t tail[4] = {0x00, 0x00, 0x80, 0x7F};
    uint8_t pkt[WIFI_WAVE_MAX_CH * 4U + 4U];
    size_t data_len = (size_t)count * sizeof(float);

    memcpy(pkt, waves, data_len);
    memcpy(pkt + data_len, tail, 4U);

    if (tcp_write_all(pkt, data_len + 4U))
    {
        s_stat_wave_sent++;
    }
}

static void send_vofa_image_tcp(const uint8_t *img, uint16_t w, uint16_t h)
{
    uint32_t img_size = (uint32_t)w * (uint32_t)h;
    int32_t pre_frame[7] = {
        0,
        (int32_t)img_size,
        (int32_t)w,
        (int32_t)h,
        VOFA_IMG_FORMAT_GRAY8,
        (int32_t)0x7F800000U,
        (int32_t)0x7F800000U
    };

    if (tcp_write_all((const uint8_t *)pre_frame, sizeof(pre_frame)) &&
        tcp_write_all(img, img_size))
    {
        s_stat_img_sent++;
    }
}

/* ------------------------------ VOFA+ 无线调参接收 ------------------------------ */
static void update_downlink_cmd(uint8_t cmd_type, uint16_t param_id, float value)
{
    WifiRxCmd cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.magic[0] = WIFI_RX_MAGIC0;
    cmd.magic[1] = WIFI_RX_MAGIC1;
    cmd.version  = WIFI_PROTO_VERSION;
    cmd.cmd_type = cmd_type;
    cmd.param_id = param_id;
    cmd.value    = value;

    xSemaphoreTake(s_cmd_mtx, portMAX_DELAY);
    s_downlink.push(cmd, millis());
    xSemaphoreGive(s_cmd_mtx);
}

static void poll_tcp_commands(void)
{
    static char buf[128];
    static size_t n = 0;
    static bool discard = false;
    if (s_server.hasClient())
    {
        if (s_pc_locked) update_downlink_cmd(WIFI_CMD_RUN_STATE, 0U, 0.0f);
        n = 0;
        discard = false;
        if (s_client) s_client.stop();
        s_client = s_server.available();
        s_client.setNoDelay(true);
    }

    bool connected = (s_client && s_client.connected());
    if (s_pc_locked && !connected) update_downlink_cmd(WIFI_CMD_RUN_STATE, 0U, 0.0f);
    s_pc_locked = connected;
    if (!s_pc_locked) return;

    while (s_client.available() > 0)
    {
        int c = s_client.read();
        if (c < 0) break;
        if (c != '\n')
        {
            if (n < sizeof(buf) - 1 && c != 0) buf[n++] = (char)c;
            else discard = true;
            continue;
        }
        buf[n] = 0;
        n = 0;
        if (discard) { discard = false; continue; }

        char *p = buf;
        while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;

        unsigned int pid = 0;
        float val = 0.0f;
        if (strncmp(p, "GRAY", 4) == 0 || strncmp(p, "gray", 4) == 0)
        {
            update_downlink_cmd(WIFI_CMD_VIS_MODE, 0U, 1.0f);
        }
        else if (strncmp(p, "BIN", 3) == 0 || strncmp(p, "bin", 3) == 0)
        {
            update_downlink_cmd(WIFI_CMD_VIS_MODE, 0U, 0.0f);
        }
        else if (strncmp(p, "IPM", 3) == 0 || strncmp(p, "ipm", 3) == 0)
        {
            update_downlink_cmd(WIFI_CMD_VIS_MODE, 0U, 2.0f);
        }
        else if (sscanf(p, "EXP %f", &val) == 1 || sscanf(p, "exp %f", &val) == 1)
        {
            update_downlink_cmd(WIFI_CMD_SET_PARAM, 1U, val);
        }
        else if (sscanf(p, "KP2 %f", &val) == 1 || sscanf(p, "kp2 %f", &val) == 1)
        {
            update_downlink_cmd(WIFI_CMD_SET_PARAM, 13U, val);
        }
        else if (sscanf(p, "KP %f", &val) == 1 || sscanf(p, "kp %f", &val) == 1)
        {
            update_downlink_cmd(WIFI_CMD_SET_PARAM, 10U, val);
        }
        else if (sscanf(p, "KD %f", &val) == 1 || sscanf(p, "kd %f", &val) == 1)
        {
            update_downlink_cmd(WIFI_CMD_SET_PARAM, 11U, val);
        }
        else if (sscanf(p, "LOOK %f", &val) == 1 || sscanf(p, "look %f", &val) == 1)
        {
            update_downlink_cmd(WIFI_CMD_SET_PARAM, 12U, val);
        }
        else if (sscanf(p, "P %u %f", &pid, &val) == 2 ||
            sscanf(p, "p %u %f", &pid, &val) == 2 ||
            sscanf(p, "P%u=%f", &pid, &val) == 2 ||
            sscanf(p, "p%u=%f", &pid, &val) == 2)
        {
            update_downlink_cmd(WIFI_CMD_SET_PARAM, (uint16_t)pid, val);
        }
        else if (strncmp(p, "SAVE", 4) == 0 || strncmp(p, "save", 4) == 0)
        {
            update_downlink_cmd(WIFI_CMD_SAVE_FLASH, 0U, 0.0f);
        }
        else if (strncmp(p, "STOP", 4) == 0 || strncmp(p, "stop", 4) == 0)
        {
            update_downlink_cmd(WIFI_CMD_RUN_STATE, 0U, 0.0f);
        }
        else if (sscanf(p, "RUN %u", &pid) == 1 || sscanf(p, "run %u", &pid) == 1)
        {
            update_downlink_cmd(WIFI_CMD_RUN_STATE, 0U, (pid != 0U) ? 1.0f : 0.0f);
        }
    }
}

/* ------------------------------ 初始化与主循环 ------------------------------ */
void setup()
{
    Serial.begin(115200);
    set_led(32, 0, 0); /* 红灯：启动初始化中 */
    delay(200);

    gpio_config_t io_conf = {};
    io_conf.pin_bit_mask = (1ULL << PIN_READY);
    io_conf.mode         = GPIO_MODE_OUTPUT;
    gpio_config(&io_conf);
    gpio_set_level((gpio_num_t)PIN_READY, 0);

    s_data_mtx = xSemaphoreCreateMutex();
    s_cmd_mtx  = xSemaphoreCreateMutex();

    s_spi_rx_buf = (uint8_t *)heap_caps_calloc(1, WIFI_FRAME_MAX_BYTES, MALLOC_CAP_DMA);
    s_spi_tx_buf = (uint8_t *)heap_caps_calloc(1, WIFI_FRAME_MAX_BYTES, MALLOC_CAP_DMA);
    if (!s_spi_rx_buf || !s_spi_tx_buf)
    {
        Serial.println("DMA alloc failed");
        set_led(48, 0, 0);
        for (;;) delay(1000);
    }

    spi_bus_config_t buscfg = {};
    buscfg.mosi_io_num     = PIN_MOSI;
    buscfg.miso_io_num     = PIN_MISO;
    buscfg.sclk_io_num     = PIN_SCK;
    buscfg.quadwp_io_num   = -1;
    buscfg.quadhd_io_num   = -1;
    buscfg.max_transfer_sz = WIFI_FRAME_MAX_BYTES;

    spi_slave_interface_config_t slvcfg = {};
    slvcfg.mode          = 0;
    slvcfg.spics_io_num  = PIN_CS;
    slvcfg.queue_size    = 1;
    slvcfg.post_setup_cb = spi_post_setup_cb;
    slvcfg.post_trans_cb = spi_post_trans_cb;

    gpio_set_pull_mode((gpio_num_t)PIN_CS, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode((gpio_num_t)PIN_SCK, GPIO_PULLDOWN_ONLY);

    if (spi_slave_initialize(SPI2_HOST, &buscfg, &slvcfg, SPI_DMA_CH_AUTO) != ESP_OK)
    {
        Serial.println("spi_slave_initialize failed");
        set_led(48, 0, 0);
        for (;;) delay(1000);
    }

    WiFi.mode(WIFI_STA);
    WiFi.setTxPower(WIFI_POWER_8_5dBm);
    WiFi.setSleep(false);
    WiFi.begin(STA_SSID, STA_PASS);
    set_led(28, 0, 28); /* 紫灯：正在连接手机热点 */

    Serial.printf("Connecting to %s", STA_SSID);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED)
    {
        delay(300);
        Serial.print(".");
        if (millis() - t0 > 20000U)
        {
            Serial.println("\nWiFi connect timeout! Check STA_PASS.");
            set_led(48, 0, 0); /* 红灯：连接热点失败 */
            for (;;) delay(1000);
        }
    }
    Serial.println();

    WiFi.setSleep(false);
    esp_wifi_set_ps(WIFI_PS_NONE); /* 强制底层彻底关闭 WiFi 休眠 */
    s_server.begin();
    s_server.setNoDelay(true);
    s_telem_server.begin();
    s_telem_server.setNoDelay(true);
    swd_bridge_init();

    /* 把 ESP32 的 IPv4 通过 MISO 下发给 RT1064 显示在屏幕上 */
    {
        IPAddress my_ip = WiFi.localIP();
        WifiRxCmd info;
        memset(&info, 0, sizeof(info));
        info.magic[0] = WIFI_RX_MAGIC0;
        info.magic[1] = WIFI_RX_MAGIC1;
        info.version  = WIFI_PROTO_VERSION;
        info.cmd_type = WIFI_CMD_ESP_INFO;
        info.extra[0] = my_ip[0];
        info.extra[1] = my_ip[1];
        info.extra[2] = my_ip[2];
        info.extra[3] = my_ip[3];
        xSemaphoreTake(s_cmd_mtx, portMAX_DELAY);
        s_downlink.push(info, millis());
        xSemaphoreGive(s_cmd_mtx);
    }

    Serial.printf("WiFi connected! ESP IP=%s TCP=%u\n",
                  WiFi.localIP().toString().c_str(), TCP_PORT);
    set_led(32, 24, 0); /* 黄灯：热点已连上，等待 SPI */

    xTaskCreatePinnedToCore(spi_slave_task, "spi_rx", 4096, NULL, 5, NULL, 1);
}

void loop()
{
    static uint32_t last_stat_ms = 0;
    static uint32_t prev_ok      = 0;
    static uint32_t prev_bad     = 0;
    static float    wave_local[WIFI_WAVE_MAX_CH];

    swd_bridge_poll();
    if (swd_bridge_is_connected())
    {
        /* 烧录期间跳过图传与 delay(1)，全速处理 SWD 流水线包 */
        return;
    }
    poll_tcp_commands();

    bool send_wave = false;
    int8_t send_img_idx = -1;
    uint8_t w_cnt  = 0;
    uint16_t iw = WIFI_IMG_W, ih = WIFI_IMG_H;
    uint32_t now_loop = millis();

    xSemaphoreTake(s_data_mtx, portMAX_DELAY);
    if (s_wave_pending)
    {
        w_cnt = s_wave_count;
        memcpy(wave_local, s_wave_buf, (size_t)w_cnt * sizeof(float));
        s_wave_pending = false;
        send_wave = true;
    }
    if (s_img_pending && s_img_ready_idx >= 0 && (now_loop - s_last_img_ms >= TCP_IMG_MIN_PERIOD_MS))
    {
        iw = s_img_w;
        ih = s_img_h;
        send_img_idx      = s_img_ready_idx;
        s_img_sending_idx = send_img_idx;
        s_img_pending     = false;
        s_last_img_ms     = now_loop;
    }
    xSemaphoreGive(s_data_mtx);

    /* 同步把波形以 CSV 行推到独立 8081 遥测口，不影响 VOFA+ 8080 */
    if (send_wave)
    {
        send_telem_csv_tcp(wave_local, w_cnt);
    }

    /* 双缓冲直发零拷贝，发送期间 SPI 可继续写另一槽 */
    if (send_img_idx >= 0 && s_pc_locked)
    {
        send_vofa_image_tcp(s_img_buf[send_img_idx], iw, ih);
        xSemaphoreTake(s_data_mtx, portMAX_DELAY);
        s_img_sending_idx = -1;
        xSemaphoreGive(s_data_mtx);
    }
    else
    {
        if (send_img_idx >= 0)
        {
            xSemaphoreTake(s_data_mtx, portMAX_DELAY);
            s_img_sending_idx = -1;
            xSemaphoreGive(s_data_mtx);
        }
        if (send_wave && s_pc_locked)
        {
            send_vofa_wave_tcp(wave_local, w_cnt);
        }
    }

    uint32_t now = millis();
    if (now - last_stat_ms >= 1000U)
    {
        uint32_t ok_now  = s_stat_rx_ok;
        uint32_t bad_now = s_stat_rx_bad;
        last_stat_ms = now;

        if (ok_now > prev_ok)
        {
            if (s_pc_locked) set_led(0, 28, 28);    /* 青灯：SPI + VOFA+ 全通 */
            else             set_led(0, 32, 0);     /* 绿灯：SPI 正常收帧 */
        }
        else if (bad_now > prev_bad)
        {
            set_led(0, 0, 36);                      /* 蓝灯：SPI 校验失败 */
        }
        else
        {
            set_led(32, 24, 0);                     /* 黄灯：热点就绪，无 SPI 数据 */
        }
        prev_ok  = ok_now;
        prev_bad = bad_now;

        Serial.printf("SPI ok=%lu bad=%lu | TCP wave=%lu img=%lu | %s\n",
                      (unsigned long)ok_now,
                      (unsigned long)bad_now,
                      (unsigned long)s_stat_wave_sent,
                      (unsigned long)s_stat_img_sent,
                      s_pc_locked ? "VOFA connected" : "wait VOFA");
    }

    if (!send_wave && send_img_idx < 0)
    {
        delay(1);
    }
}
