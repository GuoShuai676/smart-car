#pragma once

// 调用方持有 s_cmd_mtx。队首在 RT1064 确认处理后才出队。
struct DownlinkQueue {
    WifiRxCmd items[16];
    uint32_t queued_ms[16];
    uint8_t head = 0, count = 0;
    uint16_t seq = 0;

    void push(WifiRxCmd cmd, uint32_t now) {
        bool stop = (cmd.cmd_type == WIFI_CMD_RUN_STATE && cmd.value == 0) ||
                    (cmd.cmd_type == WIFI_CMD_SET_PARAM &&
                     (cmd.param_id == 20 || cmd.param_id == 25) && cmd.value == 0);
        if (stop || count == 16) {
            head = count = 0;
            cmd.cmd_type = WIFI_CMD_RUN_STATE;
            cmd.param_id = 0;
            cmd.value = 0;
        }
        // 上行保留字节用于确认，0 保留给尚未确认的状态。
        do { ++seq; } while ((uint8_t)seq == 0);
        cmd.seq = seq;
        cmd.checksum = sum_bytes((const uint8_t *)&cmd, WIFI_HEADER_BYTES - 2U);
        uint8_t tail = (head + count) % 16;
        items[tail] = cmd;
        queued_ms[tail] = now;
        ++count;
    }

    WifiRxCmd front(uint32_t now) {
        if (!count) return WifiRxCmd{};
        WifiRxCmd cmd = items[head];
        if (now - queued_ms[head] >= 350U &&
            !(cmd.cmd_type == WIFI_CMD_RUN_STATE && cmd.value == 0)) {
            // 链路恢复后禁止重放过期的速度、解锁或心跳。
            cmd.cmd_type = WIFI_CMD_RUN_STATE;
            cmd.value = 0;
            push(cmd, now);
        }
        return items[head];
    }

    void acknowledge(uint16_t sent, uint8_t ack) {
        if (count && items[head].seq == sent && ack == (uint8_t)sent) {
            head = (head + 1) % 16;
            --count;
        }
    }
};
