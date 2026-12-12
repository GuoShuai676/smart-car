#include "main.h"
#include "wifi_link.h"
#include "vision.h"
#include "control.h"
#include "zf_device_imu660rb.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* 灰度图像工作数组：放在高速 DTCM 并 64 字节对齐，与 CSI DMA 双缓冲隔离 */
AT_DTCM_SECTION_ALIGN(uint8 gray_image[IMG_H][IMG_W], 64);
volatile uint32 camera_frame_seq = 0;
static uint8    s_imu_ready      = 0U;
static float    s_gyro_z_bias    = 0.0f;
static float    s_imu_yaw_deg    = 0.0f;

/* 从逐飞 MT9V03X 的 CSI DMA 双缓冲安全取出完整一帧灰度图 */
static uint8 Camera_FetchGrayImage(void)
{
    uint8 (*src)[MT9V03X_W];
    uint32 primask;

    if (!mt9v03x_finish_flag)
    {
        return 0;
    }

    primask = interrupt_global_disable();
    src = mt9v03x_image;
    mt9v03x_finish_flag = 0;
    interrupt_global_enable(primask);

    memcpy(gray_image, src, sizeof(gray_image));

    /* 若拷贝期间 CSI 已切到下一帧，说明该帧可能撞上 DMA 覆写，直接丢弃不刷屏 */
    if (mt9v03x_finish_flag || mt9v03x_image != src)
    {
        return 0;
    }

    camera_frame_seq++;
    return 1;
}

/* ============================================================================
 * 纯裸机工程骨架（所有视觉、转向、速度、无线调参算法已全部归零）
 * ============================================================================ */

static void Hardware_Init(void)
{
    /* 1. 片内 Flash 与 1.8 寸 TFT180 屏幕（SPI3: B0/B1/B2/B3/C18/C19） */
    flash_init();
    tft180_init();
    tft180_show_string(0, 0, "mt9v03x init...");

    /* 2. 总钻风摄像头 MT9V03X（188x120） */
    while (mt9v03x_init())
    {
        tft180_show_string(0, 16, "mt9v03x reinit.");
        system_delay_ms(500);
    }
    tft180_clear();

    /* 3. 左右正交编码器（C0/C1, C2/C24） */
    encoder_quad_init(ENCODER_1, ENCODER_1_A, ENCODER_1_B);
    encoder_quad_init(ENCODER_2, ENCODER_2_A, ENCODER_2_B);

    /* 4. 左右电机 PWM + DIR（C6/C7, C8/C9），初始占空比 0 */
    pwm_init(MOTOR1_PWM, MOTOR_PWM_FREQ, 0);
    gpio_init(MOTOR1_DIR, GPO, MOTOR1_FORWARD_DIR_LEVEL, GPO_PUSH_PULL);
    pwm_init(MOTOR2_PWM, MOTOR_PWM_FREQ, 0);
    gpio_init(MOTOR2_DIR, GPO, MOTOR2_FORWARD_DIR_LEVEL, GPO_PUSH_PULL);

    /* 5. 转向舵机（C30），开机回实测中值 */
    pwm_init(SERVO_MOTOR_PWM, SERVO_MOTOR_FREQ, SERVO_MOTOR_DUTY(SERVO_CENTER));

    /* 6. IMU660RB 六轴陀螺仪（默认 SPI_4: C20~C23，上电等 250ms 稳态后再采 400ms 校 Z 轴零偏） */
    if (imu660rb_init() == 0U)
    {
        float sum_gz = 0.0f;
        uint16 k;
        system_delay_ms(250);
        for (k = 0U; k < 200U; k++)
        {
            imu660rb_get_gyro();
            sum_gz += imu660rb_gyro_transition(imu660rb_gyro_z);
            system_delay_ms(2);
        }
        s_gyro_z_bias = sum_gz * 0.005f;
        s_imu_yaw_deg = 0.0f;
        s_imu_ready   = 1U;
    }

    /* 7. ESP32-S3-Zero 双向 SPI 接口、基础视觉、舵机 PD 与电机速度环初始化 */
    WifiLink_Init();
    Vision_Init();
    Steer_Init();
    Motor_Init();

    /* 8. 中断优先级与周期控制定时器（5 ms） */
    interrupt_set_priority(PIT_IRQn, 4);
    interrupt_set_priority(CSI_IRQn, 6);
    pit_us_init(CONTROL_PIT_CH, CONTROL_PIT_PERIOD_US);
}

int main(void)
{
    uint32 now_ms = 0U;
    float waves[12] = {0.0f};
    WifiRxCmd rx_cmd;
    char ip_str[16] = "IP:wait...";

    clock_init(SYSTEM_CLOCK_600M);
    debug_init();
    system_delay_ms(300);

    Hardware_Init();
    interrupt_global_enable(0);

    while (1)
    {
        /* 新一帧摄像头灰度图由 CSI DMA 采集完成并拷贝到 gray_image */
        if (Camera_FetchGrayImage())
        {
            float aim_x, aim_y;
            Vision_Process(gray_image);

            /* 动态预瞄：以 LOOK 为低速/环内基准，随车速平滑拉远（直道高速稳前瞻，急弯/环内收近不切内界） */
            {
                static float s_dyn_look = (float)STEER_LOOKAHEAD_ROW_DEF;
                float base_look = (float)steer_pd.lookahead_row;
                float tgt_look  = base_look;
                if (vision_status.ring_state < VISION_RING_ENTER ||
                    vision_status.ring_state > VISION_RING_EXIT)
                {
                    float v_avg = 0.5f * (motor_ctrl.speed_l_mps + motor_ctrl.speed_r_mps);
                    if (v_avg > 1.0f)
                    {
                        tgt_look = base_look + 12.0f * (v_avg - 1.0f);
                        if (tgt_look > base_look + 26.0f) tgt_look = base_look + 26.0f;
                    }
                }
                s_dyn_look += 0.25f * (tgt_look - s_dyn_look);

                if (Vision_GetIpmAimPoint((float)IMG_W * 0.5f,
                                          (float)IMG_H + STEER_ORIGIN_Y_OFFSET,
                                          s_dyn_look,
                                          &aim_x, &aim_y))
                {
                    Steer_UpdatePurePursuit(aim_x, aim_y);
                }
            }

            /* 每 2 帧用 DMA 发 1 次二值化+中线叠加图与 10 路环岛诊断波形给 ESP32（约 30 FPS） */
            if ((camera_frame_seq & 1U) == 0U)
            {
                waves[0] = steer_pd.angle_error_deg;
                waves[1] = steer_pd.output_cmd;
                waves[2] = (float)vision_status.ring_state;
                waves[3] = vision_status.ring_dist_cm;
                waves[4] = s_imu_ready
                               ? ((vision_status.ring_state >= VISION_RING_ENTER &&
                                   vision_status.ring_state <= VISION_RING_EXIT)
                                      ? vision_status.ring_yaw_deg
                                      : s_imu_yaw_deg)
                               : -999.0f;
                waves[5] = (float)vision_status.left_L_idx;
                waves[6] = (float)vision_status.right_L_idx;
                waves[7] = (float)(vision_status.left_straight * 10U + vision_status.right_straight);
                waves[8] = (float)vision_left_res_num;
                waves[9] = (float)vision_right_res_num;
                waves[10] = motor_ctrl.speed_l_mps;
                waves[11] = motor_ctrl.speed_r_mps;
                WifiLink_SendImageAndWaveDMA(vision_vis[0], waves, 12U, now_ms);
            }

            /* 每 4 帧刷新一次 TFT180 屏幕（约 15 FPS） */
            if ((camera_frame_seq & 3U) == 0U)
            {
                int16 r;
                tft180_displayimage03x(vision_vis[0], 125, 80);
                for (r = vision_status.offline; r < IMG_H; r++)
                {
                    uint16 dy = (uint16)((uint32)r * 80U / (uint32)IMG_H);
                    uint16 lx = (uint16)((uint32)vision_rows[r].left_border  * 125U / (uint32)IMG_W);
                    uint16 rx = (uint16)((uint32)vision_rows[r].right_border * 125U / (uint32)IMG_W);
                    uint16 mx = (uint16)((uint32)vision_rows[r].center       * 125U / (uint32)IMG_W);
                    tft180_draw_point(lx, dy, RGB565_RED);      /* 左边界：红 */
                    tft180_draw_point(rx, dy, RGB565_GREEN);    /* 右边界：绿 */
                    tft180_draw_point(mx, dy, RGB565_BLUE);     /* 中线：蓝 */
                }
                tft180_show_string(0, 88, "TH:");
                tft180_show_uint(24, 88, vision_status.threshold, 3);
                tft180_show_string(64, 88, "E:");
                tft180_show_int(80, 88, (int32)vision_status.mid_error, 4);
                tft180_show_string(0, 104, "F:");
                tft180_show_uint(16, 104, camera_frame_seq, 6);
                tft180_show_string(0, 120, ip_str);
            }
        }

        /* 周期控制节拍到达（5 ms） */
        if (pit_control_flag)
        {
            float odom_step_cm = 0.5f * (float)(encoder_left + encoder_right) / ENCODER_COUNTS_PER_CM;
            pit_control_flag = 0;
            now_ms += (CONTROL_PIT_PERIOD_US / 1000U);
            Vision_AddOdomCm(odom_step_cm);
            Motor_Update(encoder_left, encoder_right, steer_pd.angle_error_deg);

            if (s_imu_ready)
            {
                float gz_dps;
                imu660rb_get_gyro();
                gz_dps = imu660rb_gyro_transition(imu660rb_gyro_z) - s_gyro_z_bias;
                if (fabsf(gz_dps) < 0.8f) gz_dps = 0.0f;
                s_imu_yaw_deg += gz_dps * 0.005f;
                Vision_AddGyroYawDeg(gz_dps * 0.005f);
            }

            waves[0] = steer_pd.angle_error_deg;
            waves[1] = steer_pd.output_cmd;
            waves[2] = (float)vision_status.ring_state;
            waves[3] = vision_status.ring_dist_cm;
            waves[4] = s_imu_ready
                           ? ((vision_status.ring_state >= VISION_RING_ENTER &&
                               vision_status.ring_state <= VISION_RING_EXIT)
                                  ? vision_status.ring_yaw_deg
                                  : s_imu_yaw_deg)
                           : -999.0f;
            waves[5] = (float)vision_status.left_L_idx;
            waves[6] = (float)vision_status.right_L_idx;
            waves[7] = (float)(vision_status.left_straight * 10U + vision_status.right_straight);
            waves[8] = (float)vision_left_res_num;
            waves[9] = (float)vision_right_res_num;
            waves[10] = motor_ctrl.speed_l_mps;
            waves[11] = motor_ctrl.speed_r_mps;
            WifiLink_SendWaveDMA(waves, 12U, now_ms);

            if (WifiLink_PollCmd(&rx_cmd))
            {
                if (rx_cmd.cmd_type == WIFI_CMD_ESP_INFO)
                {
                    snprintf(ip_str, sizeof(ip_str), "%u.%u.%u.%u",
                             rx_cmd.extra[0], rx_cmd.extra[1],
                             rx_cmd.extra[2], rx_cmd.extra[3]);
                }
                else if (rx_cmd.cmd_type == WIFI_CMD_VIS_MODE)
                {
                    if (rx_cmd.value >= 1.5f)
                    {
                        Vision_SetVisMode(VISION_VIS_IPM);
                    }
                    else if (rx_cmd.value >= 0.5f)
                    {
                        Vision_SetVisMode(VISION_VIS_GRAY);
                    }
                    else
                    {
                        Vision_SetVisMode(VISION_VIS_BINARY);
                    }
                }
                else if (rx_cmd.cmd_type == WIFI_CMD_RUN_STATE)
                {
                    uint8 run_en = (rx_cmd.value >= 0.5f) ? 1U : 0U;
                    Vision_ResetRingState();
                    Steer_SetEnable(run_en);
                    Motor_SetEnable(run_en);
                }
                else if (rx_cmd.cmd_type == WIFI_CMD_SET_PARAM)
                {
                    if (rx_cmd.param_id == 1U)
                    {
                        float exp_val = rx_cmd.value;
                        if (exp_val < 20.0f)  exp_val = 20.0f;
                        if (exp_val > 600.0f) exp_val = 600.0f;
                        mt9v03x_set_exposure_time((uint16)exp_val);
                    }
                    else if (rx_cmd.param_id == 10U)
                    {
                        Steer_SetGains(rx_cmd.value, steer_pd.kd);
                    }
                    else if (rx_cmd.param_id == 11U)
                    {
                        Steer_SetGains(steer_pd.kp, rx_cmd.value);
                    }
                    else if (rx_cmd.param_id == 12U)
                    {
                        Steer_SetLookaheadRow((int16)rx_cmd.value);
                    }
                    else if (rx_cmd.param_id == 13U)
                    {
                        Steer_SetKp2(rx_cmd.value);
                    }
                    else if (rx_cmd.param_id == 20U)
                    {
                        Motor_SetTargetSpeed(rx_cmd.value);
                    }
                    else if (rx_cmd.param_id == 21U)
                    {
                        Motor_SetGains(rx_cmd.value, motor_ctrl.ki, motor_ctrl.kf);
                    }
                    else if (rx_cmd.param_id == 22U)
                    {
                        Motor_SetGains(motor_ctrl.kp, rx_cmd.value, motor_ctrl.kf);
                    }
                    else if (rx_cmd.param_id == 23U)
                    {
                        Motor_SetGains(motor_ctrl.kp, motor_ctrl.ki, rx_cmd.value);
                    }
                    else if (rx_cmd.param_id == 24U)
                    {
                        Motor_SetDiffGain(rx_cmd.value);
                    }
                    else if (rx_cmd.param_id == 25U)
                    {
                        Motor_SetOpenDuty(rx_cmd.value);
                    }
                    else if (rx_cmd.param_id == 26U)
                    {
                        Motor_SetCornerSlow(rx_cmd.value);
                    }
                }
            }
        }
    }
}
