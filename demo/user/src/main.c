#include "main.h"
#include "wifi_link.h"
#include <string.h>

/* 灰度图像工作数组：放在高速 DTCM 并 64 字节对齐，与 CSI DMA 双缓冲隔离 */
AT_DTCM_SECTION_ALIGN(uint8 gray_image[IMG_H][IMG_W], 64);
volatile uint32 camera_frame_seq = 0;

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
    camera_frame_seq++;
    return 1;
}

/* ============================================================================
 * 纯裸机工程骨架（所有视觉、转向、速度、无线调参算法已全部归零）
 * ============================================================================ */

static void Hardware_Init(void)
{
    /* 1. 片内 Flash（后续用于无线调参掉电保存） */
    flash_init();

    /* 2. 总钻风摄像头 MT9V03X（188x120） */
    while (mt9v03x_init())
    {
        system_delay_ms(500);
    }

    /* 3. 左右正交编码器（C0/C1, C2/C24） */
    encoder_quad_init(ENCODER_1, ENCODER_1_A, ENCODER_1_B);
    encoder_quad_init(ENCODER_2, ENCODER_2_A, ENCODER_2_B);

    /* 4. 左右电机 PWM + DIR（C6/C7, C8/C9），初始占空比 0 */
    pwm_init(MOTOR1_PWM, MOTOR_PWM_FREQ, 0);
    gpio_init(MOTOR1_DIR, GPO, MOTOR1_FORWARD_DIR_LEVEL, GPO_PUSH_PULL);
    pwm_init(MOTOR2_PWM, MOTOR_PWM_FREQ, 0);
    gpio_init(MOTOR2_DIR, GPO, MOTOR2_FORWARD_DIR_LEVEL, GPO_PUSH_PULL);

    /* 5. 转向舵机（C30），初始输出 0（待后续填入标定中值） */
    pwm_init(SERVO_MOTOR_PWM, SERVO_MOTOR_FREQ, 0);

    /* 6. ESP32-S3-Zero 双向 SPI 接口（D12~D15 + B17） */
    WifiLink_Init();

    /* 7. 中断优先级与周期控制定时器（5 ms） */
    interrupt_set_priority(PIT_IRQn, 4);
    interrupt_set_priority(CSI_IRQn, 6);
    pit_us_init(CONTROL_PIT_CH, CONTROL_PIT_PERIOD_US);
}

int main(void)
{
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
            /* TODO: 后续在此接入图像处理与 WiFi 图传 */
        }

        /* 周期控制节拍到达（5 ms） */
        if (pit_control_flag)
        {
            pit_control_flag = 0;
            /* TODO: 后续在此接入速度闭环、舵机控制与无线调参应用 */
        }
    }
}
