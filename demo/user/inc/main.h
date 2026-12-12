#ifndef SMART_CAR_MAIN_H
#define SMART_CAR_MAIN_H

#include "zf_common_headfile.h"

/* ============================================================================
 * 裸机智能车硬件引脚定义（RT1064DVL6A，无 FreeRTOS，无 TFT 屏幕）
 * ============================================================================ */

/* 正交编码器（前进时保证两轮计数为正，方向不对可在 isr.c 中调整正负号） */
#define ENCODER_1                   (QTIMER1_ENCODER1)
#define ENCODER_1_A                 (QTIMER1_ENCODER1_CH1_C0)
#define ENCODER_1_B                 (QTIMER1_ENCODER1_CH2_C1)

#define ENCODER_2                   (QTIMER1_ENCODER2)
#define ENCODER_2_A                 (QTIMER1_ENCODER2_CH1_C2)
#define ENCODER_2_B                 (QTIMER1_ENCODER2_CH2_C24)
#define ENCODER_COUNTS_PER_M        (733.5f)    /* 实测 2.00 m 标定：727.5(L)/739.5(R) 计数/m */
#define ENCODER_COUNTS_PER_CM       (7.335f)    /* 1 cm 对应编码器计数 */

/* 驱动电机（17 kHz PWM + DIR 方向脚，注意 PWM 与 DIR 切勿接反） */
#define MOTOR_PWM_FREQ              (17000)

#define MOTOR1_PWM                  (PWM2_MODULE0_CHA_C6)
#define MOTOR1_DIR                  (C7)
#define MOTOR1_FORWARD_DIR_LEVEL    (GPIO_HIGH)

#define MOTOR2_PWM                  (PWM2_MODULE1_CHA_C8)
#define MOTOR2_DIR                  (C9)
#define MOTOR2_FORWARD_DIR_LEVEL    (GPIO_HIGH)

/* 转向舵机（已修改至 C30：PWM4_MODULE2_CHA_C30） */
#define SERVO_MOTOR_PWM             (PWM4_MODULE2_CHA_C30)
#define SERVO_MOTOR_FREQ            (125)   /* 范围 50 ~ 300 Hz */
#define SERVO_CENTER                (99.0f) /* 实测直行中值 */
#define SERVO_L_MAX                 (111.5f)/* 实测左打极限（数值增大 = 左转） */
#define SERVO_R_MAX                 (86.5f) /* 实测右打极限（数值减小 = 右转） */
#define SERVO_MOTOR_DUTY(x)         ((uint32)((float)PWM_DUTY_MAX / (1000.0f / (float)SERVO_MOTOR_FREQ) * (0.5f + (float)(x) / 90.0f)))

#if (SERVO_MOTOR_FREQ < 50 || SERVO_MOTOR_FREQ > 300)
#error "SERVO_MOTOR_FREQ ERROR! Must be in [50, 300]."
#endif

/* 周期控制定时器（默认 5 ms = 200 Hz，后续可按控制需求调整） */
#define CONTROL_PIT_CH              (PIT_CH0)
#define CONTROL_PIT_PERIOD_US       (5000)

/* 全局传感器采样与中断标志（由 isr.c 更新） */
extern volatile int16 encoder_left;
extern volatile int16 encoder_right;
extern volatile uint8 pit_control_flag;

/* 摄像头灰度图像数组（188x120，由 CSI DMA 双缓冲采集后拷贝至此） */
#define IMG_H                       (MT9V03X_H)
#define IMG_W                       (MT9V03X_W)
extern uint8 gray_image[IMG_H][IMG_W];
extern volatile uint32 camera_frame_seq;

#endif /* SMART_CAR_MAIN_H */
