#ifndef SMART_CAR_CONTROL_H
#define SMART_CAR_CONTROL_H

#include "main.h"

/* ============================================================================
 * 舵机纯跟踪（Pure Pursuit）+ 二次变增益 PD 控制模块（纯单精度 float，支持远程调参）
 * out = (kp + kp2 * |err|) * err + kd * (err - last_err)
 * ============================================================================ */

#define STEER_KP_DEFAULT            (0.24f)     /* 默认一次比例系数（模糊 PD 基准增益） */
#define STEER_KP2_DEFAULT           (0.005f)    /* 默认二次增益系数（急弯大误差自动加大打角） */
#define STEER_KD_DEFAULT            (0.40f)     /* 默认微分系数（模糊 PD 基准阻尼，S 弯稳态整定） */
#define STEER_LOOKAHEAD_ROW_DEF     (50)        /* 默认预瞄行号（R50 连续小环不打满舵切内界，范围 25..105） */
#define STEER_ORIGIN_Y_OFFSET       (20.0f)     /* 车头/后轴参考点在底边下方的像素偏置 */

typedef struct
{
    float kp;
    float kp2;
    float kd;
    float last_error;
    float angle_error_deg;          /* 当前纯跟踪航向角误差（度，右偏为正） */
    float output_cmd;               /* 当前舵机命令值 [SERVO_R_MAX .. SERVO_L_MAX] */
    int16 lookahead_row;            /* 预瞄行号 */
    uint8 enable;                   /* 1=使能自动转向，0=回中锁定 */
    uint8 initialized;
} SteerPD;

extern SteerPD steer_pd;

void  Steer_Init(void);
void  Steer_SetGains(float kp, float kd);
void  Steer_SetKp2(float kp2);
void  Steer_SetLookaheadRow(int16 row);
void  Steer_SetEnable(uint8 enable);
float Steer_Update(float angle_error_deg);
float Steer_UpdatePurePursuit(float target_x, float target_y);

/* ============================================================================
 * 电机双轮速度闭环 PI + 前馈 + 差速控制（纯单精度 float，支持 VOFA+ 无线调速）
 *   P20=<m/s>   目标车速（m/s，支持 -3.5 ~ +3.5，0=停车）
 *   P21=<val>   速度环 KP（默认 1500）
 *   P22=<val>   速度环 KI（默认 30）
 *   P23=<val>   速度前馈 KF（默认 1200）
 *   P24=<val>   弯道差速系数 DIFF（默认 0.0，范围 0 ~ 0.8）
 *   P25=<duty>  开环占空比测试（-6000 ~ +6000，设为 0 自动切回闭环）
 *   RUN 1 / STOP 同步控制电机与舵机启停（开机默认电机关闭、速度 0 防飞车）
 * ============================================================================ */

#define MOTOR_SPEED_KP_DEFAULT      (500.0f)    /* 速度环比例系数（实车架空波形整定，原 1500 偏大） */
#define MOTOR_SPEED_KI_DEFAULT      (20.0f)     /* 速度环积分系数（每 5ms 累加，兼顾低超调与两轮调平） */
#define MOTOR_SPEED_KF_DEFAULT      (300.0f)    /* 速度前馈系数（实测空载斜率 ~300 duty/(m/s)） */
#define MOTOR_DIFF_GAIN_DEFAULT     (0.22f)     /* 阿克曼差速系数 B/(2L)（P24 可调 0~1.5，0=关闭） */
#define MOTOR_CORNER_SLOW_DEFAULT   (0.24f)     /* 弯道满舵降速比例（P26 可调 0~0.55，0=关闭） */
#define MOTOR_ACKERMANN_MAX_DEG     (28.0f)     /* 舵机满舵对应的前轮最大等效转角（度） */
#define MOTOR_DUTY_LIMIT            (6000.0f)   /* 安全占空比上限（满量程 10000） */
#define MOTOR_TARGET_MPS_MAX        (3.5f)      /* 目标车速上限（m/s） */

typedef struct
{
    float target_mps;               /* 目标中心车速（m/s） */
    float kp;
    float ki;
    float kf;
    float diff_gain;                /* 差速系数：内轮减速、外轮不加速 */
    float corner_slow;              /* 弯道按打角自动降速比例（满舵时降速 corner_slow） */
    float speed_l_mps;              /* 滤波后左轮实测速度（m/s） */
    float speed_r_mps;              /* 滤波后右轮实测速度（m/s） */
    float int_l;                    /* 左轮积分项 */
    float int_r;                    /* 右轮积分项 */
    float duty_l;                   /* 当前左轮有符号占空比 */
    float duty_r;                   /* 当前右轮有符号占空比 */
    float open_duty;                /* 非 0 时启用开环测试占空比 */
    uint8 enable;                   /* 1=允许电机输出，0=急停归零（开机默认 0） */
} MotorCtrl;

extern MotorCtrl motor_ctrl;

void Motor_Init(void);
void Motor_SetEnable(uint8 enable);
void Motor_SetTargetSpeed(float target_mps);
void Motor_SetGains(float kp, float ki, float kf);
void Motor_SetDiffGain(float diff_gain);
void Motor_SetCornerSlow(float ratio);
void Motor_SetOpenDuty(float duty);
void Motor_Update(int16 enc_left, int16 enc_right, float steer_angle_deg);

#endif /* SMART_CAR_CONTROL_H */
