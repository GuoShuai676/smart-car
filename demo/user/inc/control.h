#ifndef SMART_CAR_CONTROL_H
#define SMART_CAR_CONTROL_H

#include "main.h"

/* ============================================================================
 * 舵机纯跟踪（Pure Pursuit）+ 二次变增益 PD 控制模块（纯单精度 float，支持远程调参）
 * out = (kp + kp2 * |err|) * err + kd * (err - last_err)
 * ============================================================================ */

#define STEER_KP_DEFAULT            (0.22f)     /* 默认一次比例系数（直道小误差更稳） */
#define STEER_KP2_DEFAULT           (0.005f)    /* 默认二次增益系数（急弯大误差自动加大打角） */
#define STEER_KD_DEFAULT            (0.20f)     /* 默认微分系数 */
#define STEER_LOOKAHEAD_ROW_DEF     (65)        /* 默认预瞄行号（越小越远，范围 25..105） */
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

#endif /* SMART_CAR_CONTROL_H */
