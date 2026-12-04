#include "control.h"
#include <math.h>

#define RAD_TO_DEG_F                (57.2957795f)

SteerPD steer_pd;

static float Steer_Clamp(float val, float lo, float hi)
{
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
}

void Steer_Init(void)
{
    steer_pd.kp              = STEER_KP_DEFAULT;
    steer_pd.kp2             = STEER_KP2_DEFAULT;
    steer_pd.kd              = STEER_KD_DEFAULT;
    steer_pd.last_error      = 0.0f;
    steer_pd.angle_error_deg = 0.0f;
    steer_pd.output_cmd      = SERVO_CENTER;
    steer_pd.lookahead_row   = STEER_LOOKAHEAD_ROW_DEF;
    steer_pd.enable          = 1U;
    steer_pd.initialized     = 0U;

    pwm_set_duty(SERVO_MOTOR_PWM, SERVO_MOTOR_DUTY(SERVO_CENTER));
}

void Steer_SetGains(float kp, float kd)
{
    if (kp >= 0.0f && kp <= 5.0f)
    {
        steer_pd.kp = kp;
    }
    if (kd >= 0.0f && kd <= 10.0f)
    {
        steer_pd.kd = kd;
    }
}

void Steer_SetKp2(float kp2)
{
    if (kp2 >= 0.0f && kp2 <= 0.5f)
    {
        steer_pd.kp2 = kp2;
    }
}

void Steer_SetLookaheadRow(int16 row)
{
    if (row < 25)  row = 25;
    if (row > 105) row = 105;
    steer_pd.lookahead_row = row;
}

void Steer_SetEnable(uint8 enable)
{
    steer_pd.enable = (enable != 0U) ? 1U : 0U;
    if (!steer_pd.enable)
    {
        steer_pd.output_cmd  = SERVO_CENTER;
        steer_pd.initialized = 0U;
        pwm_set_duty(SERVO_MOTOR_PWM, SERVO_MOTOR_DUTY(SERVO_CENTER));
    }
}

/* angle_error_deg > 0 表示预瞄点在右侧 -> 需要右转 -> 舵机命令值减小 */
float Steer_Update(float angle_error_deg)
{
    float diff;
    float kp_eff;
    float pd_out;
    float cmd;

    steer_pd.angle_error_deg = angle_error_deg;

    if (!steer_pd.enable)
    {
        steer_pd.output_cmd = SERVO_CENTER;
        pwm_set_duty(SERVO_MOTOR_PWM, SERVO_MOTOR_DUTY(SERVO_CENTER));
        return steer_pd.output_cmd;
    }

    if (!steer_pd.initialized)
    {
        steer_pd.last_error  = angle_error_deg;
        steer_pd.initialized = 1U;
    }

    diff = angle_error_deg - steer_pd.last_error;
    steer_pd.last_error = angle_error_deg;

    kp_eff = steer_pd.kp + steer_pd.kp2 * fabsf(angle_error_deg);
    pd_out = kp_eff * angle_error_deg + steer_pd.kd * diff;
    cmd    = SERVO_CENTER - pd_out;
    cmd    = Steer_Clamp(cmd, SERVO_R_MAX, SERVO_L_MAX);

    steer_pd.output_cmd = cmd;
    pwm_set_duty(SERVO_MOTOR_PWM, SERVO_MOTOR_DUTY(cmd));
    return cmd;
}

/* 纯跟踪：根据预瞄点 (target_x, target_y) 计算航向角误差（度）并输出舵机 PD */
float Steer_UpdatePurePursuit(float target_x, float target_y)
{
    float dx = target_x - ((float)IMG_W * 0.5f);
    float dy = ((float)IMG_H + STEER_ORIGIN_Y_OFFSET) - target_y;
    if (dy < 1.0f) dy = 1.0f;

    float angle_deg = atan2f(dx, dy) * RAD_TO_DEG_F;
    return Steer_Update(angle_deg);
}
