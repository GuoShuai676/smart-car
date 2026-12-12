#include "control.h"
#include "vision.h"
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

/* 3x3 双线性模糊查表：行 = |e| 归一化 [0, 0.5, 1.0]，列 = 同向变化率 ec_dir [-1(回正), 0(稳态), +1(发散)] */
static float Steer_FuzzyLookup3x3(const float tbl[3][3], float u_e, float u_ec)
{
    float re = Steer_Clamp(u_e, 0.0f, 1.0f) * 2.0f;
    float rc = (Steer_Clamp(u_ec, -1.0f, 1.0f) + 1.0f); /* [0, 2] */
    int i0 = (re >= 1.0f) ? 1 : 0;
    int j0 = (rc >= 1.0f) ? 1 : 0;
    float fe = re - (float)i0;
    float fc = rc - (float)j0;
    float v0 = tbl[i0][j0]     * (1.0f - fc) + tbl[i0][j0 + 1]     * fc;
    float v1 = tbl[i0 + 1][j0] * (1.0f - fc) + tbl[i0 + 1][j0 + 1] * fc;
    return v0 * (1.0f - fe) + v1 * fe;
}

/* angle_error_deg > 0 表示预瞄点在右侧 -> 需要右转 -> 舵机命令值减小 */
float Steer_Update(float angle_error_deg)
{
    static const float s_fuzzy_kp[3][3] = {
        /* 回正(-1)  稳态(0)  发散(+1) */
        { 0.80f,     0.85f,   1.05f }, /* |e| 小（直道防抖） */
        { 0.95f,     1.15f,   1.35f }, /* |e| 中（中弯稳跟） */
        { 1.15f,     1.45f,   1.65f }  /* |e| 大（急弯强打） */
    };
    static const float s_fuzzy_kd[3][3] = {
        /* 回正(-1)  稳态(0)  发散(+1) */
        { 1.15f,     1.00f,   0.90f }, /* |e| 小 */
        { 1.45f,     1.05f,   0.75f }, /* |e| 中（出弯增阻尼） */
        { 1.80f,     1.10f,   0.55f }  /* |e| 大（急入弯放舵，出急弯强反打防甩尾） */
    };

    float abs_e;
    float ec_dir;
    float kp_mul;
    float kd_mul;
    float kd_eff;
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

    diff = Steer_Clamp(angle_error_deg - steer_pd.last_error, -15.0f, 15.0f);
    steer_pd.last_error = angle_error_deg;

    abs_e  = fabsf(angle_error_deg);
    ec_dir = (angle_error_deg >= 0.0f) ? diff : -diff;
    kp_mul = Steer_FuzzyLookup3x3(s_fuzzy_kp, abs_e * (1.0f / 30.0f), ec_dir * (1.0f / 8.0f));
    kd_mul = Steer_FuzzyLookup3x3(s_fuzzy_kd, abs_e * (1.0f / 30.0f), ec_dir * (1.0f / 8.0f));

    kp_eff = steer_pd.kp * kp_mul + steer_pd.kp2 * abs_e;
    kd_eff = steer_pd.kd * kd_mul;
    pd_out = kp_eff * angle_error_deg + kd_eff * diff;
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

/* ============================================================================
 * 电机双轮速度闭环 PI + 前馈 + 差速控制（5ms 周期调用）
 * ============================================================================ */

MotorCtrl motor_ctrl;

static void Motor_ApplyOutputs(float duty_l, float duty_r)
{
#ifdef MOTOR1_PWM
    float dl = Steer_Clamp(duty_l, -MOTOR_DUTY_LIMIT, MOTOR_DUTY_LIMIT);
    float dr = Steer_Clamp(duty_r, -MOTOR_DUTY_LIMIT, MOTOR_DUTY_LIMIT);
    uint8 rev1 = (MOTOR1_FORWARD_DIR_LEVEL == GPIO_HIGH) ? GPIO_LOW : GPIO_HIGH;
    uint8 rev2 = (MOTOR2_FORWARD_DIR_LEVEL == GPIO_HIGH) ? GPIO_LOW : GPIO_HIGH;

    motor_ctrl.duty_l = dl;
    motor_ctrl.duty_r = dr;

    if (dl >= 0.0f)
    {
        pwm_set_duty(MOTOR1_PWM, 0U);
        gpio_set_level(MOTOR1_DIR, MOTOR1_FORWARD_DIR_LEVEL);
        pwm_set_duty(MOTOR1_PWM, (uint32)dl);
    }
    else
    {
        pwm_set_duty(MOTOR1_PWM, 0U);
        gpio_set_level(MOTOR1_DIR, rev1);
        pwm_set_duty(MOTOR1_PWM, (uint32)(-dl));
    }

    if (dr >= 0.0f)
    {
        pwm_set_duty(MOTOR2_PWM, 0U);
        gpio_set_level(MOTOR2_DIR, MOTOR2_FORWARD_DIR_LEVEL);
        pwm_set_duty(MOTOR2_PWM, (uint32)dr);
    }
    else
    {
        pwm_set_duty(MOTOR2_PWM, 0U);
        gpio_set_level(MOTOR2_DIR, rev2);
        pwm_set_duty(MOTOR2_PWM, (uint32)(-dr));
    }
#else
    motor_ctrl.duty_l = duty_l;
    motor_ctrl.duty_r = duty_r;
#endif
}

void Motor_Init(void)
{
    motor_ctrl.target_mps  = 0.0f;
    motor_ctrl.kp          = MOTOR_SPEED_KP_DEFAULT;
    motor_ctrl.ki          = MOTOR_SPEED_KI_DEFAULT;
    motor_ctrl.kf          = MOTOR_SPEED_KF_DEFAULT;
    motor_ctrl.diff_gain   = MOTOR_DIFF_GAIN_DEFAULT;
    motor_ctrl.corner_slow = MOTOR_CORNER_SLOW_DEFAULT;
    motor_ctrl.speed_l_mps = 0.0f;
    motor_ctrl.speed_r_mps = 0.0f;
    motor_ctrl.int_l       = 0.0f;
    motor_ctrl.int_r       = 0.0f;
    motor_ctrl.duty_l      = 0.0f;
    motor_ctrl.duty_r      = 0.0f;
    motor_ctrl.open_duty   = 0.0f;
    motor_ctrl.enable      = 0U; /* 开机默认关闭电机，发 RUN 1 后才允许转动 */

    Motor_ApplyOutputs(0.0f, 0.0f);
}

void Motor_SetEnable(uint8 enable)
{
    motor_ctrl.enable = (enable != 0U) ? 1U : 0U;
    if (!motor_ctrl.enable)
    {
        motor_ctrl.int_l = 0.0f;
        motor_ctrl.int_r = 0.0f;
        Motor_ApplyOutputs(0.0f, 0.0f);
    }
}

void Motor_SetTargetSpeed(float target_mps)
{
    motor_ctrl.target_mps = Steer_Clamp(target_mps, -MOTOR_TARGET_MPS_MAX, MOTOR_TARGET_MPS_MAX);
    motor_ctrl.open_duty  = 0.0f; /* 设定目标速度时自动退出开环测试模式 */
    if (fabsf(motor_ctrl.target_mps) >= 0.02f)
    {
        motor_ctrl.enable = 1U;   /* 发非零速度时自动使能电机，防止忘发或覆盖 RUN 1 */
        steer_pd.enable   = 1U;   /* 同步解锁舵机，防止单发 P20 时舵机锁死在中值 */
    }
    else
    {
        motor_ctrl.int_l = 0.0f;
        motor_ctrl.int_r = 0.0f;
        Motor_ApplyOutputs(0.0f, 0.0f);
    }
}

void Motor_SetGains(float kp, float ki, float kf)
{
    if (kp >= 0.0f && kp <= 10000.0f) motor_ctrl.kp = kp;
    if (ki >= 0.0f && ki <= 2000.0f)  motor_ctrl.ki = ki;
    if (kf >= 0.0f && kf <= 5000.0f)  motor_ctrl.kf = kf;
}

void Motor_SetDiffGain(float diff_gain)
{
    motor_ctrl.diff_gain = Steer_Clamp(diff_gain, 0.0f, 1.5f);
}

void Motor_SetCornerSlow(float ratio)
{
    motor_ctrl.corner_slow = Steer_Clamp(ratio, 0.0f, 0.55f);
}

void Motor_SetOpenDuty(float duty)
{
    motor_ctrl.open_duty = Steer_Clamp(duty, -MOTOR_DUTY_LIMIT, MOTOR_DUTY_LIMIT);
    if (fabsf(motor_ctrl.open_duty) < 1.0f)
    {
        motor_ctrl.open_duty = 0.0f;
        Motor_ApplyOutputs(0.0f, 0.0f);
    }
    else
    {
        motor_ctrl.enable = 1U;   /* 发非零开环占空比时自动使能电机 */
        steer_pd.enable   = 1U;   /* 同步解锁舵机，防止单发 P25 时舵机锁死在中值 */
    }
    motor_ctrl.int_l = 0.0f;
    motor_ctrl.int_r = 0.0f;
}

void Motor_Update(int16 enc_left, int16 enc_right, float steer_angle_deg)
{
#ifdef ENCODER_COUNTS_PER_M
    const float enc_to_mps = 200.0f / ENCODER_COUNTS_PER_M; /* 5ms 周期 -> *200Hz */
#else
    const float enc_to_mps = 200.0f / 439.0f;
#endif
    float raw_l = (float)enc_left  * enc_to_mps;
    float raw_r = (float)enc_right * enc_to_mps;

    /* 一阶低通平滑编码器量化抖动（时间常数约 15ms） */
    motor_ctrl.speed_l_mps += 0.25f * (raw_l - motor_ctrl.speed_l_mps);
    motor_ctrl.speed_r_mps += 0.25f * (raw_r - motor_ctrl.speed_r_mps);

    if (!motor_ctrl.enable)
    {
        motor_ctrl.int_l = 0.0f;
        motor_ctrl.int_r = 0.0f;
        Motor_ApplyOutputs(0.0f, 0.0f);
        return;
    }

    /* 阿克曼几何差速 + 弯道按打角自动降速（直道满速、急弯自动回落防飘出界） */
    float scale_l = 1.0f;
    float scale_r = 1.0f;
    float half_span = 0.5f * ((float)SERVO_L_MAX - (float)SERVO_R_MAX);
    float steer_norm = (half_span > 1.0e-3f)
                           ? Steer_Clamp(((float)SERVO_CENTER - steer_pd.output_cmd) / half_span, -1.0f, 1.0f)
                           : 0.0f;
    float abs_sn = fabsf(steer_norm);
    float corner_scale = 1.0f;
    (void)steer_angle_deg;

    if (motor_ctrl.corner_slow > 1.0e-4f)
    {
        if (abs_sn > 0.12f)
        {
            float eff = (abs_sn - 0.12f) * (1.0f / 0.88f);
            corner_scale = 1.0f - motor_ctrl.corner_slow * eff;
        }
        /* 识别到环岛（状态 1/2）提前降速稳吃入环口，进环后由打角自动适配大小环 */
        if (vision_status.ring_state == VISION_RING_APPROACH ||
            vision_status.ring_state == VISION_RING_ENTER)
        {
            float ring_scale = 1.0f - motor_ctrl.corner_slow;
            if (ring_scale < corner_scale) corner_scale = ring_scale;
        }
        if (corner_scale < 0.45f) corner_scale = 0.45f;
    }

    if (motor_ctrl.diff_gain > 1.0e-4f)
    {
        float delta_rad = steer_norm * (MOTOR_ACKERMANN_MAX_DEG / RAD_TO_DEG_F);
        float r = Steer_Clamp(motor_ctrl.diff_gain * tanf(delta_rad), -0.55f, 0.55f);
        if (r > 0.0f)
        {
            /* 右转：左轮(外)=1.0，右轮(内)=(1-r)/(1+r) */
            scale_r = (1.0f - r) / (1.0f + r);
        }
        else if (r < 0.0f)
        {
            /* 左转：右轮(外)=1.0，左轮(内)=(1-|r|)/(1+|r|) */
            float ar = -r;
            scale_l = (1.0f - ar) / (1.0f + ar);
        }
    }

    scale_l *= corner_scale;
    scale_r *= corner_scale;

    /* 开环占空比模式（P25 非 0 时生效，同步应用阿克曼差速） */
    if (motor_ctrl.open_duty != 0.0f)
    {
        Motor_ApplyOutputs(motor_ctrl.open_duty * scale_l, motor_ctrl.open_duty * scale_r);
        return;
    }

    if (fabsf(motor_ctrl.target_mps) < 0.02f)
    {
        motor_ctrl.int_l = 0.0f;
        motor_ctrl.int_r = 0.0f;
        Motor_ApplyOutputs(0.0f, 0.0f);
        return;
    }

    /* 闭环目标速度同样应用阿克曼差速 */
    float tgt_l = motor_ctrl.target_mps * scale_l;
    float tgt_r = motor_ctrl.target_mps * scale_r;

    float err_l = tgt_l - motor_ctrl.speed_l_mps;
    float err_r = tgt_r - motor_ctrl.speed_r_mps;

    motor_ctrl.int_l = Steer_Clamp(motor_ctrl.int_l + motor_ctrl.ki * err_l, -MOTOR_DUTY_LIMIT * 0.6f, MOTOR_DUTY_LIMIT * 0.6f);
    motor_ctrl.int_r = Steer_Clamp(motor_ctrl.int_r + motor_ctrl.ki * err_r, -MOTOR_DUTY_LIMIT * 0.6f, MOTOR_DUTY_LIMIT * 0.6f);

    float out_l = motor_ctrl.kf * tgt_l + motor_ctrl.kp * err_l + motor_ctrl.int_l;
    float out_r = motor_ctrl.kf * tgt_r + motor_ctrl.kp * err_r + motor_ctrl.int_r;

    Motor_ApplyOutputs(out_l, out_r);
}
