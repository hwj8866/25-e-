/**
 * Gimbal.c — 二维云台驱动 + 追踪控制器
 * 
 * 功能:
 *   1. 异步步进电机驱动 (10kHz SysTick ISR 产生脉冲, 主循环零阻塞)
 *   2. PD 控制追踪 (基于 K230 传来的预测像素偏差)
 *   3. MPU6050 角速度前馈补偿 (小车转向时云台提前补偿)
 *   4. 扫描模式 (丢失目标时自动水平扫描)
 */

#include "Gimbal.h"
#include "stm32f10x.h"
#include <stdlib.h>

/* ==================== 全局云台实例 (供 SysTick ISR 访问) ==================== */
static Gimbal *g_gimbal = NULL;

/* ==================== 初始化步进电机引脚 ==================== */
static void StepperPin_Init(StepperAxis *ax,
                             GPIO_TypeDef *s_port, uint16_t s_pin,
                             GPIO_TypeDef *d_port, uint16_t d_pin)
{
    ax->step_port = s_port;
    ax->step_pin  = s_pin;
    ax->dir_port  = d_port;
    ax->dir_pin   = d_pin;

    ax->steps_remain = 0;
    ax->pulse_period = STEP_PERIOD_DEFAULT;
    ax->tick_cnt     = 0;
    ax->pulse_state  = 0;
    ax->running      = 0;
}

void Gimbal_Init(Gimbal *g)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    /* PB4, PB5, PB6, PB7 推挽输出 */
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Pin   = GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_Init(GPIOB, &gpio);

    /* 初始电平: step=0, dir=0 */
    GPIO_ResetBits(GPIOB, GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7);

    StepperPin_Init(&g->pitch, PITCH_STEP_PORT, PITCH_STEP_PIN,
                    PITCH_DIR_PORT, PITCH_DIR_PIN);
    StepperPin_Init(&g->yaw,   YAW_STEP_PORT,   YAW_STEP_PIN,
                    YAW_DIR_PORT,   YAW_DIR_PIN);

    g_gimbal = g;
}

/* ==================== 设置步进电机目标 ==================== */
void Gimbal_SetSteps(StepperAxis *ax, int32_t steps, uint16_t period)
{
    if (steps == 0) return;

    /* 设置方向 */
    if (steps > 0) {
        GPIO_SetBits(ax->dir_port, ax->dir_pin);
        ax->steps_remain = steps;
    } else {
        GPIO_ResetBits(ax->dir_port, ax->dir_pin);
        ax->steps_remain = -steps;
    }

    ax->pulse_period = (period < STEP_PERIOD_MIN) ? STEP_PERIOD_MIN : period;
    ax->tick_cnt     = 0;
    ax->pulse_state  = 0;
    ax->running      = 1;
}

/* ==================== 紧急停止 ==================== */
void Gimbal_EmergencyStop(Gimbal *g)
{
    g->pitch.steps_remain = 0;
    g->pitch.running      = 0;
    g->yaw.steps_remain   = 0;
    g->yaw.running        = 0;
    GPIO_ResetBits(GPIOB, GPIO_Pin_6 | GPIO_Pin_7);
}

/* ==================== 10kHz SysTick ISR: 步进脉冲生成 ==================== */
void Gimbal_Stepper_Tick10kHz(void)
{
    if (g_gimbal == NULL) return;

    StepperAxis *axes[2] = { &g_gimbal->pitch, &g_gimbal->yaw };
    uint8_t i;

    for (i = 0; i < 2; i++) {
        StepperAxis *ax = axes[i];
        if (!ax->running || ax->steps_remain == 0) continue;

        ax->tick_cnt++;

        /* 半周期翻转 — 产生方波脉冲 */
        if (ax->tick_cnt >= ax->pulse_period / 2) {
            ax->tick_cnt = 0;

            if (ax->pulse_state == 0) {
                /* 上升沿: 产生一步 */
                GPIO_SetBits(ax->step_port, ax->step_pin);
                ax->pulse_state = 1;
                ax->steps_remain--;
                if (ax->steps_remain == 0) {
                    ax->running = 0;
                    GPIO_ResetBits(ax->step_port, ax->step_pin);
                    ax->pulse_state = 0;
                }
            } else {
                /* 下降沿 */
                GPIO_ResetBits(ax->step_port, ax->step_pin);
                ax->pulse_state = 0;
            }
        }
    }
}

/* ==================== 云台追踪控制器 ==================== */

/**
 * 初始化追踪控制器
 * kp: 像素偏差→步进速度 的比例系数
 * 典型值: kp=0.3~0.8, kd=0.02~0.1
 */
void GimbalTracker_Init(GimbalTracker *gt)
{
    /* PD 参数 (需要根据实际云台机械特性调试) */
    gt->kp            = 0.6f;    /* X轴 (yaw) 比例增益 */
    gt->kd            = 0.08f;   /* X轴微分增益 */
    gt->kp_y          = 0.5f;    /* Y轴 (pitch) 比例增益 */
    gt->kd_y          = 0.06f;   /* Y轴微分增益 */
    gt->max_step_speed = 80.0f;  /* 最大步进速度 (步/控制周期) */
    gt->max_accel     = 25.0f;   /* 最大加速度 (步/控制周期²) */
    gt->dead_zone_px  = 3.0f;    /* 死区 (像素) */

    /* 误差状态 */
    gt->err_x = 0;  gt->err_y = 0;
    gt->last_err_x = 0;  gt->last_err_y = 0;
    gt->cmd_vx = 0;  gt->cmd_vy = 0;

    /* MPU6050 前馈 */
    gt->gyro_z_bias = 0;
    gt->gyro_x_bias = 0;
    gt->feedforward_gain = 0.02f; /* 角速度(raw)→步进补偿 系数, 需调 */

    /* 追踪状态 */
    gt->state = GIMBAL_LOST;
    gt->lost_count = 0;

    /* 扫描状态 */
    gt->scan_dir      = 1;
    gt->scan_step_cnt = 0;
    gt->scan_step_max = 800;   /* 半圈步数 (200*16/2=1600/2=800) */
    gt->scan_wait     = 0;

    /* 位置限位 (步数) */
    gt->yaw_min   = -2000;
    gt->yaw_max   =  2000;
    gt->pitch_min = -1500;
    gt->pitch_max =  1500;

    /* 位置累积 */
    gt->pos_yaw   = 0;
    gt->pos_pitch = 0;
}

/**
 * 更新追踪误差 (由 UART 接收中断或主循环调用)
 * 
 * px_err, py_err: K230 发来的预测像素偏差 (中心=0)
 * vx, vy: 像素速度 (int8, 范围 -127~127)
 * status: 0x00=锁定, 0x01=预测, 0xFF=丢失
 */
void GimbalTracker_Update(GimbalTracker *gt,
                          int16_t px_err, int16_t py_err,
                          int8_t vx, int8_t vy,
                          uint8_t status)
{
    if (status == 0x00) {
        /* 目标锁定: 使用预测偏差做PD */
        gt->last_err_x = gt->err_x;
        gt->last_err_y = gt->err_y;
        gt->err_x = (float)px_err;
        gt->err_y = (float)py_err;
        gt->state = GIMBAL_LOCKED;
        gt->lost_count = 0;
    }
    else if (status == 0x01) {
        /* 短暂丢失: 使用预测偏差继续 */
        gt->last_err_x = gt->err_x;
        gt->last_err_y = gt->err_y;
        gt->err_x = (float)px_err;
        gt->err_y = (float)py_err;
        gt->state = GIMBAL_PREDICT;
        gt->lost_count++;
    }
    else {
        /* 完全丢失 */
        gt->lost_count++;
        if (gt->lost_count > 30) {
            gt->state = GIMBAL_LOST;
            /* 减速滑行 */
            gt->err_x = 0;
            gt->err_y = 0;
        }
    }
}

/**
 * MPU6050 角速度前馈
 * 
 * 小车右转 → 目标在画面中向左跑 → 云台应提前向左转
 * gz: Z轴角速度 (raw), 正值=逆时针(从上往下看)
 * gx: X轴角速度 (raw), 正值=前倾
 * 
 * 前馈补偿直接叠加到速度指令上
 */
void GimbalTracker_FeedGyro(GimbalTracker *gt, short gx, short gz)
{
    /* 减去零偏 */
    float wz = (float)(gz - (short)gt->gyro_z_bias);
    float wx = (float)(gx - (short)gt->gyro_x_bias);

    /* 前馈补偿: 角速度 × 增益 → 步进速度 */
    /* 小车右转(gz>0) → 目标在画面向左 → 云台yaw应正向补偿 */
    /* 注意方向: 根据实际安装调整符号 */
    if (gt->state == GIMBAL_LOCKED || gt->state == GIMBAL_PREDICT) {
        gt->cmd_vx += wz * gt->feedforward_gain;   /* yaw: Z轴角速度 */
        gt->cmd_vy += wx * gt->feedforward_gain;   /* pitch: X轴角速度 */
    }
}

/**
 * 陀螺仪零偏校准 (静止时调用)
 */
void GimbalTracker_CalibrateGyro(GimbalTracker *gt, short gx, short gz)
{
    gt->gyro_z_bias = (float)gz;
    gt->gyro_x_bias = (float)gx;
}

/**
 * 执行追踪控制 (在定时器中断或主循环中周期调用, 建议50~100Hz)
 * 
 * 根据当前状态 (锁定/预测/丢失/扫描) 计算步进目标,
 * 调用 Gimbal_SetSteps 写入队列, ISR 在后台发脉冲
 */
void GimbalTracker_Execute(GimbalTracker *gt, Gimbal *g)
{
    float target_vx = 0;
    float target_vy = 0;
    float dvx, dvy;
    int32_t steps_x, steps_y;
    uint16_t period = STEP_PERIOD_DEFAULT;

    switch (gt->state) {

    case GIMBAL_LOCKED:
    case GIMBAL_PREDICT:
    {
        /* ---- PD 控制 ---- */
        /* 目标速度 = Kp × 偏差 + Kd × 偏差变化率 */
        target_vx = gt->kp   * gt->err_x + gt->kd   * (gt->err_x - gt->last_err_x);
        target_vy = gt->kp_y * gt->err_y + gt->kd_y * (gt->err_y - gt->last_err_y);

        /* 加速度限制 */
        dvx = target_vx - gt->cmd_vx;
        dvy = target_vy - gt->cmd_vy;

        if (dvx > gt->max_accel)       dvx = gt->max_accel;
        else if (dvx < -gt->max_accel) dvx = -gt->max_accel;
        if (dvy > gt->max_accel)       dvy = gt->max_accel;
        else if (dvy < -gt->max_accel) dvy = -gt->max_accel;

        gt->cmd_vx += dvx;
        gt->cmd_vy += dvy;

        /* 速度限制 */
        if (gt->cmd_vx > gt->max_step_speed)       gt->cmd_vx = gt->max_step_speed;
        else if (gt->cmd_vx < -gt->max_step_speed) gt->cmd_vx = -gt->max_step_speed;
        if (gt->cmd_vy > gt->max_step_speed)       gt->cmd_vy = gt->max_step_speed;
        else if (gt->cmd_vy < -gt->max_step_speed) gt->cmd_vy = -gt->max_step_speed;

        /* 死区 */
        if (gt->state == GIMBAL_LOCKED) {
            if (abs(gt->err_x) < gt->dead_zone_px && abs(gt->cmd_vx) < 2) {
                gt->cmd_vx = 0;
            }
            if (abs(gt->err_y) < gt->dead_zone_px && abs(gt->cmd_vy) < 2) {
                gt->cmd_vy = 0;
            }
        }

        /* 预测模式: 速度逐渐衰减 */
        if (gt->state == GIMBAL_PREDICT) {
            gt->cmd_vx *= 0.92f;
            gt->cmd_vy *= 0.92f;
        }

        steps_x = (int32_t)gt->cmd_vx;
        steps_y = (int32_t)gt->cmd_vy;

        /* 限位检查 */
        if (gt->pos_yaw + steps_x > gt->yaw_max && steps_x > 0)
            steps_x = gt->yaw_max - gt->pos_yaw;
        if (gt->pos_yaw + steps_x < gt->yaw_min && steps_x < 0)
            steps_x = gt->yaw_min - gt->pos_yaw;
        if (gt->pos_pitch + steps_y > gt->pitch_max && steps_y > 0)
            steps_y = gt->pitch_max - gt->pos_pitch;
        if (gt->pos_pitch + steps_y < gt->pitch_min && steps_y < 0)
            steps_y = gt->pitch_min - gt->pos_pitch;

        /* 更新位置累积 */
        gt->pos_yaw   += steps_x;
        gt->pos_pitch += steps_y;

        /* 根据速度动态调整脉冲频率: 速度越快, 频率越高 */
        {
            float speed_abs;
            speed_abs = abs(steps_x) > abs(steps_y) ? abs(steps_x) : abs(steps_y);
            if (speed_abs > 10) {
                period = STEP_PERIOD_MIN + 2;  /* 高速: ~3kHz */
            } else if (speed_abs > 3) {
                period = 5;                     /* 中速: ~2kHz */
            } else {
                period = STEP_PERIOD_DEFAULT;   /* 低速: ~1kHz */
            }
        }

        /* 写入步进队列 (ISR 异步执行) */
        if (steps_x != 0) Gimbal_SetSteps(&g->yaw, steps_x, period);
        if (steps_y != 0) Gimbal_SetSteps(&g->pitch, steps_y, period);
        break;
    }

    case GIMBAL_LOST:
    {
        /* 减速滑行 */
        gt->cmd_vx *= 0.8f;
        gt->cmd_vy *= 0.8f;
        if (abs(gt->cmd_vx) < 1) gt->cmd_vx = 0;
        if (abs(gt->cmd_vy) < 1) gt->cmd_vy = 0;

        steps_x = (int32_t)gt->cmd_vx;
        steps_y = (int32_t)gt->cmd_vy;

        gt->pos_yaw   += steps_x;
        gt->pos_pitch += steps_y;

        if (steps_x != 0) Gimbal_SetSteps(&g->yaw, steps_x, STEP_PERIOD_DEFAULT);
        if (steps_y != 0) Gimbal_SetSteps(&g->pitch, steps_y, STEP_PERIOD_DEFAULT);

        /* 滑行停止后进入扫描模式 */
        if (gt->cmd_vx == 0 && gt->cmd_vy == 0) {
            gt->state = GIMBAL_SCANNING;
            gt->scan_step_cnt = 0;
            gt->scan_dir = 1;
        }
        break;
    }

    case GIMBAL_SCANNING:
    {
        /* 水平来回扫描, 每周期走少量步 */
        gt->scan_wait++;
        if (gt->scan_wait < 2) break;  /* 每2个控制周期走一次 */
        gt->scan_wait = 0;

        int32_t scan_steps = 8 * gt->scan_dir;  /* 每次走8步 */
        gt->scan_step_cnt += abs(scan_steps);

        /* 到达一端 → 换向 */
        if (gt->scan_step_cnt >= gt->scan_step_max) {
            gt->scan_dir = -gt->scan_dir;
            gt->scan_step_cnt = 0;
        }

        /* 限位 */
        if (gt->pos_yaw + scan_steps > gt->yaw_max ||
            gt->pos_yaw + scan_steps < gt->yaw_min) {
            gt->scan_dir = -gt->scan_dir;
            scan_steps = -scan_steps;
        }

        gt->pos_yaw += scan_steps;
        Gimbal_SetSteps(&g->yaw, scan_steps, STEP_PERIOD_DEFAULT);
        break;
    }
    }
}