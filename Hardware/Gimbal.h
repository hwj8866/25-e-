#ifndef __GIMBAL_H__
#define __GIMBAL_H__

#include "stm32f10x.h"

/* ==================== 步进电机轴结构 ==================== */
typedef struct {
    /* 硬件引脚 */
    GPIO_TypeDef *step_port;
    uint16_t      step_pin;
    GPIO_TypeDef *dir_port;
    uint16_t      dir_pin;

    /* 运行状态 (由 ISR 消费) */
    volatile int32_t  steps_remain;   /* 剩余步数 */
    volatile uint16_t pulse_period;   /* 脉冲周期 (SysTick tick 数) */
    volatile uint16_t tick_cnt;       /* 当前 tick 计数 */
    volatile uint8_t  pulse_state;    /* 当前脉冲电平 */
    volatile uint8_t  running;        /* 是否正在运行 */
} StepperAxis;

/* ==================== 云台结构 ==================== */
typedef struct {
    StepperAxis pitch;  /* 俯仰轴 (垂直/tilt) */
    StepperAxis yaw;    /* 偏航轴 (水平/pan)  */
} Gimbal;

/* ==================== API ==================== */
void Gimbal_Init(Gimbal *g);
void Gimbal_SetSteps(StepperAxis *axis, int32_t steps, uint16_t period);
void Gimbal_EmergencyStop(Gimbal *g);
void Gimbal_Stepper_Tick10kHz(void);  /* 由 10kHz SysTick ISR 调用 */

/* ==================== 步进电机参数 ==================== */
#define STEPPER_STEPS_PER_REV  200    /* 步进电机每转步数 (1.8度) */
#define STEPPER_MICROSTEP      16     /* 微步细分 (根据驱动板跳线) */
#define STEP_PERIOD_MIN        2      /* 最小脉冲周期 (2 tick = 0.2ms → 5kHz max) */
#define STEP_PERIOD_DEFAULT    10     /* 默认脉冲周期 (10 tick = 1ms → 1kHz) */

/* ==================== 引脚定义 ==================== */
/* 俯仰轴 (Pitch - 垂直方向) */
#define PITCH_STEP_PORT   GPIOB
#define PITCH_STEP_PIN    GPIO_Pin_6    /* PB6 */
#define PITCH_DIR_PORT    GPIOB
#define PITCH_DIR_PIN     GPIO_Pin_5    /* PB5 */

/* 偏航轴 (Yaw - 水平方向) */
#define YAW_STEP_PORT     GPIOB
#define YAW_STEP_PIN      GPIO_Pin_7    /* PB7 */
#define YAW_DIR_PORT      GPIOB
#define YAW_DIR_PIN       GPIO_Pin_4    /* PB4 */

/* ==================== 云台追踪控制器 ==================== */

/* 追踪状态 */
typedef enum {
    GIMBAL_LOST = 0,      /* 完全丢失 */
    GIMBAL_PREDICT = 1,   /* 短暂丢失, 预测中 */
    GIMBAL_LOCKED = 2,    /* 锁定目标 */
    GIMBAL_SCANNING = 3,  /* 扫描搜索 */
} GimbalTrackState;

/* 云台追踪控制器 */
typedef struct {
    /* PD 控制状态 */
    float kp;                /* 比例增益 */
    float kd;                /* 微分增益 */
    float kp_y;              /* Y轴比例增益 */
    float kd_y;              /* Y轴微分增益 */
    float max_step_speed;    /* 最大步进速度 (步/周期) */
    float max_accel;         /* 最大加速度 */
    float dead_zone_px;      /* 死区 (像素) */

    /* 当前误差 */
    float err_x;             /* 当前 X 像素偏差 */
    float err_y;             /* 当前 Y 像素偏差 */
    float last_err_x;        /* 上帧 X 像素偏差 */
    float last_err_y;        /* 上帧 Y 像素偏差 */

    /* 速度指令 (步/控制周期) */
    float cmd_vx;
    float cmd_vy;

    /* MPU6050 前馈 */
    float gyro_z_bias;       /* Z轴陀螺仪零偏 */
    float gyro_x_bias;       /* X轴陀螺仪零偏 */
    float feedforward_gain;  /* 前馈增益 (角速度→步进补偿) */

    /* 追踪状态 */
    GimbalTrackState state;
    uint16_t lost_count;     /* 连续丢失帧计数 */

    /* 扫描状态 */
    int8_t  scan_dir;        /* 扫描方向: 1 或 -1 */
    uint16_t scan_step_cnt;  /* 当前扫描步数 */
    uint16_t scan_step_max;  /* 单程扫描步数 */
    uint8_t  scan_wait;      /* 扫描间隔计数 */

    /* 位置限位 (步数) */
    int32_t yaw_min;
    int32_t yaw_max;
    int32_t pitch_min;
    int32_t pitch_max;

    /* 位置累积 */
    volatile int32_t pos_yaw;
    volatile int32_t pos_pitch;

} GimbalTracker;

/* ==================== 云台追踪 API ==================== */
void GimbalTracker_Init(GimbalTracker *gt);
void GimbalTracker_Update(GimbalTracker *gt,
                          int16_t px_err, int16_t py_err,
                          int8_t vx, int8_t vy,
                          uint8_t status);
void GimbalTracker_FeedGyro(GimbalTracker *gt, short gx, short gz);
void GimbalTracker_CalibrateGyro(GimbalTracker *gt, short gx, short gz);
void GimbalTracker_Execute(GimbalTracker *gt, Gimbal *g);

#endif