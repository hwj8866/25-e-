#include "stm32f10x.h"
#include "Delay.h"
#include "Track.h"
#include "Motor.h"
#include "Encoder.h"
#include "OLED.h"
#include "Timer.h"
#include "Serial.h"
#include "mpu6050.h"
#include "Key.h"
#include <string.h>

/* ==================== 循迹参数 ==================== */
#define STRAIGHT_PWM       1700
#define TRACK_GAIN         100.f
#define TRACK_DEADZONE      3.0f
#define MAX_TRACK_DIFF      100.0f
#define DAMP_GAIN           1.5f

/* ==================== 柔和转弯参数（陀螺仪方案）==================== */
#define TURN_INNER_PWM       100      // 内轮低速正转（可改 200~800）
#define TURN_OUTER_PWM      1500     // 外轮较快正转（可改 1400~1800）

/* 陀螺仪灵敏度：根据 MPU6050 量程修改
 * ±250°/s  -> 131.0
 * ±500°/s  -> 65.5
 * ±1000°/s -> 32.8
 * ±2000°/s -> 16.4  （常见默认配置） */
#define GYRO_SENSITIVITY    16.4f

/* 转弯第一阶段角度：到达45°时停车300ms让K230重新锁定 */
#define TURN_ANGLE_TARGET   60.0f
/* 转弯最终角度：停车后继续转到80°退出 */
#define TURN_FINAL_ANGLE    60.0f

#define CORNER_BLACK_MIN    4
#define PRE_TURN_PAUSE       20     /* 转弯前停车 15*20ms=300ms */
#define MID_TURN_PAUSE        20    /* 转弯中途停车 15*20ms=300ms */
#define POST_TURN_DEBOUNCE  25
#define TURNS_PER_LAP       4

/* ==================== 转弯方向定义 ==================== */
#define TURN_LEFT           1
#define TURN_RIGHT         -1

/* ==================== 陀螺仪+状态数据发送协议 ====================
 * STM32 → K230, 115200bps, 8N1
 * 格式: AA 55 gx_hi gx_lo gy_hi gy_lo gz_hi gz_lo car_state checksum 0D
 * 共 11 字节, checksum = 前面9字节异或
 * car_state: 小车状态 (0=POST_TURN, 1=FOLLOW, 2=PRE_TURN, 3=TURN, 4=MID_PAUSE)
 * K230 仅在 car_state==3 时启用陀螺仪前馈, 转弯结束立即停止
 */

/* ==================== 状态机 ==================== */
typedef enum {
    STATE_POST_TURN,
    STATE_FOLLOW,
    STATE_PRE_TURN,     /* 转弯前停车300ms, 车身稳定 */
    STATE_TURN,
    STATE_MID_PAUSE,    /* 转弯中途停车300ms(达到TURN_ANGLE_TARGET时), K230重新锁定 */
} CarState;

/* ==================== 全局变量 ==================== */
PWM       g_pwm;
Encoder   g_encoder;
uint8_t   g_track_data;
float     g_track_err;
CarState  g_state       = STATE_FOLLOW;
uint8_t   g_black_count = 0;
int32_t   g_turn_enc    = 0;
uint8_t   g_debounce    = 0;
uint8_t   g_pre_turn_cnt = 0;     /* 转弯前/中停车计数 */

/* MPU6050 */
short g_gyro_x = 0, g_gyro_y = 0, g_gyro_z = 0;
uint8_t g_mpu_ok = 0;
short g_gyro_x_bias = 0, g_gyro_z_bias = 0;

/* 陀螺仪转弯角度积分 */
float g_turn_angle = 0.0f;
uint8_t g_turn_mid_paused = 0;  /* 转弯中45°停车是否已完成 */

/* 发送计数 */
static uint8_t g_gyro_tick = 0;

/* 圈数管理 */
uint8_t g_target_laps   = 1;
uint8_t g_current_lap   = 0;
uint8_t g_lap_turn_count = 0;
uint8_t g_car_running   = 0;
uint8_t g_laps_done     = 0;

/* 转弯方向 */
int8_t    g_turn_dir    = TURN_LEFT;
uint8_t   g_line_clear  = 0;

/* ==================== 辅助函数 ==================== */

static uint8_t CountBlack(uint8_t data)
{
    uint8_t cnt = 0, i;
    for (i = 0; i < 8; i++) {
        if (!(data & 0x01)) cnt++;
        data >>= 1;
    }
    return cnt;
}

/* 柔和差速转弯：两轮都正转，内轮慢、外轮快，走弧线过弯 */
static void Motor_Turn(int8_t dir)
{
    if (dir == TURN_LEFT) {
        g_pwm.PWM_Left  = TURN_INNER_PWM;   // 左轮(内轮)低速正转
        g_pwm.PWM_Right = TURN_OUTER_PWM;   // 右轮(外轮)较快正转
    } else if(dir == TURN_RIGHT) {   
        g_pwm.PWM_Left  = TURN_OUTER_PWM;   // 左轮(外轮)较快正转
        g_pwm.PWM_Right = TURN_INNER_PWM;   // 右轮(内轮)低速正转
    }
    Set_PWM_Left(&g_pwm);
    Set_PWM_Right(&g_pwm);
}

/* ==================== 陀螺仪数据发送 ==================== */

void Send_Gyro_Data(short gx, short gy, short gz, uint8_t car_state)
{
    uint8_t pkt[11];
    uint8_t xor_check = 0;
    uint8_t i;

    pkt[0] = 0xAA;
    pkt[1] = 0x55;
    pkt[2] = (uint8_t)((gx >> 8) & 0xFF);
    pkt[3] = (uint8_t)(gx & 0xFF);
    pkt[4] = (uint8_t)((gy >> 8) & 0xFF);
    pkt[5] = (uint8_t)(gy & 0xFF);
    pkt[6] = (uint8_t)((gz >> 8) & 0xFF);
    pkt[7] = (uint8_t)(gz & 0xFF);
    pkt[8] = car_state;

    for (i = 0; i < 9; i++) {
        xor_check ^= pkt[i];
    }
    pkt[9] = xor_check;
    pkt[10] = 0x0D;

    Serial_SendShuzu(pkt, 11);
}

/* ==================== 主函数 ==================== */
int main(void)
{
    uint8_t mpu_retry;
    uint16_t calib_count;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    Delay_Init();
    OLED_Init();
    OLED_Clear();

    Motor_Init();
    Encoder_Init(&g_encoder);
    Track_Init();
    Key_Init();
    Init_Serial();

    /* MPU6050 初始化 */
    for (mpu_retry = 0; mpu_retry < 5; mpu_retry++) {
        if (MPU_Init() == 0) {
            g_mpu_ok = 1;
            break;
        }
        Delay_ms(100);
    }
    OLED_ShowString(1, 1, g_mpu_ok ? "MPU OK  " : "MPU FAIL");
    Delay_ms(500);

    /* MPU6050 零偏校准 */
    if (g_mpu_ok) {
        int32_t sum_gx = 0, sum_gz = 0;
        for (calib_count = 0; calib_count < 200; calib_count++) {
            short gx, gy, gz;
            if (MPU_Get_Gyroscope(&gx, &gy, &gz) == 0) {
                sum_gx += gx;
                sum_gz += gz;
            }
            Delay_ms(5);
        }
        g_gyro_x_bias = (short)(sum_gx / 200);
        g_gyro_z_bias = (short)(sum_gz / 200);
    }

    /* ===== 圈数设置界面 ===== */
    OLED_Clear();
    OLED_ShowString(1, 1, "Set Laps:");
    OLED_ShowNum(2, 1, g_target_laps, 2);
    OLED_ShowString(3, 1, "K1:++  K2:Go");

    /* 等待期间持续发送MPU数据，解决K230启动时序死锁 */
    uint16_t idle_cnt = 0;
    while (!g_car_running) {
        uint8_t key = Key_GetNum();
        if (key == 1) {
            g_target_laps++;
            if (g_target_laps > 99) g_target_laps = 1;
        }
        if (key == 2) {
            g_car_running = 1;
            g_current_lap = 0;
            g_lap_turn_count = 0;
            g_laps_done = 0;
        }

        /* 每 40ms 发送一次 MPU (25Hz)，让K230上电即可校准 */
        if (g_mpu_ok && (idle_cnt & 0x01) == 0) {
            short gx, gy, gz;
            if (MPU_Get_Gyroscope(&gx, &gy, &gz) == 0) {
                Send_Gyro_Data(gx - g_gyro_x_bias, gy, gz - g_gyro_z_bias, 0xFF);
            }
        }

        /* OLED 每 200ms 刷新一次 */
        if ((idle_cnt % 5) == 0) {
            OLED_ShowNum(2, 1, g_target_laps, 2);
        }

        idle_cnt++;
        Delay_ms(40);
    }

    OLED_Clear();
    Timer_Init();  /* 50Hz 控制循环启动 */

    while (1) {
        if (g_laps_done) {
            OLED_ShowString(1, 1, "DONE! Laps:");
            OLED_ShowNum(2, 1, g_target_laps, 2);
        } else {
            OLED_ShowChar(1, 1,
                g_state == STATE_FOLLOW     ? 'F' :
                g_state == STATE_PRE_TURN   ? 'W' :
                g_state == STATE_TURN       ? 'T' :
                g_state == STATE_MID_PAUSE  ? 'M' : 'P');
            OLED_ShowNum(1, 3, g_current_lap, 2);
            OLED_ShowChar(1, 5, '/');
            OLED_ShowNum(1, 6, g_target_laps, 2);
        }
        OLED_ShowSignedNum(2, 1, (int)g_gyro_x, 5);
        OLED_ShowSignedNum(2, 7, (int)g_gyro_z, 5);
        OLED_ShowBinNum(3, 1, g_track_data, 8);
        OLED_ShowSignedNum(4, 1, (int)g_track_err, 4);
        Delay_ms(200);
    }
}

/* ==================== USART1 中断 ==================== */
void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) == SET) {
        USART_ReceiveData(USART1);
        USART_ClearITPendingBit(USART1, USART_IT_RXNE);
    }
}

/* ==================== 50Hz 控制循环 ==================== */
void TIM4_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM4, TIM_IT_Update) == RESET) return;
    TIM_ClearITPendingBit(TIM4, TIM_IT_Update);

    g_gyro_tick++;

    /* ---- 循迹控制 ---- */
    Read_Track_DATA(&g_track_data);
    g_black_count = CountBlack(g_track_data);

    /* 直道确认 */
    if (g_black_count < CORNER_BLACK_MIN) {
        g_line_clear = 1;
    }

    g_track_err = Track_Err(0);

    if (g_track_err > -TRACK_DEADZONE && g_track_err < TRACK_DEADZONE)
        g_track_err = 0;
    if (g_track_err >  MAX_TRACK_DIFF) g_track_err =  MAX_TRACK_DIFF;
    if (g_track_err < -MAX_TRACK_DIFF) g_track_err = -MAX_TRACK_DIFF;

    Get_Encoder(&g_encoder);

    /* 每帧都读取MPU(50Hz)，保证阻尼和转弯都用最新数据 */
    if (g_mpu_ok) {
        MPU_Get_Gyroscope(&g_gyro_x, &g_gyro_y, &g_gyro_z);
    }

    {
        uint8_t prev_state = g_state;
        switch (g_state) {
            case STATE_FOLLOW: {
                /* 循迹阻尼使用去零偏后的角速度 */
                int corr = (int)(g_track_err * TRACK_GAIN 
                               - (g_gyro_z - g_gyro_z_bias) * DAMP_GAIN);
                g_pwm.PWM_Left  = STRAIGHT_PWM - corr;
                g_pwm.PWM_Right = STRAIGHT_PWM + corr;
                
                if (g_line_clear && g_black_count >= CORNER_BLACK_MIN) {
                    g_line_clear   = 0;
                    g_state        = STATE_PRE_TURN;
                    g_pre_turn_cnt = PRE_TURN_PAUSE;
                    g_turn_angle   = 0.0f;

                    /* 判断转弯方向 (此时传感器数据最准) */
                    uint8_t left_black  = 0;
                    uint8_t right_black = 0;
                    uint8_t i;

                    for (i = 4; i < 8; i++) {
                        if (!(g_track_data & (1 << i))) left_black++;
                    }
                    for (i = 0; i < 4; i++) {
                        if (!(g_track_data & (1 << i))) right_black++;
                    }

                    if (left_black > right_black) {
                        g_turn_dir = TURN_LEFT;
                    } else if (right_black > left_black) {
                        g_turn_dir = TURN_RIGHT;
                    } else {
                        if (!(g_track_data & (1 << 7))) {
                            g_turn_dir = TURN_LEFT;
                        } else if (!(g_track_data & (1 << 0))) {
                            g_turn_dir = TURN_RIGHT;
                        } else {
                            g_turn_dir = TURN_LEFT;
                        }
                    }
                }
                break;
            }
            case STATE_PRE_TURN:
                /* 转弯前停车300ms: 刹停两轮, 车身稳定后再开始转弯 */
                g_pwm.PWM_Left  = 0;
                g_pwm.PWM_Right = 0;
                Set_PWM_Left(&g_pwm);
                Set_PWM_Right(&g_pwm);
                if (g_pre_turn_cnt > 0) {
                    g_pre_turn_cnt--;
                } else {
                    g_state           = STATE_TURN;
                    g_turn_mid_paused = 0;  /* 中停尚未执行 */
                }
                break;
            case STATE_TURN:
                /* 柔和差速转弯：两轮都正转，走弧线 */
                Motor_Turn(g_turn_dir);

                /* 陀螺仪Z轴角速度积分 */
                g_turn_angle += (g_gyro_z - g_gyro_z_bias) * 0.02f / GYRO_SENSITIVITY;

                {
                    float angle_abs = g_turn_angle >= 0 ? g_turn_angle : -g_turn_angle;
                    if (!g_turn_mid_paused && angle_abs >= TURN_ANGLE_TARGET) {
                        /* 转到目标中途角度：停车让K230重新锁定 */
                        g_state        = STATE_MID_PAUSE;
                        g_pre_turn_cnt = MID_TURN_PAUSE;
                    } else if (g_turn_mid_paused && angle_abs >= TURN_FINAL_ANGLE) {
                        g_turn_angle = 0.0f;
                        g_state      = STATE_POST_TURN;
                        g_debounce   = POST_TURN_DEBOUNCE;
                    }
                }
                break;
            case STATE_MID_PAUSE:
                /* 转弯中途停车300ms: 刹停两轮, K230重新锁定矩形 */
                g_pwm.PWM_Left  = 0;
                g_pwm.PWM_Right = 0;
                Set_PWM_Left(&g_pwm);
                Set_PWM_Right(&g_pwm);
                if (g_pre_turn_cnt > 0) {
                    g_pre_turn_cnt--;
                } else {
                    g_state           = STATE_TURN;
                    g_turn_mid_paused = 1;  /* 中停已完成, 继续转完剩余角度 */
                }
                break;
            case STATE_POST_TURN: {
                /* 出弯后循迹，同样使用去零偏角速度 */
                int corr = (int)(g_track_err * TRACK_GAIN 
                               - (g_gyro_z - g_gyro_z_bias) * DAMP_GAIN);
                g_pwm.PWM_Left  = STRAIGHT_PWM - corr;
                g_pwm.PWM_Right = STRAIGHT_PWM + corr;
                if (g_debounce > 0) g_debounce--;
                else g_state = STATE_FOLLOW;
                break;
            }
        }

        /* 转弯完成计圈 */
        if (prev_state == STATE_TURN && g_state == STATE_POST_TURN && g_car_running) {
            g_lap_turn_count++;
            if (g_lap_turn_count >= TURNS_PER_LAP) {
                g_lap_turn_count = 0;
                g_current_lap++;
                if (g_current_lap >= g_target_laps) {
                    g_laps_done = 1;
                }
            }
        }
    }

    /* 已跑完设定圈数则停车 */
    if (g_laps_done) {
        g_pwm.PWM_Left  = 0;
        g_pwm.PWM_Right = 0;
    }

    /* PWM限幅 */
    if (g_pwm.PWM_Left  >  2500) g_pwm.PWM_Left  =  2500;
    if (g_pwm.PWM_Left  < -2500) g_pwm.PWM_Left  = -2500;
    if (g_pwm.PWM_Right >  2500) g_pwm.PWM_Right =  2500;
    if (g_pwm.PWM_Right < -2500) g_pwm.PWM_Right = -2500;
    Set_PWM_Left(&g_pwm);
    Set_PWM_Right(&g_pwm);

    /* MPU+状态数据25Hz发送给K230(每2帧发送一次) */
    if (g_mpu_ok && (g_gyro_tick & 0x01) == 0) {
        Send_Gyro_Data(g_gyro_x - g_gyro_x_bias,
                       g_gyro_y,
                       g_gyro_z - g_gyro_z_bias,
                       (uint8_t)g_state);
    }
}

void USART_PID_Adjust(uint8_t Motor_n, char *recv_buf)
{
    (void)Motor_n;
    (void)recv_buf;
}