# 云台追踪系统改造 — 差异对比文件

> 生成时间: 2026-05-01
> 基于原始 hwj.py (681行) + STM32工程代码的完整改造

---

## 1. hwj.py (K230 摄像头端) — 全部重写

### 删除的模块
```
- 步进电机引脚定义 (PIN_EN1/DIR1/ST1/EN2/DIR2/ST2)  [原54-62行]
- 步进电机参数 (STEP_ANGLE, MICROSTEP, DEGREE_PER_STEP等)  [原65-77行]
- StepperMotor 类 (单轴步进电机控制器)  [原238-339行]
  - enable(), disable(), set_direction(), step_once(), move_steps(), move_steps_fast()
- GimbalController 类 (PD控制二维云台追踪器)  [原341-442行]
  - _pd_control(), update(), _check_auto_disable(), get_status_text()
- 硬件初始化中的电机实例化和自检  [原447-466行]
- 扫描模式中的电机扫描运动  [原577-588行]
- 追踪模式中的 gimbal.update() 调用  [原629-636行]
- 所有 time.sleep_ms(STEP_PULSE_MS) 阻塞式脉冲发送
```

### 新增的模块
```
+ import struct  [新增导入]
+ from machine import UART  [新增UART导入]

+ UART 初始化 (K230 → STM32, 115200bps)  [新7-8行]
+ UART 协议常量 (HEADER/CMD/TAIL, 10字节包)  [新74-82行]
+ STATUS_LOCK/PREDICT/LOST 状态码  [新84-86行]

+ AlphaBetaFilter 类  [新196-240行]
  - init_pos(): 首帧位置初始化
  - update(zx, zy, dt): 测量值更新滤波器
  - predict_only(dt): 目标丢失时纯预测外推

+ TrackerState 类  [新244-272行]
  - filter: AlphaBetaFilter实例
  - target_w/h: 目标包围盒大小(用于动态ROI)
  - vx_pf/vy_pf: 像素速度(pixels/frame)

+ detect_rectangle_roi() 函数  [新155-191行]
  - 在指定ROI区域内裁切子图检测矩形
  - 坐标偏移回全图坐标系

+ calc_roi() 函数  [新193-208行]
  - 根据预测位置和目标大小计算搜索ROI
  - 夹在图像边界范围内

+ send_tracking_data() 函数  [新211-229行]
  - 10字节协议: 0x55 0x44 [px:2] [py:2] [vx:1] [vy:1] [stat:1] 0xA0
  - 发送预测位置偏差(而非原始测量值)

+ 三种模式: TRACK/SCAN/IDLE  [新274-288行]
+ 动态ROI搜索策略 (锁定→ROI, 丢失→全图)  [新310-328行]
+ α-β滤波器更新逻辑  [新330-360行]
+ 预测偏差发送 (非原始偏差)  [新345行]
+ 目标丢失时纯预测外推+速度衰减  [新370-392行]
```

### 关键行为变化
```
- 旧: 检测到矩形 → PD控制 → 步进电机阻塞式脉冲 → 下一帧
- 新: 检测到矩形 → α-β滤波 → 预测偏差 → UART发送 → 下一帧(无阻塞)

- 旧: 全图每帧搜索矩形
- 新: 锁定后只在目标1.5倍区域内搜索(ROI), ROI失败回退全图

- 旧: 偏差 = 测量中心 - 画面中心
- 新: 偏差 = 预测中心 - 画面中心 (提前一帧补偿)
```

---

## 2. Hardware/Gimbal.h — 全部重写

### 保留
```
 StepperAxis 结构体 (步进电机轴)
 Gimbal 结构体 (双轴云台)
 Gimbal_Init(), Gimbal_SetSteps(), Gimbal_EmergencyStop()
 Gimbal_Stepper_Tick10kHz()
 引脚定义 (PB4/5/6/7)
```

### 修改
```
 STEPPER_MICROSTEP: 1 → 16  (适配实际驱动板)
 STEP_PERIOD_MIN: 5 → 2    (提高最大脉冲频率到5kHz)
 STEP_PERIOD_DEFAULT: 20 → 10 (提高默认频率到1kHz)
```

### 新增
```
+ GimbalTrackState 枚举 (GIMBAL_LOST/PREDICT/LOCKED/SCANNING)
+ GimbalTracker 结构体:
  - PD控制参数 (kp, kd, kp_y, kd_y)
  - 误差/速度状态 (err_x/y, cmd_vx/vy)
  - MPU6050前馈 (gyro_z_bias, gyro_x_bias, feedforward_gain)
  - 追踪状态 (state, lost_count)
  - 扫描参数 (scan_dir, scan_step_cnt, scan_step_max)
  - 位置限位和累积 (pos_yaw, pos_pitch)
+ GimbalTracker_Init()
+ GimbalTracker_Update()
+ GimbalTracker_FeedGyro()
+ GimbalTracker_CalibrateGyro()
+ GimbalTracker_Execute()
```

---

## 3. Hardware/Gimbal.c — 全部重写

### 保留
```
 StepperPin_Init() - 步进引脚初始化
 Gimbal_Init() - GPIO初始化
 Gimbal_SetSteps() - 设置步进目标
 Gimbal_EmergencyStop() - 紧急停止
 Gimbal_Stepper_Tick10kHz() - 10kHz ISR脉冲生成
```

### 新增
```
+ GimbalTracker_Init()  [第147-185行]
  - PD参数初始化 (kp=0.6, kd=0.08)
  - 前馈增益 (feedforward_gain=0.02)
  - 限位设置 (yaw±2000步, pitch±1500步)

+ GimbalTracker_Update()  [第198-225行]
  - status=0x00 → LOCKED: 使用预测偏差做PD
  - status=0x01 → PREDICT: 短暂丢失继续追踪
  - status=0xFF → LOST: 计数超过30帧切换丢失状态

+ GimbalTracker_FeedGyro()  [第237-253行]
  - 读取MPU6050 Z轴(偏航)/X轴(俯仰)角速度
  - 减去零偏后乘以增益, 直接叠加到速度指令
  - 小车右转 → 云台提前向左补偿

+ GimbalTracker_CalibrateGyro()  [第258-262行]
  - 静止时采样200次取平均作为零偏

+ GimbalTracker_Execute()  [第270-380行]
  - LOCKED/PREDICT: PD控制+加速度限制+速度限制+死区+限位+动态脉冲频率
  - LOST: 减速滑行,停止后切SCANNING
  - SCANNING: 水平来回扫描,每控制周期走8步
```

---

## 4. User/main.c — 全部重写

### 保留
```
 循迹小车状态机 (STATE_FOLLOW/TURN/POST_TURN)
 TIM4 50Hz中断中的循迹控制逻辑
 电机PWM控制
 编码器读取
```

### 新增
```
+ #include "Gimbal.h", "Serial.h", "mpu6050.h"

+ UART协议定义 (CAM_HEADER/CMD/TAIL, CAM_PKT_LEN=10)

+ CamParser 结构体 (UART接收状态机)
  - 逐字节解析, 帧头同步, 校验帧尾
  - 提取 px_err(int16), py_err(int16), vx(int8), vy(int8), status(uint8)

+ SoftDelay_ms() 软件延时 (不用SysTick)

+ SysTick_10kHz_Init() 配置SysTick为10kHz

+ main() 初始化流程:
  1. MPU6050初始化(重试5次) + 零偏校准(200次采样)
  2. 云台初始化 + 追踪控制器初始化
  3. UART解析器初始化
  4. SysTick 10kHz启动 (在所有Delay_ms之后)

+ USART1_IRQHandler() [替换Serial.c中的版本]
  - 逐字节调用Cam_ParseByte()

+ SysTick_Handler() [替换stm32f10x_it.c中的空函数]
  - 调用Gimbal_Stepper_Tick10kHz()

+ TIM4_IRQHandler() 扩展:
  - 新增: UART数据检查 → GimbalTracker_Update()
  - 新增: MPU6050读取(25Hz) → GimbalTracker_FeedGyro()
  - 新增: GimbalTracker_Execute() (50Hz)
  - 保留: 原有循迹小车控制逻辑

+ OLED显示扩展:
  - 云台偏差、追踪状态、位置累积
```

---

## 5. Hardware/Serial.c — 局部修改

```diff
- void USART1_IRQHandler(void)
- {
-     char receivedData = 0;
-     uint16_t i=0;
-     if(USART_GetITStatus(USART1,USART_IT_RXNE) == SET)
-     {
-         receivedData = USART_ReceiveData(USART1);
-         Rece_Length++;
-         RXDat_Pack[Rece_Length-1] = receivedData;
-         USART_ClearITPendingBit(USART1,USART_IT_RXNE);
-         if(receivedData == 0x21)
-         {
-             printf("RXLen=%d\r\n",Rece_Length);
-             for(i = 0;i<Rece_Length;i++)
-             {
-                 printf("RXDat_Pack[%d] = %c\r\n",i,RXDat_Pack[i]);
-             }
-             USART_PID_Adjust(0,RXDat_Pack);
-             memset(RXDat_Pack,0,sizeof(RXDat_Pack));
-             Rece_Length = 0;
-         }
-     }
- }
+ /* USART1_IRQHandler 已移至 main.c (K230 摄像头追踪数据解析) */
```

---

## 6. User/stm32f10x_it.c — 局部修改

```diff
- void SysTick_Handler(void)
- {
- }
+ /* SysTick_Handler 已移至 main.c (10kHz 步进脉冲生成) */
```

---

## 7. Project.uvprojx — 局部修改

```diff
  (Hardware组文件列表末尾)
+             <File>
+               <FileName>Gimbal.c</FileName>
+               <FileType>1</FileType>
+               <FilePath>.\Hardware\Gimbal.c</FilePath>
+             </File>
+             <File>
+               <FileName>Gimbal.h</FileName>
+               <FileType>5</FileType>
+               <FilePath>.\Hardware\Gimbal.h</FilePath>
+             </File>
+             <File>
+               <FileName>IIC.c</FileName>
+               ...
+             </File>
+             <File>
+               <FileName>LED.c</FileName>
+               ...
+             </File>
```

---

## 数据流总结

```
K230 摄像头                    STM32F103
┌──────────────┐              ┌──────────────────────┐
│ 采集图像      │              │                      │
│ 矩形检测      │              │  USART1 RX中断       │
│ (全图/ROI)   │              │  Cam_ParseByte()     │
│      ↓        │              │      ↓               │
│ α-β 滤波器   │   UART      │  GimbalTracker       │
│ 位置+速度估计 │ ──────────→ │  Update()            │
│ 预测下一帧    │  115200bps   │      ↓               │
│      ↓        │  10字节/帧   │  MPU6050 FeedGyro() │
│ send_tracking │              │  (角速度前馈叠加)    │
│ _data()      │              │      ↓               │
└──────────────┘              │  GimbalTracker       │
                              │  Execute()           │
                              │  (PD控制+限位)       │
                              │      ↓               │
                              │  Gimbal_SetSteps()   │
                              │  (写入步进队列)      │
                              │      ↓               │
                              │  SysTick 10kHz ISR   │
                              │  (后台发脉冲)        │
                              └──────────────────────┘