import time, os, sys
import math
import cv_lite
from media.sensor import *
from media.display import *
from media.media import *
from machine import Pin
from machine import UART
from machine import FPIOA

# ==================== 屏幕与摄像头初始化 ====================
lcd_width = 800
lcd_height = 480

# 初始化摄像头: 物理分辨率1280x960, 实际处理分辨率304x224以提速
sensor = Sensor(width=1280, height=960)
sensor.reset()
sensor.set_framesize(width=304, height=224)
sensor.set_pixformat(Sensor.RGB565)

# 初始化ST7701 LCD显示屏 (800x480)
Display.init(Display.ST7701, width=lcd_width, height=lcd_height, to_ide=True)
MediaManager.init()
sensor.run()

# ==================== UART 初始化 ====================
# IO3=TX(必须配置,否则UART外设不启动), IO4=RX(接收STM32陀螺仪+状态数据)
print("[INIT] Configuring UART...")
try:
    fpioa = FPIOA()
    fpioa.set_function(3, fpioa.UART1_TXD)  # TX 必须配置, 否则UART外设可能不启动
    fpioa.set_function(4, fpioa.UART1_RXD)  # RX 接收STM32陀螺仪数据
    uart = UART(UART.UART1, baudrate=115200,
                bits=UART.EIGHTBITS, parity=UART.PARITY_NONE, stop=UART.STOPBITS_ONE)
    uart_ok = True
    print("[INIT] UART OK (IO3_TX IO4_RX, 115200bps)")
except Exception as e:
    uart_ok = False
    uart = None
    print("[INIT] UART FAILED: %s" % e)

# ==================== 陀螺仪前馈 ====================
# 小车转弯时, 将gyro_z角速度换算为画面X轴补偿量加到PID输入, 绕过视觉延迟
FEEDFORWARD_GAIN = 0.05           # gyro_z→像素偏移转换系数, 需根据实际转弯速度标定
FF_DECAY = 0.3                   # 前馈衰减系数: 转弯结束后每帧乘此系数平滑归零
                                  # 入弯时直接跟踪gyro_z(物理信号已平滑, 无需额外EMA)

# ==================== UART 协议常量 (STM32→K230) ====================
GYRO_HEADER   = 0xAA              # 帧头1
GYRO_HEADER2  = 0x55              # 帧头2
GYRO_TAIL     = 0x0D              # 帧尾
GYRO_PKT_LEN  = 11                # 包长度: AA 55 + gyro(6B) + car_state(1B) + xor + 0D

# ==================== 矩形检测参数 (cv_lite) ====================
canny_thresh1      = 0             # Canny低阈值
canny_thresh2      = 80            # Canny高阈值
approx_epsilon     = 0.04          # 轮廓近似精度(越小越精确)
area_min_ratio     = 0.02          # 最小面积比例
max_angle_cos      = 0.4           # 最大角度余弦(矩形直角判定)
gaussian_blur_size = 3             # 高斯模糊核大小

# 面积过滤 (绝对值)
MIN_AREA = 2000
MAX_AREA = 60000
SCREEN_WIDTH = 400
SCREEN_HEIGHT = 240
SCREEN_AREA = SCREEN_WIDTH * SCREEN_HEIGHT
MIN_AREA_RATIO = 0.010
MAX_AREA_RATIO = 0.8

# 矩形长宽比过滤
MIN_ASPECT_RATIO = 0.4
MAX_ASPECT_RATIO = 2.0
BLACK_THRESHOLD = (0, 80)

# ==================== 步进电机硬件引脚 ====================
PIN_EN1  = 20     # X轴(Pan)使能
PIN_DIR1 = 19     # X轴方向
PIN_ST1  = 42     # X轴脉冲
PIN_EN2  = 60     # Y轴(Tilt)使能
PIN_DIR2 = 33     # Y轴方向
PIN_ST2  = 43     # Y轴脉冲
PIN_KEY  = 21     # 按键
PIN_LASER = 18    # 激光

# 步进电机参数 (1.8°步距角, 32细分)
STEP_ANGLE = 1.8
MICROSTEP = 32
DEGREE_PER_STEP = STEP_ANGLE / MICROSTEP    # 每步 = 0.05625°

# 脉冲时序
STEP_PULSE_MS = 1          # 脉冲高电平持续时间(ms备用)
STEP_INTERVAL_MS = 0       # 步间隔(0=全速)
STEP_HIGH_LOOPS = 150        # 脉冲高电平最小延时(过大拖慢响应, 设5=安全又快速)
STEP_LOW_LOOPS  = 150       # 脉冲低电平最小延时(Python自身10~20μs开销已充当天热延时)

# ==================== 云台PID参数 ====================
GIMBAL_KP = 0.34                # 比例增益: 像素偏移→步进步数
GIMBAL_KI = 0.025              # 积分增益: 消除稳态误差
GIMBAL_KD = -0.025             # 微分增益(负值=阻尼): 抑制超调振荡
MAX_SPEED = 5000               # 每帧最大步进步数
MAX_ACCEL = 800                # 每帧最大速度变化量(加速度限制)
DEAD_ZONE = 1                  # 死区(像素): 偏移<1不修正
INTEGRAL_MAX = 80              # 积分上限(防饱和)
INTEGRAL_MIN = -80             # 积分下限

# ==================== 目标跟踪参数 ====================
DETECTION_ALPHA = 0.8          # 检测置信度EMA平滑系数(越大响应越快)
CONFIDENCE_THRESHOLD = 0.3     # 进入跟踪状态的置信度阈值
CONFIDENCE_LOST_THRESHOLD = 0.1 # 退出跟踪状态的置信度阈值(迟滞)
POSITION_ALPHA = 0.6           # 目标位置EMA平滑系数
PREDICTION_FRAMES = 1          # 目标丢失后预测帧数(用速度外推)
PREDICTION_DECAY = 0.8         # 预测衰减系数(<1逐步趋向0)
TRACK_ENTER_THRESHOLD = 1      # 进入跟踪需连续检测帧数
TRACK_EXIT_THRESHOLD = 8       # 退出跟踪需连续丢失帧数(迟滞防闪烁)

# ==================== 软限位与超时 ====================
MAX_POSITION_X = 9999999       # Pan最大位置(步)
MIN_POSITION_X = -9999999      # Pan最小位置(步)
MAX_POSITION_Y = 80000         # Tilt最大位置(步)
MIN_POSITION_Y = -80000        # Tilt最小位置(步)

AUTO_DISABLE_TIMEOUT = 100000000  # 无目标超时后自动关电机(ms)
PRINT_INTERVAL = 20000000         # 状态打印间隔(ms)
last_print_time = 0

# ==================== 扫描模式参数 ====================
SCAN_STEPS_PER_FRAME = 50      # 每帧扫描步数
SCAN_INTERVAL_MS = 1           # 扫描步间隔(ms)
STEPS_PER_360 = 3200           # 360°总步数 (360 / 0.05625° * 2 因为要双向)
SCAN_TIMEOUT_MS = 15000        # 扫描超时重新开始(ms)

# ==================== 工具函数 ====================
# 计算两点欧氏距离
# 计算点集中心坐标
# 获取当前有效的面积过滤范围[MN_AREA~MAX_AREA 与比例范围的交集]
def calculate_distance(p1, p2):
    return math.sqrt((p2[0] - p1[0])**2 + (p2[1] - p1[1])**2)

def calculate_center(points):
    """四角算术均值中心(斜视角有透视偏差, 仅用做fallback)"""
    if not points:
        return (0, 0)
    return (sum(p[0] for p in points)/len(points), sum(p[1] for p in points)/len(points))

def diagonal_intersection(corners):
    """对角线交点: 透视投影下=矩形真实中心的正确投影
       解决了斜视角时近大远小导致的中心偏移问题
       corners须为4个角点(顺时针或逆时针)"""
    if len(corners) != 4:
        return calculate_center(corners)
    # 对角线 p0-p2 与 p1-p3
    x1, y1 = corners[0]
    x2, y2 = corners[2]
    x3, y3 = corners[1]
    x4, y4 = corners[3]
    denom = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4)
    if abs(denom) < 1e-6:
        return calculate_center(corners)  # 近似平行则回退
    px = ((x1*y2 - y1*x2)*(x3 - x4) - (x1 - x2)*(x3*y4 - y3*x4)) / denom
    py = ((x1*y2 - y1*x2)*(y3 - y4) - (y1 - y2)*(x3*y4 - y3*x4)) / denom
    return (px, py)

def get_effective_area_limits():
    min_a = max(MIN_AREA, int(SCREEN_AREA * MIN_AREA_RATIO))
    max_a = min(MAX_AREA, int(SCREEN_AREA * MAX_AREA_RATIO))
    return min_a, max_a

def sort_corners(corners):
    """四个角点按极角排序(顺时针), 左上角为起点"""
    center = calculate_center(corners)
    sorted_corners = sorted(corners, key=lambda p: math.atan2(p[1]-center[1], p[0]-center[0]))
    left_top = min(sorted_corners, key=lambda p: p[0]+p[1])
    idx = sorted_corners.index(left_top)
    return sorted_corners[idx:] + sorted_corners[:idx]

def is_valid_rect(corners, area_override=None):
    """矩形有效性校验: 对边比例、面积、长宽比三重过滤"""
    # 对边长度比例检查 (平行边应接近)
    edges = [calculate_distance(corners[i], corners[(i+1)%4]) for i in range(4)]
    ratio1 = edges[0] / max(edges[2], 0.1)
    ratio2 = edges[1] / max(edges[3], 0.1)
    valid_ratio = 0.3 < ratio1 < 3 and 0.3 < ratio2 < 3

    # 多边形面积 (叉积法)
    area = 0
    for i in range(4):
        x1, y1 = corners[i]
        x2, y2 = corners[(i+1)%4]
        area += x1*y2 - x2*y1
    area = abs(area) / 2

    min_a, max_a = area_override if area_override else get_effective_area_limits()
    valid_area = min_a < area < max_a

    # 长宽比检查
    width = max(p[0] for p in corners) - min(p[0] for p in corners)
    height = max(p[1] for p in corners) - min(p[1] for p in corners)
    aspect = width / max(height, 0.1)
    valid_aspect = MIN_ASPECT_RATIO < aspect < MAX_ASPECT_RATIO

    return valid_ratio and valid_area and valid_aspect, area

def detect_rectangle(img, image_shape):
    """检测矩形目标(双层嵌套矩形=外框+内框)
       返回: (found, cx, cy, outer_corners, outer_area, inner_corners, inner_area)"""
    gray_img = img.to_grayscale()
    img_np = gray_img.to_numpy_ref()
    rects = cv_lite.grayscale_find_rectangles_with_corners(
        image_shape, img_np,
        canny_thresh1, canny_thresh2,
        approx_epsilon, area_min_ratio,
        max_angle_cos, gaussian_blur_size
    )

    min_a, max_a = get_effective_area_limits()
    valid_rects = []

    for rect in rects:
        x, y, w, h = rect[0], rect[1], rect[2], rect[3]
        rough_area = w * h
        if not (min_a < rough_area < max_a):
            continue
        corners = [(rect[4], rect[5]), (rect[6], rect[7]), (rect[8], rect[9]), (rect[10], rect[11])]
        valid, precise_area = is_valid_rect(corners, area_override=(min_a, max_a))
        if valid:
            sorted_corners = sort_corners(corners)
            center = diagonal_intersection(sorted_corners)  # 对角交点=透视不变中心
            valid_rects.append({
                'rect': (x, y, w, h),
                'corners': sorted_corners,
                'area': precise_area,
                'center': center,
                'cx': center[0],
                'cy': center[1]
            })

    if not valid_rects:
        return False, 0, 0, [], 0, None, 0

    # 按面积降序, 优先选最大矩形
    valid_rects.sort(key=lambda r: r['area'], reverse=True)

    # 寻找嵌套矩形对(外框包含内框): 面积比0.2~0.95且中心接近
    best_pair = None
    best_score = 0
    # 嵌套检测: 遍历所有矩形对, 找到外框包含内框的最优配对
    for i, outer in enumerate(valid_rects):
        for j, inner in enumerate(valid_rects):
            if i == j:
                continue
            # 计算矩形边界框
            outer_min_x = min(p[0] for p in outer['corners'])
            outer_max_x = max(p[0] for p in outer['corners'])
            outer_min_y = min(p[1] for p in outer['corners'])
            outer_max_y = max(p[1] for p in outer['corners'])
            inner_min_x = min(p[0] for p in inner['corners'])
            inner_max_x = max(p[0] for p in inner['corners'])
            inner_min_y = min(p[1] for p in inner['corners'])
            inner_max_y = max(p[1] for p in inner['corners'])
            tolerance = 2
            is_nested = (inner_min_x >= outer_min_x - tolerance and
                         inner_max_x <= outer_max_x + tolerance and
                         inner_min_y >= outer_min_y - tolerance and
                         inner_max_y <= outer_max_y + tolerance)
            if is_nested:
                area_ratio = inner['area'] / outer['area']
                if 0.2 < area_ratio < 0.95:
                    ratio_score = 1.0 - abs(area_ratio - 0.6)
                    score = outer['area'] * (0.5 + 0.5 * ratio_score)
                    if score > best_score:
                        best_score = score
                        best_pair = (outer, inner)

    if best_pair:
        # 有嵌套矩形: 取外框和内框中心的均值作为追踪点(更稳定)
        outer, inner = best_pair
        combined_cx = (outer['cx'] + inner['cx']) / 2
        combined_cy = (outer['cy'] + inner['cy']) / 2
        return True, combined_cx, combined_cy, outer['corners'], outer['area'], inner['corners'], inner['area']
    else:
        # 无嵌套: 直接用最大矩形的中心
        best = valid_rects[0]
        return True, best['cx'], best['cy'], best['corners'], best['area'], None, 0

# ==================== UART 陀螺仪数据解析 ====================

class GyroParser:
    """解析 STM32 发来的 11 字节数据包(陀螺仪 + 小车状态)
       协议: AA 55 gx_hi gx_lo gy_hi gy_lo gz_hi gz_lo car_state xor 0D
       car_state: 0=POST_TURN, 1=FOLLOW, 2=PRE_TURN, 3=TURN, 4=MID_PAUSE, 0xFF=IDLE"""
    def __init__(self):
        self.buf = bytearray(16)
        self.idx = 0
        self.synced = False
        self.gx = 0
        self.gy = 0
        self.gz = 0
        self.car_state = 0xFF
        self.updated = False

    def feed(self, byte):
        """逐字节喂入, 状态机解析完整数据包"""
        # 阶段1: 同步 — 寻找 AA 55 帧头
        if not self.synced:
            if self.idx == 0 and byte == GYRO_HEADER:
                self.buf[0] = byte
                self.idx = 1
            elif self.idx == 1 and byte == GYRO_HEADER2:
                self.buf[1] = byte
                self.idx = 2
                self.synced = True
            else:
                self.idx = 0
            return

        # 阶段2: 收包 — 将剩余字节填入buf
        if self.idx < GYRO_PKT_LEN:
            self.buf[self.idx] = byte
            self.idx += 1

        # 阶段3: 校验+解析 — 包收完后验证帧尾和XOR
        if self.idx >= GYRO_PKT_LEN:
            if self.buf[GYRO_PKT_LEN - 1] == GYRO_TAIL:      # 帧尾匹配
                xor = 0
                for i in range(GYRO_PKT_LEN - 2):             # 计算所有数据字节异或
                    xor ^= self.buf[i]
                if xor == self.buf[GYRO_PKT_LEN - 2]:         # XOR校验通过
                    # 解析陀螺仪三轴 (大端int16 → 带符号Python int)
                    self.gx = int((self.buf[2] << 8) | self.buf[3])
                    if self.gx > 32767: self.gx -= 65536
                    self.gy = int((self.buf[4] << 8) | self.buf[5])
                    if self.gy > 32767: self.gy -= 65536
                    self.gz = int((self.buf[6] << 8) | self.buf[7])
                    if self.gz > 32767: self.gz -= 65536
                    self.car_state = self.buf[8]               # 小车状态(单字节)
                    self.updated = True
            # 无论校验是否通过都重置, 等待下一帧
            self.idx = 0
            self.synced = False

    def read_uart(self):
        """读取UART缓冲区内所有字节并喂入解析器(非阻塞)"""
        if not uart_ok:
            return
        try:
            while uart.any():
                data = uart.read()
                if data:
                    for b in data:
                        self.feed(b)
        except Exception:
            pass  # 单帧传输错误静默忽略, 不影响追踪

# ==================== 步进电机类 ====================
# 控制单个步进电机: 使能→方向→脉冲 三步走
class StepperMotor:
    def __init__(self, en_pin, dir_pin, step_pin, name="Motor"):
        self.name = name
        self.en = Pin(en_pin, Pin.OUT, value=0)          # 使能脚(高电平有效)
        self.dir = Pin(dir_pin, Pin.OUT, value=0)         # 方向脚(1=正转)
        self.step = Pin(step_pin, Pin.OUT, value=0)       # 脉冲脚(上升沿触发)
        self.position = 0                                  # 当前位置(步)
        self.enabled = False
        self.last_move_time = time.ticks_ms()              # 最后移动时间, 用于自动关电机

    def enable(self):
        """使能电机驱动"""
        if not self.enabled:
            self.en.value(1)
            self.enabled = True

    def disable(self):
        """关闭电机驱动(省电/防发热)"""
        if self.enabled:
            self.en.value(0)
            self.enabled = False

    def set_direction(self, direction):
        """设置方向: >0正转, <=0反转"""
        self.dir.value(1 if direction > 0 else 0)

    def step_once(self):
        """单步脉冲: 高→忙等→低→忙等, 产生一个完整脉冲"""
        self.step.value(1)
        for _ in range(STEP_HIGH_LOOPS): pass
        self.step.value(0)
        for _ in range(STEP_LOW_LOOPS): pass
        self.position += 1 if self.dir.value() else -1
        self.last_move_time = time.ticks_ms()

    def move_steps(self, steps, min_limit, max_limit, interval_ms=None):
        """移动N步(带软限位), 可选步间隔(用于扫描等需控速场景)"""
        if steps == 0:
            return 0
        # 软限位检查
        future_pos = self.position + steps
        if future_pos > max_limit and steps > 0:
            steps = max(0, max_limit - self.position)
        elif future_pos < min_limit and steps < 0:
            steps = min(0, min_limit - self.position)
        if steps == 0:
            return 0
        self.enable()
        self.set_direction(steps)
        steps_abs = abs(steps)
        wait_ms = interval_ms if interval_ms is not None else STEP_INTERVAL_MS
        for i in range(steps_abs):
            self.step_once()
            if i < steps_abs - 1:
                time.sleep_ms(wait_ms)
        return steps

    def move_steps_fast(self, steps, min_limit, max_limit):
        """全速移动N步: 无步间延时, 内联脉冲(跳过step_once减少函数调用开销)"""
        if steps == 0:
            return 0
        # 软限位检查
        future_pos = self.position + steps
        if future_pos > max_limit and steps > 0:
            steps = max(0, max_limit - self.position)
        elif future_pos < min_limit and steps < 0:
            steps = min(0, min_limit - self.position)
        if steps == 0:
            return 0
        self.enable()
        self.set_direction(steps)
        steps_abs = abs(steps)
        # 内联脉冲循环(比step_once快, 用于PID高速响应)
        for i in range(steps_abs):
            self.step.value(1)
            for _ in range(STEP_HIGH_LOOPS): pass
            self.step.value(0)
            for _ in range(STEP_LOW_LOOPS): pass
        self.position += steps if self.dir.value() else -steps
        self.last_move_time = time.ticks_ms()
        return steps

# ==================== 云台PID控制器 ====================
# 核心追踪控制器: 视觉检测→坐标滤波→PID控制→步进电机执行
# 信号链路: 摄像头 → 矩形检测 → EMA平滑 → PID(位置环) → 速度限幅 → S曲线 → 步进电机
class GimbalController:
    def __init__(self, motor_x, motor_y):
        self.motor_x = motor_x
        self.motor_y = motor_y
        self.debug = True
        self.target_visible = False

        # PID状态变量 (X/Pan轴)
        self.vx = 0                     # 当前速度(步/帧)
        self.last_ex = 0                # 上一帧误差
        self.integral_x = 0             # 积分累加值
        # PID状态变量 (Y/Tilt轴)
        self.vy = 0
        self.last_ey = 0
        self.integral_y = 0

        # 目标跟踪滤波
        self.confidence = 0.0           # 检测置信度(EMA平滑, 0~1)
        self.smooth_cx = 0.0            # 目标中心X(EMA滤波后)
        self.smooth_cy = 0.0            # 目标中心Y(EMA滤波后)
        self.last_valid_cx = 0.0        # 上一帧有效位置X(用于速度估算)
        self.last_valid_cy = 0.0        # 上一帧有效位置Y
        self.velocity_x = 0.0           # 目标运动速度X(像素/帧)
        self.velocity_y = 0.0           # 目标运动速度Y(像素/帧)
        self.prediction_count = 0       # 连续预测帧计数(丢失后外推)
        self.is_tracking = False        # 是否处于跟踪状态

        # 陀螺仪前馈: 小车转弯时, gyro_z→画面X偏移(绕过视觉延迟~100ms)
        self.gyro_z_bias = 0.0          # 陀螺仪Z轴零偏
        self.gyro_x_bias = 0.0          # 陀螺仪X轴零偏
        self.gyro_gz = 0                # 最新gyro_z原始值
        self.gyro_gx = 0                # 最新gyro_x原始值
        self.ff_smooth = 0.0            # 前馈EMA平滑值: 转弯结束后缓缓归零防回弹

        self.has_locked_once = False    # 是否曾经稳定锁定过(用于激光控制)

    def _pid_control(self, offset, last_offset, v_curr, integral):
        """增量式PID速度控制(位置环→速度→加速度限制→最终步数)
           输入: 当前偏移量, 上帧偏移, 当前速度, 积分值
           返回: (本帧步数, 当前偏移, 新积分值)"""
        e = offset
        de = e - last_offset                                   # 误差微分(变化率)
        # 积分: 死区内衰减, 死区外累加(防饱和)
        if abs(e) > DEAD_ZONE:
            integral += e
        else:
            integral = int(integral * 0.9)                     # 死区内积分缓慢泄漏
        if integral > INTEGRAL_MAX:
            integral = INTEGRAL_MAX
        elif integral < INTEGRAL_MIN:
            integral = INTEGRAL_MIN
        # PID计算目标速度
        v_target = GIMBAL_KP * e + GIMBAL_KI * integral + GIMBAL_KD * de
        # 加速度限幅(防突变)
        dv = v_target - v_curr
        if dv > MAX_ACCEL:
            dv = MAX_ACCEL
        elif dv < -MAX_ACCEL:
            dv = -MAX_ACCEL
        v_new = v_curr + dv
        v_new = max(-MAX_SPEED, min(MAX_SPEED, v_new))         # 速度限幅
        # 死区内速度归零(防抖动)
        if abs(e) <= DEAD_ZONE and abs(v_new) <= 2:
            v_new = 0
            integral = int(integral * 0.5)                     # 归零时积分半衰
        return int(v_new), e, integral

    def feed_gyro(self, gx, gz, car_state=None):
        """接收最新陀螺仪原始值和小车状态（由主循环每帧调用）
           car_state: 3=TURN 时启用陀螺仪前馈, 其他状态立即停止"""
        self.gyro_gx = gx
        self.gyro_gz = gz
        if car_state is not None:
            self.car_state = car_state

    def calibrate_gyro(self, gx, gz):
        """设置陀螺仪零偏（静止状态校准）"""
        self.gyro_z_bias = float(gz)
        self.gyro_x_bias = float(gx)

    def update(self, raw_offset_x, raw_offset_y, raw_cx=None, raw_cy=None, rect_found=False):
        """核心更新: 每帧调用, 完成检测→滤波→预测→前馈→PID→电机执行全链路
           返回 (offset_x, offset_y) 或 (None, None)"""

        # ====== 第1步: 置信度EMA平滑 ======
        if rect_found and raw_cx is not None:
            self.confidence = DETECTION_ALPHA * 1.0 + (1 - DETECTION_ALPHA) * self.confidence
        else:
            self.confidence = DETECTION_ALPHA * 0.0 + (1 - DETECTION_ALPHA) * self.confidence
        self.confidence = max(0.0, min(1.0, self.confidence))

        # ====== 第2步: 位置EMA滤波 + 速度估算 + 丢失预测 ======
        if rect_found and raw_cx is not None:
            # 检测到目标: EMA平滑位置
            if self.last_valid_cx == 0 and self.last_valid_cy == 0:
                self.smooth_cx = raw_cx                           # 首帧直接赋值
                self.smooth_cy = raw_cy
            else:
                self.smooth_cx = POSITION_ALPHA * raw_cx + (1 - POSITION_ALPHA) * self.smooth_cx
                self.smooth_cy = POSITION_ALPHA * raw_cy + (1 - POSITION_ALPHA) * self.smooth_cy
            # 估算目标运动速度(用于丢失后预测)
            self.velocity_x = self.smooth_cx - self.last_valid_cx
            self.velocity_y = self.smooth_cy - self.last_valid_cy
            self.last_valid_cx = self.smooth_cx
            self.last_valid_cy = self.smooth_cy
            self.prediction_count = 0                             # 重置预测计数
            offset_x = int(self.smooth_cx - screen_center_x)      # 偏移=目标位置-画面中心
            offset_y = int(self.smooth_cy - screen_center_y)
        else:
            # 未检测到目标: 用速度外推位置(短暂丢失可维持跟踪)
            self.prediction_count += 1
            if self.prediction_count <= PREDICTION_FRAMES and self.last_valid_cx != 0:
                decay = PREDICTION_DECAY ** self.prediction_count  # 衰减指数
                pred_cx = self.last_valid_cx + self.velocity_x * decay * self.prediction_count
                pred_cy = self.last_valid_cy + self.velocity_y * decay * self.prediction_count
                self.smooth_cx = pred_cx
                self.smooth_cy = pred_cy
                offset_x = int(pred_cx - screen_center_x)
                offset_y = int(pred_cy - screen_center_y)
            else:
                offset_x = None
                offset_y = None

        # ====== 第3步: 陀螺仪前馈补偿(入弯瞬跟, 出弯缓降) ======
        if offset_x is not None:
            gyro_z = self.gyro_gz - self.gyro_z_bias
            if hasattr(self, 'car_state') and self.car_state == 3:
                # 转弯中: 直接跟踪gyro_z(物理信号自带惯性已平滑), 零延迟响应
                self.ff_smooth = gyro_z * FEEDFORWARD_GAIN
            else:
                # 转弯结束: 每帧衰减, 给视觉PID约100~200ms平滑接管窗口
                self.ff_smooth *= FF_DECAY
            if abs(self.ff_smooth) > 0.5:
                offset_x = int(offset_x + int(self.ff_smooth))

        # ====== 第4步: 跟踪状态机(滞回比较, 防闪跳) ======
        prev_tracking = self.is_tracking
        if not self.is_tracking:
            # 未跟踪→跟踪: 置信度超过阈值且当前帧检测到目标
            if self.confidence >= CONFIDENCE_THRESHOLD and rect_found:
                self.is_tracking = True
        else:
            # 跟踪→丢失: 置信度低于丢失阈值且预测已耗尽(多帧确认, 非单帧闪失)
            if self.confidence < CONFIDENCE_LOST_THRESHOLD and self.prediction_count > TRACK_EXIT_THRESHOLD:
                self.is_tracking = False

        # ====== 第5步: 非跟踪状态→惯性滑行归零 ======
        if not self.is_tracking or offset_x is None or offset_y is None:
            self.target_visible = False
            # 速度快速衰减(刹车): 每帧减半
            self.vx = int(self.vx * 0.5)
            self.vy = int(self.vy * 0.5)
            if abs(self.vx) < 1: self.vx = 0
            if abs(self.vy) < 1: self.vy = 0
            # 积分快速泄漏
            self.integral_x = int(self.integral_x * 0.3)
            self.integral_y = int(self.integral_y * 0.3)
            # 执行衰减后的速度
            if self.vx != 0:
                self.motor_x.move_steps_fast(self.vx, MIN_POSITION_X, MAX_POSITION_X)
            if self.vy != 0:
                self.motor_y.move_steps_fast(self.vy, MIN_POSITION_Y, MAX_POSITION_Y)
            self._check_auto_disable()
            return None, None

        # ====== 第6步: 跟踪状态→首次锁定标记 ======
        self.target_visible = True
        if abs(offset_x) <= DEAD_ZONE and abs(offset_y) <= DEAD_ZONE and \
           abs(self.vx) <= 2 and abs(self.vy) <= 2 and not self.has_locked_once:
            self.has_locked_once = True     # 首次稳定在死区内=已锁定, 之后激光长亮
            print("[GIMBAL] First stable lock achieved! Laser will stay ON in TRACK mode.")

        # ====== 第7步: PID位置环→速度→步数 ======
        steps_x, self.last_ex, self.integral_x = self._pid_control(
            offset_x, self.last_ex, self.vx, self.integral_x)
        steps_y, self.last_ey, self.integral_y = self._pid_control(
            offset_y, self.last_ey, self.vy, self.integral_y)
        self.vx = steps_x
        self.vy = steps_y

        if self.debug and (steps_x != 0 or steps_y != 0):
            print("[GIMBAL] offset=({},{}) steps=({},{}) conf={:.2f} pred={}".format(
                offset_x, offset_y, steps_x, steps_y, self.confidence, self.prediction_count))

        # ====== 第8步: 电机执行 ======
        if steps_x != 0:
            self.motor_x.move_steps_fast(steps_x, MIN_POSITION_X, MAX_POSITION_X)
        if steps_y != 0:
            self.motor_y.move_steps_fast(steps_y, MIN_POSITION_Y, MAX_POSITION_Y)

        return offset_x, offset_y

    def reset_tracking(self):
        """完全重置追踪状态(按键切换模式时调用): 清空所有滤波/积分/预测"""
        self.confidence = 0.0
        self.smooth_cx = 0.0
        self.smooth_cy = 0.0
        self.last_valid_cx = 0.0
        self.last_valid_cy = 0.0
        self.velocity_x = 0.0
        self.velocity_y = 0.0
        self.prediction_count = 0
        self.is_tracking = False
        self.integral_x = 0
        self.integral_y = 0
        self.vx = 0
        self.vy = 0
        self.last_ex = 0
        self.last_ey = 0
        self.ff_smooth = 0.0            # 前馈平滑值也清零
        self.has_locked_once = False

    def _check_auto_disable(self):
        """两轴均超时空闲则自动关闭电机(省电防发热)"""
        current = time.ticks_ms()
        x_idle = time.ticks_diff(current, self.motor_x.last_move_time) > AUTO_DISABLE_TIMEOUT
        y_idle = time.ticks_diff(current, self.motor_y.last_move_time) > AUTO_DISABLE_TIMEOUT
        if x_idle and y_idle:
            if self.motor_x.enabled or self.motor_y.enabled:
                print("[GIMBAL] Target lost, auto-disable motors")
            self.motor_x.disable()
            self.motor_y.disable()

    def get_status_text(self):
        """用于OLED/LCD的状态字符串"""
        status = "LOCK" if self.target_visible else "LOST"
        lock_flag = "Y" if self.has_locked_once else "N"
        return "Gimbal X:{} Y:{} [{}] conf={:.2f} locked={}".format(
            self.motor_x.position, self.motor_y.position, status, self.confidence, lock_flag)

# ==================== 激光控制 ====================
# 首次稳定锁定后激光长亮, 模式切换时关闭
laser_active = False

def laser_init():
    """初始化激光引脚, 默认关闭"""
    pin = Pin(PIN_LASER, Pin.OUT, value=0)
    print("[LASER] Init pin {}, default OFF".format(PIN_LASER))
    return pin

def set_laser(state, laser_pin):
    """设置激光开关(带去重): True=开, False=关"""
    global laser_active
    if state == laser_active:
        return
    laser_active = state
    if laser_pin:
        laser_pin.value(1 if state else 0)
    print("[LASER] {}".format("ON" if state else "OFF"))

# ==================== 硬件初始化 ====================
key = Pin(PIN_KEY, Pin.IN, Pin.PULL_UP)                     # 按键(内部上拉, 按下=低电平)
laser_pin = laser_init()

# 创建电机实例和控制器
motor_pan = StepperMotor(PIN_EN1, PIN_DIR1, PIN_ST1, "Pan")   # 水平旋转电机
motor_tilt = StepperMotor(PIN_EN2, PIN_DIR2, PIN_ST2, "Tilt") # 垂直俯仰电机
gimbal = GimbalController(motor_pan, motor_tilt)
gyro_parser = GyroParser()

# ====== 自检 ======
print("[INIT] Self-test starting...")
print("[INIT] Self-test: H+ 5 steps...")
motor_pan.move_steps(5, MIN_POSITION_X, MAX_POSITION_X)
time.sleep_ms(200)
print("[INIT] Self-test: H- 5 steps...")
motor_pan.move_steps(-5, MIN_POSITION_X, MAX_POSITION_X)
time.sleep_ms(200)
print("[INIT] Self-test: V+ 5 steps...")
motor_tilt.move_steps(5, MIN_POSITION_Y, MAX_POSITION_Y)
time.sleep_ms(200)
print("[INIT] Self-test complete.")
motor_pan.disable()
motor_tilt.disable()

# ==================== 陀螺仪被动校准 ====================
# 启动后收集STM32发来的前100帧gyro数据, 取均值作为零偏
# 5秒超时: 无数据则跳过校准(bias=0)
print("[INIT] Waiting for MPU6050 data from STM32 (passive calibration, timeout 5s)...")
calib_samples = 0
calib_gx_sum = 0
calib_gz_sum = 0
gyro_calibrated = False
calib_start_ts = time.ticks_ms()
CALIB_TIMEOUT_MS = 5000

def try_calibrate_gyro():
    """尝试陀螺仪校准(非阻塞, 每帧调用直到完成)
       收集前100帧数据求均值作为零偏, 5秒无数据超时跳过"""
    global calib_samples, calib_gx_sum, calib_gz_sum, gyro_calibrated
    if gyro_calibrated:
        return
    if time.ticks_diff(time.ticks_ms(), calib_start_ts) > CALIB_TIMEOUT_MS:
        gyro_calibrated = True
        print("[INIT] Gyro calib TIMEOUT! Using bias=0 (no STM32 data?)")
        return
    gyro_parser.read_uart()
    if gyro_parser.updated:
        gyro_parser.updated = False
        calib_gx_sum += gyro_parser.gx
        calib_gz_sum += gyro_parser.gz
        calib_samples += 1
        if calib_samples >= 100:
            gimbal.calibrate_gyro(calib_gx_sum / calib_samples, calib_gz_sum / calib_samples)
            gyro_calibrated = True
            print("[INIT] MPU6050 calibrated! bias_gx=%d bias_gz=%d" % (
                int(gimbal.gyro_x_bias), int(gimbal.gyro_z_bias)))

# ==================== 状态打印函数 ====================
def format_timestamp(t):
    """格式化时间戳: YYYY-MM-DD HH:MM:SS"""
    return f"{t[0]}-{t[1]:02d}-{t[2]:02d} {t[3]:02d}:{t[4]:02d}:{t[5]:02d}"

def print_system_info(offset_x, offset_y, fps, gimbal, mode_text):
    """定时打印系统状态(偏移/帧率/电机位置/锁定状态)"""
    global last_print_time
    now = time.ticks_ms()
    if now - last_print_time < PRINT_INTERVAL:
        return
    ts = format_timestamp(time.localtime())
    info = f"[{ts}] Mode:{mode_text} | "
    if offset_x is None or offset_y is None:
        info += "No target | "
    else:
        info += f"Offset:({offset_x},{offset_y}) | "
    info += f"FPS:{fps:.1f} | " if fps and not math.isinf(fps) else "FPS:-- | "
    info += gimbal.get_status_text()
    print(info)
    last_print_time = now

# ==================== 主循环 ====================
clock = time.clock()
image_shape = [sensor.height(), sensor.width()]

# 三种工作模式
MODE_IDLE  = 0   # 待机: 不追踪, 不扫描, 画面显示十字准星
MODE_SCAN  = 1   # 扫描: Pan轴旋转360°寻找目标, 找到后自动切TRACK
MODE_TRACK = 2   # 追踪: 锁定目标持续跟随, 丢失后返回SCAN

current_mode = MODE_TRACK   # 默认启动即追踪

# 按键状态(硬件去抖)
key_press_count = 0
last_key_state = 1                    # 上拉, 默认高电平
key_debounce_time = 0
KEY_DEBOUNCE_MS = 300                 # 去抖时间

# 扫描状态
scan_start_time = 0
scan_total_steps = 0
scan_direction = 1                    # 1=正向, -1=反向
scan_origin = False                   # 是否从追踪模式跳转来(用于丢失后回切)

consecutive_found = 0
consecutive_lost = 0

screen_center_x = sensor.width() / 2   # 画面中心X(152)
screen_center_y = sensor.height() / 2  # 画面中心Y(112)

print("[INIT] All hardware OK, entering main loop...")
print("[INIT] 系统启动，默认进入追踪模式...")
print("[INIT] 按键切换: 1次→待机 | 2次→扫描 | 之后→待机")

try:
    while True:
        os.exitpoint()
        clock.tick()                          # 帧计时开始
        img = sensor.snapshot()               # 采集一帧图像
        now_ms = time.ticks_ms()

        # ====== 陀螺仪校准 (非阻塞, 前100帧或5秒超时) ======
        if not gyro_calibrated:
            try_calibrate_gyro()

        # ====== 读取UART: 陀螺仪+小车状态(25Hz) ======
        if uart_ok:
            gyro_parser.read_uart()
            if gyro_parser.updated:
                gyro_parser.updated = False
                gimbal.feed_gyro(gyro_parser.gx, gyro_parser.gz, gyro_parser.car_state)

        # ====== 按键处理(下降沿+去抖) ======
        current_key_state = key.value()
        if last_key_state == 1 and current_key_state == 0:       # 下降沿触发
            if time.ticks_diff(now_ms, key_debounce_time) > KEY_DEBOUNCE_MS:
                key_press_count += 1
                key_debounce_time = now_ms
                scan_origin = False
                consecutive_found = 0
                consecutive_lost = 0
                gimbal.reset_tracking()

                if key_press_count == 1:
                    # 第1次按键→待机
                    print(f"[KEY] Pressed {key_press_count} time(s). Switch to IDLE.")
                    current_mode = MODE_IDLE
                    set_laser(False, laser_pin)
                    motor_pan.disable()
                    motor_tilt.disable()
                elif key_press_count == 2:
                    # 第2次按键→循环360°扫描
                    print(f"[KEY] Pressed {key_press_count} time(s). Starting 360 SCAN (loop).")
                    current_mode = MODE_SCAN
                    set_laser(False, laser_pin)
                    scan_start_time = now_ms
                    scan_total_steps = 0
                    scan_direction = 1
                    motor_pan.enable()
                    motor_tilt.enable()
                else:
                    # 之后→待机(循环)
                    print(f"[KEY] Pressed {key_press_count} time(s). Stay in IDLE.")
                    current_mode = MODE_IDLE
                    set_laser(False, laser_pin)
                    motor_pan.disable()
                    motor_tilt.disable()
        last_key_state = current_key_state

        offset_x = None
        offset_y = None
        target_valid = False

        # ====== 模式1: IDLE 待机 ======
        if current_mode == MODE_IDLE:
            set_laser(False, laser_pin)
            img.draw_cross(int(sensor.width()/2), int(sensor.height()/2), size=15, color=(0,0,255), thickness=2)
            Display.show_image(img, x=round((lcd_width-sensor.width())/2), y=round((lcd_height-sensor.height())/2))
            continue

        # ====== 模式2: SCAN 扫描 ======
        elif current_mode == MODE_SCAN:
            set_laser(False, laser_pin)
            # 超时重启扫描周期
            if time.ticks_diff(now_ms, scan_start_time) > SCAN_TIMEOUT_MS:
                print("[SCAN] Timeout! Restarting scan cycle...")
                scan_start_time = now_ms
                scan_total_steps = 0

            # 扫描中同样检测矩形(检测到即切追踪)
            rect_found, rc_x, rc_y, outer_corners, outer_area, inner_corners, inner_area = detect_rectangle(img, image_shape)

            if rect_found:
                print(f"[SCAN] Target found at ({rc_x:.1f}, {rc_y:.1f}) outer_area={outer_area}, inner_area={inner_area}! Switch to TRACK.")
                current_mode = MODE_TRACK
                scan_origin = True    # 标记从扫描来, 丢失后可回切
                consecutive_found = TRACK_ENTER_THRESHOLD
                consecutive_lost = 0
                gimbal.target_visible = True
                continue

            # Pan轴旋转扫描
            steps_this_frame = SCAN_STEPS_PER_FRAME * scan_direction
            actual_steps = motor_pan.move_steps(steps_this_frame, MIN_POSITION_X, MAX_POSITION_X, interval_ms=SCAN_INTERVAL_MS)
            scan_total_steps += actual_steps
            if abs(scan_total_steps) >= STEPS_PER_360:
                print("[SCAN] 360 complete. Restarting scan cycle...")
                scan_total_steps = 0

            img.draw_cross(int(sensor.width()/2), int(sensor.height()/2), size=15, color=(255,0,0), thickness=2)

        # ====== 模式3: TRACK 追踪 ======
        elif current_mode == MODE_TRACK:
            # 矩形检测
            rect_found, rc_x, rc_y, outer_corners, outer_area, inner_corners, inner_area = detect_rectangle(img, image_shape)

            raw_cx = rc_x if rect_found else None
            raw_cy = rc_y if rect_found else None
            # 核心: GimbalController.update() 完成滤波→预测→前馈→PID→电机全链路
            result_offset = gimbal.update(None, None, raw_cx=raw_cx, raw_cy=raw_cy, rect_found=rect_found)

            if result_offset[0] is not None:
                offset_x = result_offset[0]
                offset_y = result_offset[1]
                target_valid = True

            # ====== OSD绘制: 矩形框+角点+中心十字 ======
            if rect_found and outer_corners:
                # 外框: 红色线条+红色圆角点
                for i in range(4):
                    x1, y1 = outer_corners[i]
                    x2, y2 = outer_corners[(i+1)%4]
                    img.draw_line(x1, y1, x2, y2, color=(255,0,0), thickness=3)
                for p in outer_corners:
                    img.draw_circle(p[0], p[1], 6, color=(255,0,0), thickness=2)
                # 内框: 绿色线条+绿色圆角点
                if inner_corners:
                    for i in range(4):
                        x1, y1 = inner_corners[i]
                        x2, y2 = inner_corners[(i+1)%4]
                        img.draw_line(x1, y1, x2, y2, color=(0,255,0), thickness=2)
                    for p in inner_corners:
                        img.draw_circle(p[0], p[1], 4, color=(0,255,0), thickness=2)
                # 预测位置: 蓝色十字(丢失后外推的虚拟位置)
                if gimbal.prediction_count > 0:
                    img.draw_cross(int(gimbal.smooth_cx), int(gimbal.smooth_cy), size=10, color=(0,0,255), thickness=1)
                # 当前检测中心: 黄色十字
                img.draw_cross(int(rc_x), int(rc_y), size=14, color=(255,255,0), thickness=3)
                # 外框对角线交点(透视不变中心): 红色小十字
                outer_center = diagonal_intersection(outer_corners)
                img.draw_cross(int(outer_center[0]), int(outer_center[1]), size=8, color=(255,0,0), thickness=1)
                # 内框对角线交点: 绿色小十字
                if inner_corners:
                    inner_center = diagonal_intersection(inner_corners)
                    img.draw_cross(int(inner_center[0]), int(inner_center[1]), size=8, color=(0,255,0), thickness=1)

            # ====== 激光: 首次锁定后长亮 ======
            if gimbal.has_locked_once and not laser_active:
                set_laser(True, laser_pin)

            # ====== 丢失目标→返回扫描 ======
            if not gimbal.is_tracking and gimbal.prediction_count > TRACK_EXIT_THRESHOLD:
                if scan_origin:    # 仅从扫描跳转来的才回切(避免IDLE时误触发)
                    print(f"[TRACK] Target lost! Return to SCAN.")
                    current_mode = MODE_SCAN
                    set_laser(False, laser_pin)
                    gimbal.reset_tracking()
                    scan_start_time = now_ms
                    scan_total_steps = 0
                    scan_origin = False
                    consecutive_lost = 0
                    consecutive_found = 0
                    continue

        # ====== 显示: LCD输出+FPS ======
        fps = clock.fps()
        img.draw_cross(int(sensor.width()/2), int(sensor.height()/2), size=15, color=(0,0,255), thickness=2)
        mode_text = {MODE_IDLE: "IDLE", MODE_SCAN: "SCAN", MODE_TRACK: "TRACK"}[current_mode]
        print_system_info(offset_x if current_mode == MODE_TRACK and target_valid else None,
                         offset_y if current_mode == MODE_TRACK and target_valid else None,
                         fps, gimbal, mode_text)
        Display.show_image(img, x=round((lcd_width-sensor.width())/2), y=round((lcd_height-sensor.height())/2))

except Exception as e:
    # 异常捕获: 打印错误信息(不崩溃, 方便调试)
    print(f"Error: {e}")
    import sys
    sys.print_exception(e)
finally:
    # 退出清理: 关激光, 关电机, 关摄像头, 关显示器
    print("Shutting down...")
    set_laser(False, laser_pin)
    if 'motor_pan' in dir():
        motor_pan.disable()
    if 'motor_tilt' in dir():
        motor_tilt.disable()
    if 'sensor' in dir():
        sensor.stop()
    Display.deinit()
    MediaManager.deinit()
    print("Shutdown complete.")
