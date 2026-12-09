# config.py - chân GPIO và hằng số, ánh xạ 1:1 từ Mouse_MAKER_2026/config.h.
# Giữ nguyên tên hằng số của bản C++ (bỏ tiền tố #define) để dễ đối chiếu.
# Chỉ giữ những hằng số mà bản MicroPython dùng tới.

# ==================== ESP-NOW TELEMETRY (telem.py) ====================
TELEMETRY_ENABLE = True
TELEM_FORWARD_LOG = True        # Log text cũng gửi lên HMI (tab Robot log, logs/robot.log).
TELEM_USE_BROADCAST = False     # False = unicast tới TELEM_GATEWAY_MAC (có ACK + gửi lại).
TELEM_GATEWAY_MAC = b"\xFC\xE8\xC0\x74\x7F\x38"   # MAC gateway (HMI hiển thị khi kết nối).
TELEM_WIFI_CHANNEL = 1          # Phải trùng WIFI_CHANNEL của gateway.
TELEM_TX_POWER_DBM = 8.5        # Như WIFI_POWER_8_5dBm của bản C++.
TELEMETRY_PERIOD_MS = 50        # PacketTelemetry trong lúc đi thẳng / quay (20 Hz).
TELEM_IDLE_MAP_MS = 1000        # Robot rảnh: gửi lại PacketMapState mỗi 1 s.
TELEM_IDLE_PATH_MS = 5000       # Robot rảnh: gửi lại PacketPath mỗi 5 s.
TELEM_TX_QUEUE_LEN = 8          # Số gói map/path chờ gửi.
TELEM_LOG_RING_BYTES = 8192     # Log chờ gửi (quá thì bỏ, không chờ).
TELEM_MAX_INFLIGHT = 4          # Gói ESP-NOW đã gửi mà chưa có phản hồi; đủ thì đợi lần sau (send() không chặn).
LOG_USB = True                  # In log ra cổng USB (REPL). Tắt để vòng lặp nhanh hơn khi không cắm USB.

# ==================== PIN CONFIGURATION ====================
C1_LEFT = 18
C2_LEFT = 19
C1_RIGHT = 4
C2_RIGHT = 5

# TB6612
PWMA = 25
AIN2 = 27
AIN1 = 26
STBY = 14
BIN1 = 12
BIN2 = 13
PWMB = 23
MOTOR_PWM_FREQ = 1000           # analogWrite() của Arduino-ESP32 2.0.x: 1 kHz, 8 bit.

# Nút nhấn (INPUT_PULLUP, nhấn = 0)
BUTTON_1 = 16
BUTTON_2 = 17

# MPU (SPI mode 3, 1 MHz)
MPU_SCK = 22
MPU_MOSI = 21
MPU_MISO = 33
MPU_CS = 15
MPU_SPI_ID = 2                  # VSPI; chân đi qua GPIO matrix nên chọn chân tự do.

# IR: IR_1 trái, IR_2 chéo trái, IR_3 trước, IR_4 chéo phải, IR_5 phải
IR_PINS = (36, 39, 34, 35, 32)
IR_1, IR_2, IR_3, IR_4, IR_5 = 0, 1, 2, 3, 4   # Chỉ số trong IR_PINS.

# Encoder: số xung trung bình để nhảy 1 chế độ khi xoay bánh.
MODE_ENCODER_COUNTS_PER_STEP = 40
# Bộ đếm phần cứng PCNT (machine.Encoder) đếm theo chiều chuẩn của nó; bản C++
# đếm trong ISR. Nếu đẩy robot tiến mà số đếm giảm, đổi dấu ở đây (xem hw_check.py).
ENC_LEFT_SIGN = -1
ENC_RIGHT_SIGN = 1
ENC_FORCE_IRQ = False           # True: bỏ PCNT, đếm bằng ngắt Pin như bản C++.

# Bánh xe (motion.h): bán kính 1.025 cm, 406 xung/vòng.
WHEEL_RADIUS_CM = 1.025
COUNTS_PER_REV = 406.0
CM_PER_COUNT = 2.0 * WHEEL_RADIUS_CM * 3.14159 / COUNTS_PER_REV

# ==================== MPU ====================
MPU_GYRO_CONFIG_VALUE = 0x10    # +/-1000 dps
MPU_GYRO_LSB_PER_DPS = 32.8
MPU_DLPF_CFG = 3                # ~41 Hz
MPU_CALIBRATION_SAMPLES = 300
MPU_GYRO_FILTER_ALPHA = 0.25
MPU_INTEGRATE_RAW_RATE = True
MPU_YAW_SIGN = 1.0
MPU_YAW_SCALE = 1.0048
YAW_PID_KP = 2.0
YAW_PID_KI = 0.0
YAW_PID_KD = 0.15
YAW_PID_ENTER_HOLD_DEG = 1.2
YAW_PID_EXIT_HOLD_DEG = 2.5
YAW_PID_SETTLE_RATE_DPS = 3.0
YAW_PID_MIN_PWM = 45
YAW_PID_MAX_PWM = 140
YAW_PWM_SLEW_PER_SECOND = 900.0

# ==================== MODES ====================
MODE_IDLE = 0
MODE_EXPLORE = 1
MODE_FAST_RUN = 2
MODE_YAW_HOLD = 3
MODE_GYRO_TEST = 4
MODE_STRAIGHT_TEST = 5
MODE_VELOCITY_TEST = 6
MODE_TURN_TEST = 7
MODE_IR_TEST = 8
MODE_WALL_TEST = 9
MODE_LAST = MODE_WALL_TEST
MODE_NAMES = ("idle", "map exploration", "fast run", "MPU heading hold", "gyro test, motors off",
              "straight line, gyro only", "straight, speed profile + gyro", "turn in place, gyro",
              "IR sensor test, motors off", "straight in corridor, IR + gyro")
GYRO_TEST_PRINT_MS = 200

# Mode 5 / 6 / 9 (bản MicroPython chạy bằng bộ điều khiển v2, xem modes.py)
STRAIGHT_TEST_DIST_CM = 96.0
VEL_TEST_DIST_CM = 48.0
VEL_TEST_MAX_SPEED = 40.0
VEL_TEST_ACCEL = 40.0
WALL_TEST_DIST_CM = 71.6
WALL_TEST_MAX_SPEED = 30.0
WALL_TEST_ACCEL = 40.0

# Bộ điều khiển dùng chung (mode 5/6, motion v2)
STRAIGHT_YAW_KP = 3.0
STRAIGHT_YAW_KI = 2.0
STRAIGHT_YAW_KD = 0.08
STRAIGHT_YAW_I_MAX_PWM = 20.0
STRAIGHT_YAW_MAX_CORR = 40.0
VEL_TEST_MIN_SPEED = 1.0
VEL_CONTROL_PERIOD_US = 5000    # 200 Hz. Nếu log báo nhiều "late" thì tăng lên 8000-10000.
VEL_FF_KS = 9.0
VEL_FF_KV = 3.6
VEL_FF_KA = 0.2
VEL_POS_KP = 40.0
VEL_POS_KD = 1.5
VEL_WHEEL_BALANCE = 0.017
VEL_START_BOOST_PWM = 15.0
VEL_START_BOOST_COUNTS = 4
VEL_START_BOOST_MAX_MS = 300

# Hand trigger
HAND_TRIGGER_RAW = 2000
HAND_RELEASE_RAW = 1800
HAND_COVER_MS = 80
HAND_RELEASE_MS = 150
HAND_RELEASE_TIMEOUT_MS = 5000
HAND_START_DELAY_MS = 500
HAND_WAIT_PRINT_MS = 1000

# Quay tại chỗ (mode 7 / v2)
TURN_TEST_ANGLE_DEG = 90.0
TURN_TEST_MIN_RATE = 5.0
TURN_TRACK_CM = 8.7
TURN_FF_KS = 12.0
TURN_FF_KV = VEL_FF_KV
TURN_FF_KA = VEL_FF_KA
TURN_KP = 4.0
TURN_KD = 0.10
TURN_TEST_MAX_PWM = 200.0
TURN_KI = 200.0
TURN_I_MAX_PWM = 60.0
TURN_TEST_SETTLE_MS = 400
TURN_DONE_DPS = 5.0
TURN_TEST_TIMEOUT_MS = 4000

# Mode 8
IR_TEST_PRINT_MS = 250
IR_SNAPSHOT_SAMPLES = 64
IR_SNAPSHOT_MAX = 40

# Bảng lệch tâm hành lang (mê cung 17.9 cm, đo ở mode 8)
WALL_TABLE_OFFSETS_CM = (-3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0)
WALL_TABLE_IR1 = (3073.0, 2427.0, 1909.0, 1476.0, 1226.0, 1084.0, 982.0)
WALL_TABLE_IR5 = (888.0, 1006.0, 1189.0, 1507.0, 1994.0, 2485.0, 3084.0)
WALL_CENTRE_BIAS_CM = 0.0
WALL_LEFT_MIN_RAW = 500
WALL_RIGHT_MIN_RAW = 450
WALL_FRONT_STOP_RAW = 3400
WALL_IR_SAMPLES = 4
WALL_YAW_CM_PER_DEG = 0.13
WALL_KP = 3.0
WALL_OBS_BW_PER_CM = 0.125
WALL_MAX_CORR_DEG = 5.0
WALL_GATE_CM = 0.8
WALL_GATE_GROW_PER_CM = 0.05
WALL_REACQUIRE_CM = 2.0
WALL_RELOCK_CM = 5.0
WALL_BLEND_IN_CM = 3.0

# ==================== MOTION V2 ====================
V2_STRAIGHT_SPEED = 30.0
V2_STRAIGHT_ACCEL = 40.0
V2_STRAIGHT_SETTLE_MS = 150
V2_FAST_SETTLE_MS = 50
V2_SIDE_IR_AHEAD_CM = 3.2
V2_RUNREAD_SIDE_FROM_END_CM = 10.0
V2_RUNREAD_SIDE_TO_END_CM = 7.0
V2_RUNREAD_FRONT_FROM_END_CM = 7.0
V2_RUNREAD_FRONT_TO_END_CM = 6.0
V2_CONT_ENABLE = True
V2_CONT_LEFT_RAW = 700
V2_CONT_RIGHT_RAW = 700
V2_CONT_FRONT_RAW = 380
V2_CONT_DECEL = 100.0
V2_CONT_CHECK_FROM_END_CM = 4.0
V2_CONT_CHECK_TO_END_CM = 3.0
V2_CONT_CHECK_RAW = 600
V2_CONT_EMERGENCY_DECEL = 150.0
V2_CONT_LOG_MAX = 20
V2_CONT_LATE_FROM_END_CM = 1.2
V2_CONT_LATE_TO_END_CM = 0.4
V2_CONT_LATE_RAW = 800
V2_MAX_PWM = 240.0
V2_BRAKE_MS = 50
V2_MOVE_TIMEOUT_MS = 5000
V2_TURN_RATE = 360.0
V2_TURN_ACCEL = 2000.0
V2_TURN_DONE_HOLD_MS = 40
V2_TURN_DONE_DEG = 2.0
V2_REF_MIN_BOTH_PCT = 70
V2_REF_GAIN = 0.3
V2_REF_MAX_DEG = 3.0
V2_LEARN_MAX_DEG = 1.5
V2_LEARN_FADE_CM = 10.0
V2_UTURN_LEFT = True

# Cua (đường cong 90 độ)
V2_CURVE_RAMP_FRAC = 0.25
V2_CURVE_EXPLORE_RADIUS_CM = 6.0
V2_CURVE_EXPLORE_SPEED = 25.0
V2_CURVE_FRONT_FROM_END_CM = 8.0
V2_CURVE_FRONT_TO_END_CM = 7.0
V2_CURVE_TIMEOUT_MS = 2000

# ==================== MAZE / ROBOT ====================
MAZE_SIZE = 33
MAP_VERSION = 0x20260306
CELL_LEN_CM = 17.9
NORTH, EAST, SOUTH, WEST = 0, 1, 2, 3
FAST_START_HEADING = EAST

V2_CURVE_FAST_RADIUS_CM = CELL_LEN_CM * 0.5
V2_CURVE_FAST_SPEED = 30.0
V2_START_FROM_BACK_WALL = True
V2_WALL_THICKNESS_CM = 1.2
V2_REAR_TO_AXLE_CM = 3.5
V2_START_TRIM_CM = -0.9
V2_START_EXTRA_CM = CELL_LEN_CM * 0.5 - V2_WALL_THICKNESS_CM * 0.5 - V2_REAR_TO_AXLE_CM + V2_START_TRIM_CM
V2_FAST_SPEED = 50.0
V2_FAST_ACCEL = 150.0

# Nhận tường khi đứng ở tâm ô (raw ADC)
WALL_DETECT_LEFT_RAW = 500
WALL_DETECT_RIGHT_RAW = 450
WALL_DETECT_FRONT_RAW = 1000
WALL_DETECT_SAMPLES = 16

# Bảng ADC -> khoảng cách (adc.h)
ADC_TABLE_RAW = (3800, 2500, 1500, 900, 600, 400, 200)
ADC_TABLE_CM = (2, 4, 6, 8, 10, 15, 20)

# Điểm đầu / đích (toạ độ mảng maze[33][33])
GOAL_X1, GOAL_Y1 = 1, 1          # Ô xuất phát (1,1)
GOAL_X2, GOAL_Y2 = 15, 15        # Ô đích (8,8)
ENABLE_LOAD_FROM_FLASH = True

# Tệp lưu trên flash (thay cho Preferences/NVS)
MAP_FILE = "maze.bin"
MODE_FILE = "mode.txt"
