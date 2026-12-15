// ============================================================================
// globals.h —— 全工程共享声明中心（跨模块变量与函数）
//
// 职责:
//   在 ESP-IDF 下每个 .cpp 都是独立编译单元（TU），模块间无法自动共享全局量。
//   本头文件集中声明所有跨模块使用的 extern 变量与函数原型，并包含公共基础头
//   （vector/quaternion/lpf/pid/board_config）。
//
// 关键逻辑:
//   按功能分组声明：时间与状态 / 控制 / 电机 / IMU / 姿态估计 / 遥控 / 电池 /
//   LED / 安全 / 日志 / 参数 / CLI / 时间 / 工具 / WiFi / MAVLink / Web RC / 遥测。
//   各分组的"定义"分散在对应 .cpp 中（如 controlRoll 定义在 main.cpp，
//   mode 定义在 control.cpp），此处仅做 extern 声明。
//
// 输入/输出:
//   纯声明，无运行时行为。包含顺序有讲究：必须在 board_config.h 之前使用其宏的
//   地方已在文件内处理（WIFI_ENABLED/WEB_RC_ENABLED 由 board_config.h 推导）。
//
// 边界情况与潜在风险:
//   - 这里是"全局可变状态"的集合，多任务（HTTP/ESP-NOW 回调）与主循环并发访问时
//     没有同步机制，属工程已知的设计取舍。
//   - 部分宏（如 ALTHOLD_HOVER_THRUST、VBAT_* 阈值）集中定义在此，改阈值时注意
//     是否与 safety.cpp / led.cpp 中的判断逻辑保持一致。
//   - extern 变量若无对应定义会导致链接错误；新增全局量须同时改本文件与定义处。
//   - WIFI_ENABLED / WEB_RC_ENABLED 未定义时回退到 board_config.h 的板级开关。
// ============================================================================

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "vector.h"       // Vector：三维向量
#include "quaternion.h"   // Quaternion：姿态四元数
#include "lpf.h"          // LowPassFilter / KalmanFilter：滤波器
#include "pid.h"          // PID：控制器
#include "board_config.h" // 板级引脚与功能开关配置

// 重力加速度常数（约 9.81 m/s²，定义在 util.cpp）
extern const float ONE_G;

// 悬停油门（0~1 推力标度）：失控保护 descend() 切入 AUTO 时的推力上限，
// 之后按 descendTime 线性递减到 0。原值 0.5f（50%），现改为 0.7f（70%）
#define ALTHOLD_HOVER_THRUST 0.7f

// ============================================================
// 功能开关（来自 board_config.h，编译期确定）
// ============================================================
#ifndef WIFI_ENABLED
#define WIFI_ENABLED BOARD_WIFI_ENABLED
#endif
#ifndef WEB_RC_ENABLED
#define WEB_RC_ENABLED BOARD_WEB_RC_ENABLED
#endif

// ============================================================
// 飞行模式常量（定义在 control.cpp）
// ============================================================
extern const int RAW, ACRO, STAB, ALTHOLD, AUTO;

// ============================================================
// 核心时间与状态（定义在 main.cpp）
// ============================================================
extern float t;        // 当前步进时刻，单位秒（自启动以来的单调时间）
extern float dt;       // 距上一步的时间差，单位秒
extern float loopRate; // 主循环实际运行频率，单位 Hz

extern float controlRoll, controlPitch, controlYaw, controlThrottle; // 飞手输入，范围 [-1, 1]
extern float controlMode;         // 模式通道归一化值
extern Vector gyro;               // 陀螺仪角速度（rad/s，已校准）
extern Vector acc;                // 加速度计加速度（m/s²，已校准）
extern Vector rates;              // 低通滤波后的角速率，rad/s
extern Quaternion attitude;       // 估计出的姿态四元数
extern bool landed;               // 是否已落地且静止

// ============================================================
// 控制（定义在 control.cpp）
// ============================================================
extern int mode;                  // 当前飞行模式（RAW/ACRO/STAB/ALTHOLD/AUTO）
extern bool armed;                // 是否已解锁（true = 允许输出到电机）
extern int flightModes[3];        // 模式通道三档对应的飞行模式
extern PID rollRatePID, pitchRatePID, yawRatePID; // 角速率环 PID（内环）
extern PID rollPID, pitchPID, yawPID;             // 姿态环 PID（外环）
extern Vector maxRate;            // 各轴最大角速率，rad/s
extern float tiltMax;             // 自稳模式最大倾角，rad
extern Quaternion attitudeTarget; // 目标姿态
extern Vector ratesTarget;        // 目标角速率
extern Vector ratesExtra;         // 额外角速率指令（前馈项）
extern Vector torqueTarget;       // 目标力矩
extern float thrustTarget;        // 目标推力（0~1）
extern float hoverThrustEst; // ALTHOLD 学习到的悬停推力（NAN=未激活，定高时有效）
extern float altHoldP, altHoldI, altHoldRateMax, altHoldDeadband; // ALTHOLD 定高参数
extern float motThrMin;           // 电机最小推力对应的油门下限
extern float motThrMax;           // 电机最大推力对应的油门上限
extern float trimRoll;            // 横滚配平
extern float trimPitch;           // 俯仰配平

void control();               // 控制主入口（每个控制周期调用一次）
void interpretControls();     // 解析遥控输入 → 目标姿态/推力
void controlAltitude();       // 定高环（ALTHOLD）
void controlAttitude();       // 姿态环
void controlRates();          // 角速率环
void controlTorque();         // 力矩输出（PID → torqueTarget）
#if WEB_RC_ENABLED
void interpretWebRC();        // 解析网页遥控输入
#endif

const char* getModeName();    // 返回当前模式名称字符串

// ============================================================
// 电机（定义在 motors.cpp）
// ============================================================
extern const int MOTOR_REAR_LEFT, MOTOR_REAR_RIGHT, MOTOR_FRONT_RIGHT, MOTOR_FRONT_LEFT; // 四路电机索引
extern float motors[4];       // 四路电机输出（0~1）
extern int motorPins[4];      // 四路电机 GPIO 引脚
extern int pwmFrequency, pwmResolution, pwmStop, pwmMin, pwmMax; // PWM 频率/分辨率/停止值/最小/最大占空

void setupMotors();           // 初始化电机 PWM
void sendMotors();            // 把 motors[] 写入 PWM 输出
bool motorsActive();          // 是否正在输出（用于 landed 判定等）
void testMotor(int n);        // 测试单个电机（CLI 命令用）

// ============================================================
// IMU（定义在 imu.cpp）
// ============================================================
extern bool imuOK;            // IMU 是否初始化成功（false 时禁止解锁）
extern Vector imuRotation;    // IMU 安装旋转（传感器坐标系 → 机体坐标系）
extern Vector accBias;        // 加速度计零偏（m/s²）
extern Vector accScale;       // 加速度计比例因子
extern Vector gyroBias;       // 陀螺仪静态零偏（rad/s，上电/CLI 标定得到）
// 陀螺仪零偏在线微调量（rad/s）：仅在"未解锁 + 连续 1s 角速度低于阈值"时更新，
// 用于跟踪温漂。绝不能用无条件低通跟踪角速度再相减——那等价于高通，会把真实
// 转动当零偏吃掉（详见 imu.cpp 中 gyroBiasTrim 的历史教训注释）。
extern Vector gyroBiasTrim;

void setupIMU();              // 初始化 IMU（SPI + 配置 + 识别 + 上电陀螺零偏标定）
void configureIMU();          // 配置 IMU 并校验 WHO_AM_I
void readIMU();               // 读一帧 IMU 数据并校准，写入全局 gyro/acc
void calibrateGyroOnce();     // 陀螺仪一次性零偏标定（阻塞约 1s，需静置）
void calibrateAccel();        // 加速度计标定（仅水平静置，阻塞约 3s，现由 ca1 调用）
void calibrateAccel6();       // 加速度计六面标定（交互式，6 面约 1 分钟，解 bias+scale，ca 调用）
void calibrateAccelOnce();    // 加速度计标定（不等待 3s，供上电自动流程）
void resetGyroBiasTracker();  // 复位在线零偏微调（由控制任务执行，避免跨任务写多字结构）
void setImuPlot(bool on);     // 开/关 IMU 串口调试绘图（VOFA+ FireWater，默认关闭；开启后地面 50Hz、解锁后 10Hz）
bool getImuPlot();            // 查询 IMU 串口调试绘图开关状态
void setImuTrace(bool on);    // 开/关 IMU 串口可读遥测（默认关闭，开启后 5Hz 一行）
bool getImuTrace();           // 查询 IMU 串口可读遥测开关状态
void printIMUCalibration();   // 打印 IMU 标定值（零偏/微调/比例）
void printIMUInfo();          // 打印 IMU 状态与一帧原始读数
void measureVibration(int seconds); // 振动自检（阻塞 N 秒），输出 4 行摘要并存入 /vib.txt
const char* getVibReport();   // 最近一次振动自检的文本报告（供 GET /vib.txt）

// ============================================================
// 姿态估计（定义在 estimate.cpp）
// ============================================================
extern float accWeight;           // 加速度计对姿态的修正权重（落地/电机停时）
extern float accWeightInFlight;   // 飞行中加速度计修正权重（更小，只消慢漂）
extern float levelWeight;         // 水平修正权重（0 = 关闭）
extern float levelMaxTilt;        // 水平修正允许的最大倾角
extern float levelGateThreshold;  // 杆量门控阈值（杆量越大越不修正）
extern float levelBiasGain;       // 陀螺零偏在线学习增益（0 = 关闭）
extern Vector levelGyroBias;      // 在线学习的陀螺零偏
extern LowPassFilter<Vector> ratesFilter; // 角速率低通滤波器
extern float velZ; // 估计的垂直速度（m/s，向上为正，无高度参考的近似值）

void estimate();       // 估计主入口（每控制周期调用一次）
void applyGyro();      // 陀螺积分更新姿态
void applyAcc();       // 加速度计修正姿态（仅落地静止时）
void applyLevel();     // 水平修正（默认权重为 0，即关闭）
void estimateVelZ();   // 垂直速度估计

// ============================================================
// 遥控接收机（定义在 rc.cpp）
// ============================================================
extern int rcProtocol;        // 遥控协议（0=SBUS 已实现；1=CRSF 未实现，setupRC 会回退到 0）
extern int rcBaud;            // 串口波特率（仅 CRSF 用；SBUS 固定 100000）
extern int rcInverted;        // SBUS 反相开关（1=RX 内部取反，标准接收机需要）
extern int rcTxPin;           // 发送引脚
extern int rcRxPin;           // 接收引脚
extern uint16_t channels[16]; // 原始通道值
// 当前控制源"最近一次有效输入"的时刻（s，与 t 同域）。由 control.cpp 的
// selectControlSource() 按选中的源写入（物理=physRCLastUpdate / 网页=webRCLastUpdate/1000 /
// MAVLink=mavRCLastUpdate），rcLossFailsafe() 用 t - controlTime 判超时。
// 三路 setter 不再各自乱写它，否则"实际控制源"和"最新到达的源"会张冠李戴。
extern float controlTime;     // 最近一次收到遥控数据的时间（用于失控判断）
extern float channelZero[16]; // 各通道中位（参数 RC_MID_*）
extern float channelMax[16];  // 各通道满量程（参数 RC_MAX_*）；最小值按 2*mid-max 推导
extern float rollChannel, pitchChannel, throttleChannel, yawChannel, modeChannel; // 归一化后的各通道

void setupRC();               // 初始化遥控串口
bool readRC();                // 读取并解析遥控数据（返回本次是否收到合法帧）
void normalizeRC();           // 原始通道 → 归一化暂存量（写入 physRoll/Pitch/Yaw/Throttle/Mode）
void calibrateRC();           // 遥控标定（10s 实测行程，需上锁状态）
bool rcSignalOK();            // 是否有"活的"物理遥控信号（诊断用）
void printRCCalibration();    // 打印遥控标定值与收帧统计

// ============================================================
// 控制源暂存输入与仲裁（多源遥控）
// ============================================================
// 三路输入（物理遥控 / 网页遥控 / MAVLink）**都不再直接写** controlRoll/Pitch/Yaw/Throttle，
// 而是各写各的暂存变量 + 时间戳；唯一写 control* 的地方是
// application/control.cpp 的 selectControlSource()，每个控制周期在 interpretControls() 之前
// 按 物理 > 网页 > MAVLink 的优先级选一个源。
// 这样做的原因：此前三路"谁最后写谁生效"，物理遥控与网页遥控会互相踩杆量，
// 只能靠打印一句"物理遥控优先"自我安慰，实际没有任何仲裁。
//
// phys*：物理遥控（rc.cpp 的 normalizeRC() 写），已归一化到 [-1,1] / 油门 [0,1]
extern float physRoll, physPitch, physYaw, physThrottle;
extern float physRCMode;         // 模式通道归一化值（接收机没接则 NAN，仲裁时原样写回 controlMode）
extern float physRCLastUpdate;   // 最近一次收到合法物理遥控帧的时刻（s，与 t 同一时基）
// mav*：MAVLink MANUAL_CONTROL（mavlink.cpp 写），语义与 phys* 完全一致。
// 定义为无条件存在（WIFI 关闭时恒不再更新 → 时间戳过期 → 永不被选中），
// 这样仲裁函数不必为 mav 再加一层编译开关。
extern float mavRoll, mavPitch, mavYaw, mavThrottle;
extern float mavRCLastUpdate;    // 最近一次收到 MANUAL_CONTROL 的时刻（s）

// ============================================================
// 电池（定义在 battery.cpp）
// ============================================================
extern float batteryVoltage;  // 当前电池电压（V）

void updateBatteryVoltage();  // 刷新电池电压
float readBatteryVoltage();   // 读取电池电压

// 电池阈值
#define VBAT_WARN_THRESHOLD     3.5f  // 电压告警阈值（V）
#define VBAT_LOW_THRESHOLD      3.3f  // 电压偏低阈值
#define VBAT_CRITICAL_THRESHOLD 3.0f  // 电压危险阈值
#define VBAT_ABSENT_THRESHOLD   0.5f  // 判定"未接电池"的阈值
#define BATTERY_FLYING_THRUST_MIN    0.15f // 判定"正在飞行"的最小推力（迟滞上限：超过它才进入"在飞"状态）
#define BATTERY_LANDED_THRUST_MAX    0.05f // 推力低于此值才认为已落地（与上一条构成迟滞，避免收油下降时被误判成地面）
#define BATTERY_ACTION_DEBOUNCE_TIME  0.9f // 电池保护动作去抖时间（s）

// ============================================================
// LED（定义在 led.cpp）
// ============================================================
void setupLED();              // 初始化 LED
void setLED(bool on);         // 直接点亮/熄灭
void blinkLED();              // 闪烁
bool batteryAlertActive();    // 是否存在电池告警
bool ledAlertActive();        // 是否存在 LED 告警
void updateLED();             // 按系统状态刷新 LED

// ============================================================
// 安全 / 失控保护（定义在 safety.cpp）
// ============================================================
extern bool isInverted;       // 是否处于倒飞状态
extern float rcLossTimeout;   // 遥控失联超时时间（s）
extern float descendTime;     // 受控下降耗时（s）
#define ARM_THROTTLE_LIMIT 0.05f  // 解锁时允许的最大油门（防止带油门解锁直接弹射），canArm() 统一使用

void failsafe();              // 汇总触发各类失控保护
void rcLossFailsafe();        // 遥控丢失保护
void descend();               // 受控下降
void autoFailsafe();          // 自动模式失败保护
void invertedFailsafe();      // 倒飞保护
void batteryFailsafe();       // 电池保护
// 统一解锁门禁：CLI / MAVLink / 网页按钮 / 摇杆手势**全部**必须走这里，
// 不允许任何一条路径自己写一套检查（历史上就是分叉导致 MAVLink 解锁不查 IMU 和电量）。
bool canArm();                // 当前是否允许解锁（armed 已置位时返回 true，幂等）
const char* armBlockReason(); // 最近一次 canArm() 失败的原因（静态缓冲，可直接 print/回显）
#if WEB_RC_ENABLED
void webRCLossFailsafe();     // 网页遥控丢失保护
#endif

// ============================================================
// 日志（定义在 log.cpp）
// ============================================================
extern Vector attitudeEuler;       // 姿态欧拉角（供日志）
extern Vector attitudeTargetEuler; // 目标姿态欧拉角（供日志）

void prepareLogData();  // 准备一帧日志数据
void logData();         // 记录日志
void printLogHeader();  // 打印日志表头
void printLogData();    // 打印日志数据（全部，环形顺序）
void printLogTail(int rows); // 打印最近 rows 行（时间顺序，事故现场分析用）
int  buildLogBrief(char* out, int cap, int rows); // 精简摘要文本（供网址 /log.txt 手机查看）

// ============================================================
// 参数系统（定义在 parameters.cpp）
// ============================================================
struct Parameter;       // 前向声明（完整定义在 parameters.cpp）

void setupParameters();  // 初始化参数系统
int parametersCount();   // 参数总数
const char* getParameterName(int index); // 按下标取参数名
float getParameter(int index);           // 按下标取值
float getParameter(const char* name);    // 按名字取值
bool setParameter(const char* name, const float value); // 按名字设值
void syncParameters();   // 同步参数到 NVS
void printParameters();  // 打印全部参数
void resetParameters();  // 恢复默认参数

// ============================================================
// FreeRTOS 任务同步（定义在 application/freertos_demo.cpp，多任务架构的共享保护）
// ============================================================
// 保护"控制目标块"（attitudeTarget/ratesTarget/ratesExtra/thrustTarget/armed）：
//   控制任务在 control() 全程持有，MAVLink SET_ATTITUDE_TARGET 写入前持有。
//   其余单字长共享量（controlRoll 等 float、mode、batteryVoltage）为对齐 32bit
//   访问，ESP32 上天然原子，不加锁（组间撕裂风险见 main.cpp 头注释）。
extern SemaphoreHandle_t targetMutex;
// pause() 置位期间，控制任务跳过 estimate/control/sendMotors（地面调试用，
// 电机测试 mfr/mfl 等命令依赖此机制独占 PWM 输出）
extern volatile bool controlPaused;
// CLI reset 命令的"姿态复位请求"：通信任务只置标志，由控制任务在本任务内
// 执行复位（attitude 四元数与陀螺零偏滤波器为多字结构，跨任务直写会撕裂）
extern volatile bool attitudeResetRequested;

// ============================================================
// 命令行（定义在 cli.cpp）
// ============================================================
void print(const char* format, ...);        // 格式化输出（同时送 CLI/MAVLink/Web）
void printNonBlocking(const char* format, ...); // 控制任务专用：UART 拥塞时丢日志，不阻塞
bool consoleWriteNoBlock(const char* buf, int len); // 只写 UART0，空间不足整帧丢弃
void pause(float duration);                 // 暂停控制环指定时长（地面调试用）
void doCommand(const char* str, bool echo); // 执行一条命令
void handleInput();                         // 处理串口输入

// ============================================================
// 时间（定义在 time.cpp）
// ============================================================
void step();            // 推进时间基准（更新 t/dt）
void computeLoopRate(); // 计算主循环频率

// ============================================================
// 工具函数（定义在 util.cpp）
// ============================================================
float mapf(float x, float in_min, float in_max, float out_min, float out_max); // 线性区间映射
bool invalid(float x);   // 是否为无效值（NAN）
bool valid(float x);     // 是否为有效值
float wrapAngle(float angle); // 角度归一化到 [-π, π]
void disableBrownOut();  // 关闭欠压复位（Brownout）检测
void splitString(char* str, char* token0, char* token1, char* token2, int maxLen); // 按空格拆分字符串

// UART 读取用的哑元字节（IMU 校准用）
extern uint8_t dummyByte;

// 周期节拍器：每隔 rate 秒返回一次真（用于限频发送等）
class Rate {
public:
	float rate;   // 触发周期（s）
	float last;   // 上次触发时间
	Rate(float rate) : rate(rate), last(0) {}
	operator bool();  // 隐式转 bool：true 表示本周期到点
};

// 延时/去抖判定：持续满足 on 达 delay 秒后返回真
class Delay {
public:
	float delay;  // 需要的持续时间（s）
	float start;  // 开始计时时刻（NAN = 尚未开始）
	Delay(float delay) : delay(delay), start(NAN) {}
	bool update(bool on);  // 送入当前状态，返回是否达到延时
};

// ============================================================
// WiFi（定义在 wifi.cpp）
// ============================================================
#if WIFI_ENABLED
extern int wifiMode;        // WiFi 模式（AP/STA）
extern int wifiApAuth;      // AP 加密方式：0=开放（无密码），1=WPA2-PSK
extern int udpLocalPort;    // 本地 UDP 端口
extern int udpRemotePort;   // 远端 UDP 端口

void setupWiFi();                                  // 初始化 WiFi
void sendWiFi(const uint8_t *buf, int len);        // 通过 WiFi 发送数据
int receiveWiFi(uint8_t *buf, int len);            // 通过 WiFi 接收数据
void printWiFiInfo();                              // 打印 WiFi 状态信息
void configWiFi(bool ap, const char *ssid, const char *password); // 配置 WiFi（AP/STA）
#endif

// ============================================================
// MAVLink（定义在 mavlink.cpp）
// ============================================================
#if WIFI_ENABLED
extern int mavlinkSysId;      // MAVLink 系统 ID
extern bool mavlinkConnected; // 是否已连接地面站

void processMavlink();        // 处理 MAVLink 收发
void mavlinkPrint(const char* str); // 通过 MAVLink 输出日志
#endif

// ============================================================
// 网页遥控（定义在 web_rc.cpp）
// ============================================================
#if WEB_RC_ENABLED
// 网页遥控"在线"判定时长（ms）。web_rc.cpp 的 isWebRCEnabled() 与 safety.cpp 的
// webRCLossFailsafe() 必须用同一个值：此前分别是 10000 / 8000，会出现
// "保护已经触发下降、但在线标志仍为真"的重叠窗口。
// 2026-11 改为 3000：原来是 8 秒，网页遥控一旦失联，飞机会按最后一杆量**盲飞满 8 秒**
// （rcLossFailsafe 在网页遥控接管期间被跳过，只能由本超时兜底）。8 秒对微型四轴
// 已经飞出去几十米。3 秒 ≈ 3 个心跳周期（网页端 200ms 一个），抖动不会误判。
#define WEB_RC_ONLINE_TIMEOUT_MS 3000UL

// ------------------------------------------------------------
// 【两个标志的语义必须分清，别再拿它们当"在线"用】
// 历史 bug：readWebRC() 每 1ms 把这两个标志同步成"当前是否在线"，
// 于是超时那一瞬间标志被读函数抢先清成 false，webRCLossFailsafe() 的
// `if (!webRCEnabled) return;` 直接成立 → 失联保护永远进不去（改了超时也没用）。
//   webRCEnabled  网页遥控**功能是否启用**（运行期开关）
//                 setupWebRC() 启动成功置 true；webRCLossFailsafe() 触发时置 false；
//                 重新收到任何网页遥控报文时置回 true（否则失联过一次就必须重启才能再用）。
//   useWebRC      是否**曾经接管过**（给 LED 告警 `webRCEnabled && useWebRC && !isUsingWebRC()` 用）
//                 收到网页遥控报文时置 true；失联保护触发时置 false。
//   isWebRCEnabled()  **当前是否在线**（3s 内有心跳）—— 纯计算、无副作用，唯一可信的在线判据。
//   isUsingWebRC()    = useWebRC && isWebRCEnabled()，供仲裁与按钮处理使用。
// ------------------------------------------------------------
extern bool webRCEnabled;       // 网页遥控功能是否启用（不是"在线"！在线看 isWebRCEnabled()）
extern bool useWebRC;           // 是否曾经接管过（不是"在线"！）
extern bool webRCUpdated;       // 网页遥控是否更新了数据
extern bool webConsoleEnabled;  // 网页控制台是否启用
extern char webRCWarnMsg[];     // 网页告警信息
extern uint16_t webRCButtons;   // 网页遥控按钮状态
extern unsigned long webRCLastUpdate; // 网页遥控最近一次更新时间（ms，esp_timer 时基）
// 网页遥控的暂存输入（语义与 phys* 一致：三轴 [-1,1]、油门 [0,1]）。
// 由 web_rc.cpp 的 setWebRCInput() 写，由 control.cpp 的 selectControlSource() 读取，
// 不再直接写 controlRoll/Pitch/Yaw/Throttle。
extern float webRCRoll, webRCPitch, webRCYaw, webRCThrottle;

void setupWebRC();              // 初始化网页遥控
void readWebRC();               // 读取网页遥控数据
void processConsoleCommandQueue(); // 处理网页控制台命令队列
bool isWebRCEnabled();          // 网页遥控是否启用
bool isUsingWebRC();            // 是否正在使用网页遥控
void setWebRCWarn(const char* msg); // 设置网页告警信息
void webLog(const char* msg);   // 网页日志输出
#endif

// ============================================================
// 遥测发送频率（定义在 mavlink.cpp 或 main.cpp）
// ============================================================
#if WIFI_ENABLED
extern Rate telemetrySlow;  // 慢速遥测发送节拍
extern Rate telemetryFast;  // 快速遥测发送节拍
#endif
