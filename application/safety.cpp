// ============================================================================
// safety.cpp —— 失控保护与安全策略
//
// 职责:
//   在飞行中出现异常时接管控制，尽量让飞行器安全落地或停机。由 control() 在
//   输入解释之后、姿态控制之前统一调用 failsafe()，依次执行：
//     rcLossFailsafe()    遥控信号丢失 → 下降
//     webRCLossFailsafe() 网页遥控失联   → 下降
//     autoFailsafe()      人工接管：一旦检测到杆量变化就退出 AUTO
//     invertedFailsafe()  机体倒置超时   → 直接停机
//     batteryFailsafe()   低电量分级处理（警告 / 自动上锁 / 强制下降）
//
// 关键逻辑:
//   - descend() 是统一的"受控下降"：切到 AUTO、保持当前偏航、姿态回平，
//     把推力按 descendTime 线性递减到 0，减到 0 即自动上锁；
//   - batteryFailsafe 区分"飞行中"与"未飞行"两套阈值：
//       飞行中 < VBAT_CRITICAL_THRESHOLD(3.0V) → 强制下降并锁定(l3Latched)；
//       未飞行 < VBAT_WARN_THRESHOLD(3.5V)     → 自动上锁；
//     "在飞"用迟滞锁存判定（推力 >0.15 进入、<0.05 退出），避免收油下降时误判成地面停桨。
//     所有动作都需持续 BATTERY_ACTION_DEBOUNCE_TIME(0.9s) 才生效，避免瞬时压降误判；
//     电压已在 battery.cpp 做 8 点滑动平均，毛刺不会反复清零去抖计时。
//   - 解锁门禁集中在 canArm()：IMU/电量/油门三项，所有解锁入口共用。
//
// 输入/输出:
//   输入：controlTime/controlRoll/Pitch/Yaw/Throttle、attitude、batteryVoltage、armed、mode、t；
//   输出：armed / mode / thrustTarget / attitudeTarget / ratesExtra / isInverted。
//
// 重要参数（可由参数系统改写）:
//   rcLossTimeout  遥控丢失判定时长 s（SF_RC_LOSS_TIME）
//   descendTime    下降过程时长 s（SF_DESCEND_TIME）
//   常量：WEB_RC_LOSS_TIMEOUT_MS(3000，见 globals.h) / INVERTED_COS_THRESHOLD(-0.7) / INVERTED_TIMEOUT(1.5)
//
// 边界情况与潜在风险:
//   - descend() 内多次写 attitudeTarget 与 thrustTarget，且会重置所有 PID；
//     若与 MAVLink 的 SET_ATTITUDE_TARGET 同时作用可能互相覆盖（AUTO 模式下以此处为准）。
//   - autoFailsafe 用"杆量变化"退出 AUTO：遥控抖动/回中误差都可能提前退出自动下降，
//     故下降场景应配合遥控丢失判定一起使用。
//   - invertedFailsafe 判定倒置超过 1.5s 直接停机（不尝试翻转自救），属"保机不保飞"策略。
//   - batteryFailsafe 的 l3Latched 只在解锁状态下复位；重新解锁前若电压已恢复也需先上锁。
//   - batteryVoltage 为 NAN/INF 时用 isfinite() 显式拦截后返回（NAN 参与任何比较都是 false，
//     旧写法只是"碰巧"没触发保护，一旦后续加了 `>=` 判断就会漏过去）；
//     低于 VBAT_ABSENT_THRESHOLD(0.5V) 视为未接电池检测，同样不触发任何保护。
//   - descend() 依赖 mode 保持为 AUTO 才能持续递减推力；若 interpretControls 用模式通道
//     覆盖了 AUTO，descend 会每帧重新初始化、推力被反复钳回 0.7（见 control.cpp 注释）。
// ============================================================================

#include "globals.h"
#include "cf_math.h"
#include "esp_timer.h"
#include <string.h>
#include <stdio.h>

bool isInverted = false;      // 当前是否处于倒置状态（供 LED 告警使用）
float rcLossTimeout = 1;      // 遥控丢失判定时长（s），参数 SF_RC_LOSS_TIME
float descendTime = 10;       // 受控下降时长（s），参数 SF_DESCEND_TIME
// 网页遥控失联判定：直接复用 globals.h 里与 web_rc.cpp 共用的在线超时阈值。
// 此前这里写死 8000 而 web_rc.cpp 用 10000，两者相差 2s，会出现
// "保护已经触发、但 readWebRC() 仍认为在线并把 useWebRC 拉回 true"的重叠窗口。
#define WEB_RC_LOSS_TIMEOUT_MS WEB_RC_ONLINE_TIMEOUT_MS
#define INVERTED_COS_THRESHOLD -0.7f  // 机体 Z 轴与世界向上方向夹角余弦阈值（<-0.7 视为倒置）
#define INVERTED_TIMEOUT        1.5f  // 倒置持续多久后停机（s）
// autoFailsafe 的杆量变化死区：物理遥控的 11bit 通道即使不动也会有 ±1~2 LSB 抖动，
// 逐位精确比较会让"人工接管"在失控下降中被噪声反复触发，descend 永远走不完。
#define STICK_CHANGE_DEADBAND   0.02f

// ============================================================
// 统一解锁门禁
// ============================================================
// 背景：原来四条解锁路径各写各的检查——摇杆手势查 IMU+电量、网页查 IMU+电量+油门、
// CLI 只查 IMU、MAVLink 只查油门（且 SET_ATTITUDE_TARGET 直接 armed = thrust > 0）。
// 结果是从地面站/网页可以绕过电量与油门检查解锁，飞行中还可能被一条报文停桨。
// 现在所有入口统一调 canArm()，新增检查项只改这一处。
static char armBlockReasonBuf[96];

const char* armBlockReason() {
	return armBlockReasonBuf;
}

bool canArm() {
	armBlockReasonBuf[0] = '\0';
	if (armed) return true; // 已解锁：重复 arm 幂等通过

	if (!imuOK) {
		snprintf(armBlockReasonBuf, sizeof(armBlockReasonBuf), "IMU故障，禁止解锁");
		return false;
	}
	// 电压读数无效（NAN/未接检测）时不做电量门禁，与 batteryFailsafe 的口径保持一致
	if (std::isfinite(batteryVoltage)
		&& batteryVoltage > VBAT_ABSENT_THRESHOLD
		&& batteryVoltage < VBAT_WARN_THRESHOLD) {
		snprintf(armBlockReasonBuf, sizeof(armBlockReasonBuf),
		         "电量低(%.2fV)，禁止解锁", batteryVoltage);
		return false;
	}
	if (controlThrottle > ARM_THROTTLE_LIMIT) {
		snprintf(armBlockReasonBuf, sizeof(armBlockReasonBuf),
		         "油门过高(%.0f%%)，请先收油再解锁", controlThrottle * 100.0f);
		return false;
	}
	return true;
}

// 保护总入口：按顺序执行各类保护（每个控制周期调用一次）
void failsafe() {
	rcLossFailsafe();
#if WEB_RC_ENABLED
	webRCLossFailsafe();
#endif
	autoFailsafe();
	invertedFailsafe();
	batteryFailsafe();
}

// 遥控信号丢失保护：仅在已解锁、且当前不是网页遥控接管时才判定
// controlTime 为 0 表示从未收到过遥控数据（不上电就判丢失会误触发）。
// controlTime 由 control.cpp 的 selectControlSource() 按**当前生效的源**写入
// （物理 = physRCLastUpdate、网页 = webRCLastUpdate、MAVLink = mavRCLastUpdate），
// 所以 t - controlTime 度量的就是"当前控制源有多久没更新"，三源通用。
// 注意：网页遥控接管期间（isUsingWebRC() 为真）本函数跳过，失联判定交给
// webRCLossFailsafe()——它按 3s 心跳超时判定，并把 webRCEnabled/useWebRC 清掉，
// 之后 isUsingWebRC() 变假，本函数立刻恢复为兜底保护。两者**判据不同**（一个看
// 心跳时间戳、一个看 controlTime），各自独立成立；失联满 3s 的那一帧它们会**同时**
// 触发，两条路径都调 descend()，由 descend() 内部的"同帧只推进一次"去重，
// 不会出现下降速度翻倍。
void rcLossFailsafe() {
	if (controlTime == 0) return;
	if (!armed) return;
#if WEB_RC_ENABLED
	if (isUsingWebRC()) return; // 网页遥控接管时由 webRCLossFailsafe 负责（见上方分工说明）
#endif
	if (t - controlTime > rcLossTimeout) {
		descend();
	}
}

// 受控下降：切到 AUTO，保持当前偏航、姿态回平，推力线性递减到 0 后自动上锁。
// 首次进入时会重置所有 PID 并限制初始推力，避免切换瞬间的冲击。
//
// ⚠️ 本函数**不幂等**：每调用一次就按 dt 减一次推力，同一帧被多条保护路径各调一次
// 就是 -= 2*dt/descendTime，下降速度直接翻倍。典型场景：网页遥控失联满 3s 的那一帧，
// rcLossFailsafe()（t - controlTime 已过期）与 webRCLossFailsafe()（心跳超时）同时成立，
// failsafe() 的顺序是 rcLoss → webRC，两次都会进来；batteryFailsafe() 的告急分支同理。
// 用"本帧是否已推进过"去重，保证一帧最多减一次推力。
void descend() {
	// t 每个控制周期由 step() 更新一次，同帧内不变，所以 t == lastStepT 就是"同一帧"。
	// 初值 -1.0f 不会与运行中的 t（≥0）碰撞。
	static float lastStepT = -1.0f;
	if (t == lastStepT) return;
	lastStepT = t;

	if (mode != AUTO) { // 首次进入下降
		float currentYaw = attitude.getYaw();
		attitudeTarget = Quaternion::fromEuler(Vector(0, 0, currentYaw)); // 姿态回平，保持机头朝向
		ratesExtra = Vector(0, 0, 0);
		rollRatePID.reset(); // 清空积分，防止切换冲击
		pitchRatePID.reset();
		yawRatePID.reset();
		rollPID.reset();
		pitchPID.reset();
		yawPID.reset();
		if (thrustTarget > ALTHOLD_HOVER_THRUST) thrustTarget = ALTHOLD_HOVER_THRUST; // 限制初始推力
		mode = AUTO;
	}
	float currentYaw = attitude.getYaw();
	attitudeTarget = Quaternion::fromEuler(Vector(0, 0, currentYaw)); // 每帧保持水平目标
	thrustTarget -= dt / descendTime; // 线性递减推力
	if (thrustTarget < 0) {
		thrustTarget = 0;
		armed = false; // 推力归零即上锁
	}
}

// 人工接管：一旦检测到任意杆量发生**明显**变化，就从 AUTO 退出到 STAB，交还控制权。
// 用 static 保存上一帧杆量，四个轴统一带 STICK_CHANGE_DEADBAND 死区：
// 物理遥控的 11bit 通道在摇杆不动时也会抖 ±1~2 LSB，若按精确相等比较，
// 失控下降会被噪声立刻打断（mode 反复 AUTO→STAB→AUTO，descend 每帧重新初始化，
// 推力被反复钳回 ALTHOLD_HOVER_THRUST，飞机永远降不下来）。
void autoFailsafe() {
	static float roll, pitch, yaw, throttle;
	bool changed = std::fabs(roll - controlRoll) > STICK_CHANGE_DEADBAND
	            || std::fabs(pitch - controlPitch) > STICK_CHANGE_DEADBAND
	            || std::fabs(yaw - controlYaw) > STICK_CHANGE_DEADBAND
	            || std::fabs(throttle - controlThrottle) > 0.05f;
	// NAN 安全：网页遥控不提供模式通道时 controlMode 为 NAN，但杆量始终是有限值；
	// 若杆量本身为 NAN，fabs 比较结果为 false，不会误触发接管。
	if (changed && mode == AUTO) mode = STAB;
	roll = controlRoll;
	pitch = controlPitch;
	yaw = controlYaw;
	throttle = controlThrottle;
}

#if WEB_RC_ENABLED
// 网页遥控失联保护：超过 WEB_RC_LOSS_TIMEOUT_MS 没有心跳就下降，并关闭网页遥控。
//
// 【前置条件为什么现在成立】本函数要求 `webRCEnabled` 为真，而 webRCEnabled 的语义是
// **"功能启用"**，不是"在线"——它只由 setupWebRC() 置真、由本函数在触发时置假、
// 由收到新的网页遥控数据时置回真（见 globals.h 的变量注释）。
// 旧实现里 readWebRC() 每毫秒把 webRCEnabled/useWebRC 同步成"当前是否在线"，
// 于是超时那一刻它先把 webRCEnabled 清成 false，本函数 `!webRCEnabled` 直接 return——
// 保护和在线判定抢同一个变量，永远进不来（飞控最典型的"保护写好了但不生效"）。
// 现在 readWebRC() 已清空为空实现、isWebRCEnabled() 退化为纯计算的"是否在线"，
// 两个语义彻底分开，本函数因此能真正接管。
//
// 【与 rcLossFailsafe 的分工】rcLossFailsafe() 在 `isUsingWebRC()` 为真时直接 return，
// 把网页遥控接管期间的失联判定**完全交给本函数**；本函数一旦下降就把
// webRCEnabled/useWebRC 清掉，isUsingWebRC() 随即变假，rcLossFailsafe 会按
// controlTime 继续兜底。失联满 3s 的那一帧两条路径会同时成立，都调 descend()，
// 由 descend() 内部的"同帧只推进一次"去重，下降速度不会翻倍。
// 原先的问题是本函数根本不触发，于是网页遥控失联后既没人判、rcLoss 又被跳过，
// 飞机按最后杆量盲飞满 8 秒（现超时已改为 3s，见 globals.h）。
void webRCLossFailsafe() {
	if (!webRCEnabled || !armed) return;
	if (!webRCUpdated) return; // 从未收到过网页遥控：本机上电就用物理遥控，不该触发

	unsigned long now = (unsigned long)(esp_timer_get_time() / 1000);
	if (now - webRCLastUpdate <= WEB_RC_LOSS_TIMEOUT_MS) return;

	printNonBlocking("Web RC 连接丢失，启动下降\n");
	descend();
	webRCEnabled = false;
	useWebRC = false;
}
#endif

// 倒置保护：机体 Z 轴与世界向上方向的夹角余弦 < -0.7（即倾角 > ~135°）视为倒置；
// 持续超过 INVERTED_TIMEOUT 则直接停机（不尝试翻转自救）。
void invertedFailsafe() {
	if (!armed) {
		isInverted = false;
		return;
	}
	// rotateVector = 世界系→机体系，所以 bodyUp 是"世界 up 轴在机体系下的表示"，
	// bodyUp.z = cos(倾角)。倾角 > ~135° 时 cos < -0.7 → 判定倒置。
	// （变量名沿用旧的 worldUp，但它是机体系下的向量，别看名字看注释。）
	Vector bodyUp = Quaternion::rotateVector(Vector(0, 0, 1), attitude);
	static float invertedStartTime = 0;
	if (bodyUp.z < INVERTED_COS_THRESHOLD) {
		isInverted = true;
		if (invertedStartTime == 0) invertedStartTime = t;
		if (t - invertedStartTime > INVERTED_TIMEOUT) {
			armed = false;
			thrustTarget = 0.0f;
			invertedStartTime = 0;
			printNonBlocking("倒置保护：停机\n");
		}
	} else {
		isInverted = false;
		invertedStartTime = 0;
	}
}

// 低电量分级保护：
//   飞行中（thrustTarget >= 0.15）电压 < 3.0V → 强制下降并锁定(l3Latched，不再恢复)；
//   未飞行  电压 < 3.5V                        → 自动上锁；
//   所有动作需持续 BATTERY_ACTION_DEBOUNCE_TIME 才生效。
// 未接电池检测（电压 < 0.5V）时不参与任何保护。
void batteryFailsafe() {
	static bool l3Latched = false;     // 是否已进入"电量告急强制下降"状态（锁定）
	static bool inFlight = false;      // "在飞"迟滞锁存（见下方 flying 判定说明）
	static float lowSince = 0.0f;      // 低电压起始时间（0 = 未计时）
	static float l3LastNotify = 0.0f;  // 上次告急提示时间（限速打印）

	if (!std::isfinite(batteryVoltage)) return; // NAN/INF：读数不可信，不做任何保护（见下方说明）
	if (batteryVoltage < VBAT_ABSENT_THRESHOLD) return; // 未接电池检测，跳过
	if (!armed) { // 上锁状态：清空所有保护状态
		l3Latched = false;
		inFlight = false;
		lowSince = 0.0f;
		l3LastNotify = 0.0f;
		return;
	}

	if (l3Latched) { // 已进入强制下降：每 2s 提示一次，持续下降
		if (t - l3LastNotify >= 2.0f) {
			printNonBlocking("电池电量告急(%.2fV)，持续降落，推力%.0f%%\n",
			      batteryVoltage, thrustTarget * 100.0f);
#if WEB_RC_ENABLED
			char warnBuf[64];
			snprintf(warnBuf, sizeof(warnBuf),
			         "电池电量告急(%.2fV) 持续降落 推力%.0f%%",
			         batteryVoltage, thrustTarget * 100.0f);
			setWebRCWarn(warnBuf);
#endif
			l3LastNotify = t;
		}
		descend();
		return;
	}

	// "在飞"判定用**迟滞锁存**，不用单帧推力阈值。
	// 旧写法 `flying = thrustTarget >= 0.15`：收油下降时推力落在 0.10~0.15 之间，
	// 飞机会被误判成"在地面"，于是走 3.5V 的地面分支 → 0.9s 后 armed=false 直接空中停桨。
	// 现在：解锁后推力一旦超过 BATTERY_FLYING_THRUST_MIN 就锁存"在飞"，
	// 直到推力降到 BATTERY_LANDED_THRUST_MAX 以下（真落地/收油到底）才解除。
	// 下降全程都算"在飞"，只走 3.0V 的强制下降分支，不会中途停桨。
	if (thrustTarget >= BATTERY_FLYING_THRUST_MIN) inFlight = true;
	else if (thrustTarget <= BATTERY_LANDED_THRUST_MAX) inFlight = false;
	bool flying = inFlight;
	bool actionCondition = false; // 是否需要采取动作
	bool criticalAction = false;  // 是否为"告急"级动作（强制下降）

	if (flying) {
		if (batteryVoltage < VBAT_CRITICAL_THRESHOLD) { // 飞行中 3.0V
			actionCondition = true;
			criticalAction = true;
		}
	} else {
		if (batteryVoltage < VBAT_WARN_THRESHOLD) { // 未飞行 3.5V
			actionCondition = true;
		}
	}

	if (!actionCondition) { // 恢复正常，清除计时
		lowSince = 0.0f;
		return;
	}

	// 去抖：条件需持续 BATTERY_ACTION_DEBOUNCE_TIME 才执行，避免瞬时压降误动作
	if (lowSince == 0.0f) lowSince = t;
	if (t - lowSince < BATTERY_ACTION_DEBOUNCE_TIME) return;

	lowSince = 0.0f;
	if (criticalAction) { // 告急：锁定并强制下降
		l3Latched = true;
		l3LastNotify = 0.0f;
		printNonBlocking("电池电量告急(%.2fV)，进入自动降落\n", batteryVoltage);
#if WEB_RC_ENABLED
		char warnBuf[64];
		snprintf(warnBuf, sizeof(warnBuf), "电池电量告急(%.2fV) 进入自动降落", batteryVoltage);
		setWebRCWarn(warnBuf);
#endif
		descend();
		return;
	}

	// 低电量：直接上锁停机
	armed = false;
	thrustTarget = 0.0f;
	printNonBlocking("电量低(%.2fV)，自动上锁\n", batteryVoltage);
#if WEB_RC_ENABLED
	char warnBuf[64];
	snprintf(warnBuf, sizeof(warnBuf), "电量低(%.2fV) 已自动上锁", batteryVoltage);
	setWebRCWarn(warnBuf);
#endif
}
