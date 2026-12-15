// ============================================================================
// mavlink.cpp —— MAVLink 协议应用层（遥测上行 / 指令下行）
//
// 职责:
//   在 wifi.cpp（或 espnow.cpp）提供的 sendWiFi()/receiveWiFi() 字节通道之上，
//   用**官方 MAVLink v2 C 库**（Middlewares/mavlink/，c_library_v2）完成：
//     - 上行遥测：心跳、扩展状态、姿态四元数、RC 通道、电机输出、原始 IMU、控制台文本；
//     - 下行指令：手动控制、参数读写（列表/读取/设置）、任务列表、串口控制台、姿态目标、命令长包。
//
// 关键逻辑:
//   - processMavlink() 每周期调用，内部先发后收；
//   - 发送按两条限速通道：telemetrySlow(2Hz，心跳/状态) 与 telemetryFast(板级 10Hz，
//     姿态/RC/电机/IMU)；fast 通道仅在 mavlinkConnected 后才发；
//   - 接收用 mavlink_parse_char 逐字节组包（库内部同时兼容 v1 0xFE 与 v2 0xFD 帧头），
//     收到首个包即置 mavlinkConnected=true，并据此把 UDP/ESP-NOW 的对端地址学习为实际来源；
//   - 控制台文本（mavlinkPrint）先缓存到 2048 字节缓冲，再按 70 字节/包以 SERIAL_CONTROL 发出。
//
// 输入/输出:
//   输入：全局 armed/mode/attitude/rates/acc/gyro/channels/motors/t；来自地面站的 MAVLink 帧。
//   输出：MAVLink 帧（经 sendWiFi）；MANUAL_CONTROL 写暂存量 mavRoll/Pitch/Yaw/Throttle
//         （由 control.cpp 的 selectControlSource() 仲裁），以及 mode、armed、参数的修改。
//
// 重要参数:
//   mavlinkSysId（MAV_SYS_ID，默认 1）；telemetrySlow.rate（MAV_RATE_SLOW=2）；
//   telemetryFast.rate（MAV_RATE_FAST，板级 BOARD_MAVLINK_TELEM_FAST_HZ）。
//
// 历史（2026-11-03 重写）:
//   原先用自写的 mavlink_compat.h，实测有三处致命问题，已整体替换为官方库：
//     1) CRC 把"消息种子"当成 X.25 初始值，而规范要求初值 0xFFFF、种子最后再累加一次；
//     2) 12 条消息里有 11 条字段偏移与规范不符（心跳、参数协议、串口控制、RC 通道等）；
//     3) CRC 种子表只登记了 12 条消息，其余返回 0，即使前缀修对也会被地面站全部丢弃。
//   官方库同时解决了 msg->seq 未初始化（原代码从不给 seq 赋值）与长度校验问题。
//
// 边界情况与潜在风险:
//   - 姿态/角速率/加速度在打包时对 y、z 分量取了负号（坐标系与 MAVLink 惯例的差异），
//     地面站看到的朝向依赖于这一组符号，改动需与地面站一并核对。
//   - 解锁/切模式统一走 safety.cpp 的 canArm()；本文件的 ARM 命令不再自行判断。
//   - 参数请求会逐条回包，参数表较大时会短时间内产生大量报文（可能挤占链路）。
//   - mavlinkPrintBuffer 为固定 2048 字节，超长文本会被静默丢弃（不会截断提示）。
//   - 仅在 WIFI_ENABLED 时编译；WIFI 关闭时本文件为空。
// ============================================================================

#include "globals.h"

// 控制源仲裁用的 MAVLink 暂存输入。定义放在 WIFI_ENABLED 之外：
// control.cpp 的 selectControlSource() 无条件引用它们，若这里跟随 WIFI 编译开关，
// 关闭 WiFi 时会直接链接失败。WIFI 关闭时 mavRCLastUpdate 恒为 0 → 时间戳永远过期 →
// 仲裁永不选中 MAVLink，行为上等价于"该源不存在"，不引入任何分支。
float mavRoll = 0.0f, mavPitch = 0.0f, mavYaw = 0.0f, mavThrottle = 0.0f;
float mavRCLastUpdate = 0.0f; // 最近一次收到 MANUAL_CONTROL 的时刻（s，与 t 同域）

#if WIFI_ENABLED

// 官方 MAVLink v2 C 库：common 方言（含 minimal，心跳定义在 minimal 里）。
// include 路径来自本目录（Middlewares/CMakeLists.txt 的 INCLUDE_DIRS "."）。
#include "mavlink/common/mavlink.h"
#include <string.h>
#include <stdio.h>

int mavlinkSysId = 1;
Rate telemetrySlow(2);
Rate telemetryFast(BOARD_MAVLINK_TELEM_FAST_HZ);

bool mavlinkConnected = false;
static char mavlinkPrintBuffer[2048];
static int mavlinkPrintLen = 0;

extern uint16_t channels[16];
extern float motors[4];

void sendMessage(const mavlink_message_t *msg);
void handleMavlink(const mavlink_message_t *msg);
void sendMavlinkPrint();
void sendMavlink();
void receiveMavlink();

// MAVLink 处理主入口：每个控制周期调用一次（先发遥测，再收指令）
void processMavlink() {
	sendMavlink();
	receiveMavlink();
}

// 按限速通道发送各类遥测报文。
// slow 通道（2Hz）：心跳 + 扩展状态；fast 通道（板级 10Hz）：姿态/RC/电机/IMU。
// fast 通道仅在已与地面站建立联系（mavlinkConnected）后才发送，避免无谓流量。
void sendMavlink() {
	sendMavlinkPrint(); // 先补发缓冲中的控制台文本

	mavlink_message_t msg;
	uint32_t time_ms = (uint32_t)(t * 1000);

	if (telemetrySlow) {
		// 心跳：携带解锁状态与当前模式。
		// 注意 heartbeat 的 custom_mode 是 uint32（不是 v1 手写版的 uint8），
		// 参数顺序为 type/autopilot/base_mode/custom_mode/system_status，
		// mavlink_version 由库自动填 3，无需传。
		mavlink_msg_heartbeat_pack(mavlinkSysId, MAV_COMP_ID_AUTOPILOT1, &msg,
			MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_GENERIC,
			(uint8_t)((armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0) |
			((mode == STAB) ? MAV_MODE_FLAG_STABILIZE_ENABLED : 0) |
			((mode == AUTO) ? MAV_MODE_FLAG_AUTO_ENABLED : MAV_MODE_FLAG_MANUAL_INPUT_ENABLED)),
			(uint32_t)mode, MAV_STATE_STANDBY);
		sendMessage(&msg);

		if (!mavlinkConnected) return; // 未建立联系前只发心跳

		// 扩展状态：是否在地面
		mavlink_msg_extended_sys_state_pack(mavlinkSysId, MAV_COMP_ID_AUTOPILOT1, &msg,
			MAV_VTOL_STATE_UNDEFINED, landed ? MAV_LANDED_STATE_ON_GROUND : MAV_LANDED_STATE_IN_AIR);
		sendMessage(&msg);
	}

	if (telemetryFast && mavlinkConnected) {
		// 姿态四元数（注意 y/z 取负，用于匹配 MAVLink 坐标系）。
		// 官方签名里 q1..q4 就是 w,x,y,z；末参 repr_offset_q 是 v2 新增的 4 元数组，
		// 不需要"偏移表示"时传全 0。
		const float offset[] = {0, 0, 0, 0};
		mavlink_msg_attitude_quaternion_pack(mavlinkSysId, MAV_COMP_ID_AUTOPILOT1, &msg,
			time_ms, attitude.w, attitude.x, -attitude.y, -attitude.z,
			rates.x, -rates.y, -rates.z, offset);
		sendMessage(&msg);

		// RC 原始通道（仅在收到过通道数据时才发）
		mavlink_msg_rc_channels_raw_pack(mavlinkSysId, MAV_COMP_ID_AUTOPILOT1, &msg,
			(uint32_t)(controlTime * 1000), 0,
			channels[0], channels[1], channels[2], channels[3],
			channels[4], channels[5], channels[6], channels[7], UINT8_MAX);
		if (channels[0] != 0) sendMessage(&msg);

		// 电机输出（把 4 路归一化推力塞进 8 元控制量数组）。
		// ACTUATOR_CONTROL_TARGET 的 id 是 140，time_usec 是 uint64 微秒，group_mlx 在参数中间。
		float controls[8] = {0};
		memcpy(controls, motors, sizeof(motors));
		mavlink_msg_actuator_control_target_pack(mavlinkSysId, MAV_COMP_ID_AUTOPILOT1, &msg,
			(uint64_t)time_ms * 1000ULL, 0, controls);
		sendMessage(&msg);

		// 原始 IMU（加速度以 mg 为单位，y/z 取负；角速度以 mrad/s 为单位）
		mavlink_msg_scaled_imu_pack(mavlinkSysId, MAV_COMP_ID_AUTOPILOT1, &msg, time_ms,
			(int16_t)(acc.x / ONE_G * 1000), (int16_t)(-acc.y / ONE_G * 1000), (int16_t)(-acc.z / ONE_G * 1000),
			(int16_t)(gyro.x * 1000), (int16_t)(-gyro.y * 1000), (int16_t)(-gyro.z * 1000),
			0, 0, 0, 0);
		sendMessage(&msg);
	}
}

// 把一条已构造好的 MAVLink 消息序列化后经字节通道发出（UDP 或 ESP-NOW）。
// seq 由官方库按通道自动递增维护（旧手写版从不给 seq 赋值，每包都是栈上的垃圾值）。
void sendMessage(const mavlink_message_t *msg) {
	uint8_t buf[MAVLINK_MAX_PACKET_LEN];
	int len = mavlink_msg_to_send_buffer(buf, msg);
	sendWiFi(buf, len);
}

// 接收并解析地面站发来的数据。收到任意数据即视为"已连接"（mavlinkConnected=true），
// 这会触发发送端学习对端地址，并解锁 fast 遥测通道。
void receiveMavlink() {
	uint8_t buf[MAVLINK_MAX_PACKET_LEN];
	int len = receiveWiFi(buf, MAVLINK_MAX_PACKET_LEN);
	if (len) mavlinkConnected = true;

	mavlink_message_t msg;
	static mavlink_status_t status = {}; // 跨帧保持解析状态
	for (int i = 0; i < len; i++) {
		if (mavlink_parse_char(MAVLINK_COMM_0, buf[i], &msg, &status)) {
			handleMavlink(&msg); // 组包完成（CRC 已由库校验），分发处理
		}
	}
}

// 从 MAVLink 的定长 param_id 字段安全取出参数名。
// 规范规定：长度不足 16 时以 NUL 结尾，恰好 16 字符时**没有 NUL**，
// 所以任何地方都不能对 param_id 直接调 str* 系列函数（会读越界）。
static void copyParamId(char *out, const char *paramId) {
	memcpy(out, paramId, MAVLINK_MSG_PARAM_REQUEST_READ_FIELD_PARAM_ID_LEN);
	out[MAVLINK_MSG_PARAM_REQUEST_READ_FIELD_PARAM_ID_LEN] = '\0';
}

// 按消息 ID 分发处理下行指令。
// 处理的报文：MANUAL_CONTROL、PARAM_REQUEST_LIST、PARAM_REQUEST_READ、PARAM_SET、
// MISSION_REQUEST_LIST、SERIAL_CONTROL、SET_ATTITUDE_TARGET、COMMAND_LONG。
// 注意：多处通过 target_system 过滤非本机报文。
void handleMavlink(const mavlink_message_t *msg) {
	if (msg->msgid == MAVLINK_MSG_ID_MANUAL_CONTROL) {
		mavlink_manual_control_t m;
		mavlink_msg_manual_control_decode(msg, &m);
		if (m.target && m.target != mavlinkSysId) return;
		// 只写本源暂存量并打时间戳，**不直接写 controlRoll/Pitch/Yaw/Throttle**：
		// 直接写会让"最后到达的报文"永远胜出，与物理遥控互相踩杆量。
		// 是否生效由 control.cpp 的 selectControlSource() 仲裁（优先级 物理 > 网页 > MAVLink）。
		// 【也不要写 controlMode / controlTime】它们是仲裁的输出：写 NAN 进去会让物理遥控的
		// 模式开关失效，刷新 controlTime 会让物理遥控的失联保护永远不触发。
		// 本分支运行在通信任务里，而 t 由控制任务推进，这里只做"记下当前时刻"的近似。
		mavThrottle = m.z / 1000.0f;
		mavPitch = m.x / 1000.0f;
		mavRoll = m.y / 1000.0f;
		mavYaw = m.r / 1000.0f;
		mavRCLastUpdate = t;
	}

	if (msg->msgid == MAVLINK_MSG_ID_PARAM_REQUEST_LIST) {
		mavlink_param_request_list_t m;
		mavlink_msg_param_request_list_decode(msg, &m);
		if (m.target_system && m.target_system != mavlinkSysId) return;
		mavlink_message_t out;
		for (int i = 0; i < parametersCount(); i++) {
			mavlink_msg_param_value_pack(mavlinkSysId, MAV_COMP_ID_AUTOPILOT1, &out,
				getParameterName(i), getParameter(i), MAV_PARAM_TYPE_REAL32, parametersCount(), i);
			sendMessage(&out);
		}
	}

	if (msg->msgid == MAVLINK_MSG_ID_PARAM_REQUEST_READ) {
		mavlink_param_request_read_t m;
		mavlink_msg_param_request_read_decode(msg, &m);
		if (m.target_system && m.target_system != mavlinkSysId) return;
		char name[17];
		copyParamId(name, m.param_id);
		// param_index == -1 表示"按名字查"，否则按索引查（规范约定）
		float value = (m.param_index < 0)
			? getParameter(m.param_index) : getParameter(name);
		mavlink_message_t out;
		mavlink_msg_param_value_pack(mavlinkSysId, MAV_COMP_ID_AUTOPILOT1, &out,
			name, value, MAV_PARAM_TYPE_REAL32, parametersCount(), m.param_index);
		sendMessage(&out);
	}

	if (msg->msgid == MAVLINK_MSG_ID_PARAM_SET) {
		mavlink_param_set_t m;
		mavlink_msg_param_set_decode(msg, &m);
		if (m.target_system && m.target_system != mavlinkSysId) return;
		char name[17];
		copyParamId(name, m.param_id);
		bool success = setParameter(name, m.param_value);
		if (!success) return;
		mavlink_message_t out;
		mavlink_msg_param_value_pack(mavlinkSysId, MAV_COMP_ID_AUTOPILOT1, &out,
			name, getParameter(name), MAV_PARAM_TYPE_REAL32, parametersCount(), 0);
		sendMessage(&out);
	}

	if (msg->msgid == MAVLINK_MSG_ID_MISSION_REQUEST_LIST) {
		mavlink_mission_request_list_t m;
		mavlink_msg_mission_request_list_decode(msg, &m);
		if (m.target_system && m.target_system != mavlinkSysId) return;
		// 本机没有任务规划，固定回 0 条（地面站会因此显示"无任务"）
		mavlink_message_t out;
		mavlink_msg_mission_count_pack(mavlinkSysId, MAV_COMP_ID_AUTOPILOT1, &out,
			(uint32_t)msg->sysid, msg->compid, 0, MAV_MISSION_TYPE_MISSION, 0);
		sendMessage(&out);
	}

	if (msg->msgid == MAVLINK_MSG_ID_SERIAL_CONTROL) {
		mavlink_serial_control_t m;
		mavlink_msg_serial_control_decode(msg, &m);
		// 安全边界（必须留在这）：
		//   - m.count 来自报文，最大 255；data 只有 71 字节，拿 count 当长度会写穿栈，
		//     属远程可触发的溢出（UDP 14550 无鉴权）。
		//   - m.data 是定长 70 字节、不保证以 \0 结尾，不能直接当 C 字符串用。
		char data[71] = {0};
		size_t n = (m.count <= 70) ? m.count : 70;
		memcpy(data, (const char *)m.data, n);
		data[n] = '\0';
		doCommand(data, true);
	}

	if (msg->msgid == MAVLINK_MSG_ID_SET_ATTITUDE_TARGET) {
		if (mode != AUTO) return;
		mavlink_set_attitude_target_t m;
		mavlink_msg_set_attitude_target_decode(msg, &m);
		if (m.target_system && m.target_system != mavlinkSysId) return;
		// 目标块被控制任务整周期消费，写入须持 targetMutex（多任务架构，见 freertos_demo.cpp）
		if (xSemaphoreTake(targetMutex, pdMS_TO_TICKS(10)) != pdTRUE) return;
		ratesTarget.x = m.body_roll_rate;
		ratesTarget.y = -m.body_pitch_rate;
		ratesTarget.z = -m.body_yaw_rate;
		attitudeTarget.w = m.q[0];
		attitudeTarget.x = m.q[1];
		attitudeTarget.y = -m.q[2];
		attitudeTarget.z = -m.q[3];
		thrustTarget = m.thrust;
		ratesExtra = Vector(0, 0, 0);
		if (m.type_mask & ATTITUDE_TARGET_TYPEMASK_ATTITUDE_IGNORE) attitudeTarget.invalidate();
		// 原来的 `armed = m.thrust > 0` 是双重事故源：
		//   1) 地面站发一条 thrust>0 就绕过全部安全检查直接解锁；
		//   2) 地面站发 thrust=0（本意是降落）会直接停桨，空中就是坠机。
		// 现在只在"未解锁且有推力请求"时走统一门禁尝试解锁，绝不用这条消息上锁。
		if (!armed && m.thrust > 0 && canArm()) armed = true;
		xSemaphoreGive(targetMutex);
	}

	if (msg->msgid == MAVLINK_MSG_ID_COMMAND_LONG) {
		mavlink_command_long_t m;
		mavlink_msg_command_long_decode(msg, &m);
		if (m.target_system && m.target_system != mavlinkSysId) return;
		bool accepted = false;

		if (m.command == MAV_CMD_COMPONENT_ARM_DISARM) {
			if (m.param1) {
				// 解锁同样走统一门禁：原来这里只查油门，IMU 故障/低电量都能被地面站解锁。
				if (canArm()) {
					accepted = true;
					armed = true;
				} else {
					printNonBlocking("MAVLink 解锁被拒：%s\n", armBlockReason());
				}
			} else {
				accepted = true;
				armed = false;
			}
		}

		if (m.command == MAV_CMD_DO_SET_MODE) {
			if (m.param2 < 0 || m.param2 > AUTO) return;
			// AUTO 下推力被冻结（interpretControls 直接 return），未解锁时不允许切入。
			if ((int)m.param2 == AUTO && !armed) return;
			accepted = true;
			mode = (int)m.param2;
		}

		mavlink_message_t ack;
		mavlink_msg_command_ack_pack(mavlinkSysId, MAV_COMP_ID_AUTOPILOT1, &ack,
			m.command, accepted ? MAV_RESULT_ACCEPTED : MAV_RESULT_DENIED,
			UINT8_MAX, 0, msg->sysid, msg->compid);
		sendMessage(&ack);
	}
}

// 把控制台文本追加到发送缓冲（由 print() 调用）。
// 注意：缓冲固定 2048 字节，超出部分会被静默丢弃（不会截断已有内容）。
void mavlinkPrint(const char* str) {
	int slen = strlen(str);
	if (mavlinkPrintLen + slen < (int)sizeof(mavlinkPrintBuffer) - 1) {
		memcpy(mavlinkPrintBuffer + mavlinkPrintLen, str, slen);
		mavlinkPrintLen += slen;
		mavlinkPrintBuffer[mavlinkPrintLen] = '\0';
	}
}

// 把缓冲中的控制台文本按 70 字节/包以 SERIAL_CONTROL 报文发出，发完清空缓冲。
// 多包时除最后一片外都带 MULTI 标志，供地面站拼装。
void sendMavlinkPrint() {
	if (mavlinkPrintLen == 0) return;
	const char *str = mavlinkPrintBuffer;
	int totalLen = mavlinkPrintLen;
	for (int i = 0; i < totalLen; i += 70) {
		int chunk = (totalLen - i < 70) ? (totalLen - i) : 70;
		mavlink_message_t msg;
		mavlink_msg_serial_control_pack(mavlinkSysId, MAV_COMP_ID_AUTOPILOT1, &msg,
			SERIAL_CONTROL_DEV_SHELL,
			(i + 70 < totalLen) ? SERIAL_CONTROL_FLAG_MULTI : 0,
			0, 0, chunk, (const uint8_t*)(str + i), 0, 0);
		sendMessage(&msg);
	}
	mavlinkPrintLen = 0;
	mavlinkPrintBuffer[0] = '\0';
}

#endif // WIFI_ENABLED
