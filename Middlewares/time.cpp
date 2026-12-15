// ============================================================================
// time.cpp —— 全局时间基准与主循环节拍
//
// 职责:
//   维护全局时间 t（秒，自系统启动以来的单调时间）与相邻两次 step() 的间隔 dt，
//   并统计主循环实际运行频率 loopRate。整套控制/滤波/PID 都依赖这两个量。
//
// 关键逻辑:
//   step() 用 esp_timer_get_time()（微秒，单调递增、不受网络对时影响）的 **int64 差值**
//   换算 dt，再单独把当前时刻换算成 float 秒写入 t；若 dt 非正（首帧或复位）则强制为 0，
//   避免除零/负时间。
//   computeLoopRate() 用 1 秒滑动窗口统计 step() 调用次数，得到真实循环频率。
//
// 输入/输出:
//   无参数。副作用是更新全局 t / dt / loopRate。
//
// 边界情况与潜在风险:
//   - dt 由 int64 微秒差值算出（见 step() 注释），长时间运行也不会退化成 0；
//     但 t 本身仍是 float，绝对分辨率随时间变粗（4.5h 后约 2ms）。用 t 做时间差的地方
//     （如 rcLossFailsafe 的 t - controlTime、各类打印限速）在超长挂机后会有毫秒级抖动，
//     对本机（分钟级航时）无影响；需要严格计时的新代码请直接用 esp_timer_get_time()。
//   - dt 只在"非正"时归零，不做上限钳位；若某次循环被长时间阻塞（如 HTTP 处理），
//     dt 会变成一个大值——上层 PID 用 dtMax 兜底、速度积分则直接乘 dt，需知悉。
//   - loopRate 为整数计数（每秒更新一次），首秒内为 0。
//   - t 的初值为 NAN（定义在 main.cpp），但 step() 每帧直接用 int64 换算覆盖它，
//     NAN 初值不再参与任何运算（旧实现在首帧会算出 dt=NAN 再被归零）。
// ============================================================================

#include "globals.h"
#include "esp_timer.h"

float loopRate = 0.0f; // 主循环实测频率（Hz），由 computeLoopRate() 每秒刷新一次

// 推进全局时间：更新 t 与 dt。由 main.cpp 的 loop() 以及 pause() 等需要"走时间"的地方调用。
//
// 【为什么用 int64 微秒算 dt】
// t / dt 仍然是 float 秒（十几处下游代码都在用，改类型会牵动整个控制链），
// 但**差值必须在 int64 里算**：float 只有 24 bit 有效位，t 约 4.5 小时(16200s) 时
// ulp 已经 ≈1.95ms > 1ms 控制周期，于是 `now - t` 会频繁得到 0（甚至因舍入为负）：
//   - dt = 0 → PID 走 "dt <= 0" 分支把 integral 清零、D 项中断，姿态积分等于永远学不到；
//   - ALTHOLD 的悬停推力学习 `hoverThrustEst += altHoldI * velError * dt` 直接停止；
//   - 速度积分不再累积 → velZ 冻住。
// 症状是"刚上电飞得挺好，挂机几个小时后越来越飘"，且地面短测完全复现不了。
// esp_timer_get_time() 本身就是 int64 微秒，相减再除 1e6 就有恒定 1us 分辨率，跑多久都不退化。
//
// t 依旧每帧从 int64 直接换算（不累加），因此不会被误差累积污染；它作为 float 的
// **绝对**分辨率随时间变粗（4.5h 后约 2ms），但全工程只用 t 做时间差与日志显示，
// 真正决定控制精度的是上面这个由 int64 算出的 dt。
void step() {
	static int64_t lastUs = 0; // 上一次 step() 的微秒时刻；0 = 尚未跑过
	int64_t nowUs = esp_timer_get_time();
	dt = (lastUs == 0) ? 0.0f : (float)(nowUs - lastUs) / 1000000.0f; // 首帧没有上一帧参考，dt 记 0
	t  = (float)nowUs / 1000000.0f;                                   // 每帧重算，无累积误差
	lastUs = nowUs;

	if (!(dt > 0)) { // 首帧（lastUs==0）或时间回退：视作 0，保证下游不出现除零/负 dt
		dt = 0;
	}

	computeLoopRate();
}

// 用 1 秒滑动窗口统计 step() 被调用的次数，得到实际主循环频率（Hz）。
// 窗口也用 int64 微秒判定（而不是 t - windowStart）：理由同 step()，
// 否则长时间运行后 1s 窗口本身会被 float 的 ulp 抖动，loopRate 出现 ±1 的假跳变。
void computeLoopRate() {
	static int64_t windowUs = 0;
	static uint32_t rate = 0;
	int64_t nowUs = esp_timer_get_time();
	rate++;
	if (windowUs == 0) windowUs = nowUs; // 首个窗口从当前时刻开始，避免上电时立刻刷一次 0
	if (nowUs - windowUs >= 1000000) {   // 满 1 秒即刷新一次 loopRate 并重置计数
		loopRate = rate;
		windowUs = nowUs;
		rate = 0;
	}
}
