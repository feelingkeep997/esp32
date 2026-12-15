// ============================================================================
// battery.cpp —— 电池电压检测（仅支持经典 ESP32）
//
// 职责:
//   通过 ADC1 读取分压后的电池电压，供电量保护（safety.cpp）与网页/CLI 显示使用。
//
// 关键逻辑:
//   - 检测引脚由板级宏 BOARD_VBAT_ADC_PIN 决定（见 board_config.h），
//     在编译期换算成对应的 ADC1 通道，避免硬编码与板级配置脱节；
//   - 首次调用时配置 ADC1 oneshot 单元：12bit 宽度、12dB 衰减（量程约 0~3.3V），并创建校准句柄；
//   - 读数用校准曲线换算成引脚电压（mV），再乘分压比还原成电池电压；
//   - updateBatteryVoltage() 每控制周期刷新全局 batteryVoltage。
//
// 输入/输出:
//   输入：ADC1 通道（由 BOARD_VBAT_ADC_PIN 推导）。
//   输出：batteryVoltage（V）。
//
// 重要参数:
//   BOARD_VBAT_ADC_PIN   电池分压输出所接的 GPIO（board_config.h，本项目为 36）
//   VBAT_DIVIDER_RATIO   分压比（默认 2.0，即 100k + 100k）
//
// 边界情况与潜在风险:
//   - 仅支持经典 ESP32 的 ADC1（GPIO32~39）。C3/S3 不再支持，换芯片需重写本文件。
//   - ADC1 通道与 GPIO 的对应关系是固定的，下方映射表只覆盖 ESP32 的 8 个 ADC1 引脚；
//     若 BOARD_VBAT_ADC_PIN 不在表中会直接编译失败（刻意设计，避免引脚写错后静默读到错误通道）。
//   - 分压比按 2:1 硬编码，若硬件电阻不同，读数会成比例错误（电量阈值判断随之失准）。
//   - 未做多次采样平均/滤波，电机负载变化时读数会有明显抖动；
//     safety.cpp 里的去抖（0.9s）部分缓解了这一问题。
// ============================================================================

#include "globals.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include <cmath>

// 电压滑动平均窗口长度。1kHz 控制周期下 8 点 = 8ms：
// 足够压掉 ADC 毛刺，又不会对真实的电机负载压降产生可感知的延迟。
#define VBAT_FILTER_TAPS 8

// 电池分压比：100k + 100k = 2:1（引脚电压 = 电池电压 / 2）
#define VBAT_DIVIDER_RATIO 2.0f

// 经典 ESP32 的 ADC1 通道 ↔ GPIO 固定映射，按板级宏在编译期选定。
// 说明：ESP32 的 ADC1 只能采这 8 个引脚，其中 GPIO34~39 为 input-only（正适合做检测）。
// 新版 oneshot 驱动用 adc_channel_t，通道编号与旧版 adc1_channel_t 一致。
#if BOARD_VBAT_ADC_PIN == 36
static const adc_channel_t vbatChannel = ADC_CHANNEL_0;
#elif BOARD_VBAT_ADC_PIN == 37
static const adc_channel_t vbatChannel = ADC_CHANNEL_1;
#elif BOARD_VBAT_ADC_PIN == 38
static const adc_channel_t vbatChannel = ADC_CHANNEL_2;
#elif BOARD_VBAT_ADC_PIN == 39
static const adc_channel_t vbatChannel = ADC_CHANNEL_3;
#elif BOARD_VBAT_ADC_PIN == 32
static const adc_channel_t vbatChannel = ADC_CHANNEL_4;
#elif BOARD_VBAT_ADC_PIN == 33
static const adc_channel_t vbatChannel = ADC_CHANNEL_5;
#elif BOARD_VBAT_ADC_PIN == 34
static const adc_channel_t vbatChannel = ADC_CHANNEL_6;
#elif BOARD_VBAT_ADC_PIN == 35
static const adc_channel_t vbatChannel = ADC_CHANNEL_7;
#else
#error "BOARD_VBAT_ADC_PIN 必须是 ESP32 ADC1 支持的引脚之一：32/33/34/35/36/37/38/39"
#endif

float batteryVoltage = NAN; // 最新电池电压（V）；NAN 表示无有效读数

// 刷新全局 batteryVoltage（每控制周期调用一次）
void updateBatteryVoltage() {
    float v = readBatteryVoltage();
    if (!std::isfinite(v)) { // 读数无效时原样透传，不污染滤波窗口
        batteryVoltage = v;
        return;
    }
    // 滑动平均：裸 ADC 读数在电机负载变化时抖动明显，而 safety.cpp 的去抖逻辑是
    // "任何一次采样高于阈值就清零计时"，毛刺会让低电保护永远攒不满 0.9s。
    // 滤波状态只在本函数（控制任务）内维护；readBatteryVoltage() 仍返回裸值供
    // HTTP 状态显示使用，两处不共享缓冲，不存在跨任务竞态。
    static float buf[VBAT_FILTER_TAPS] = {0};
    static int idx = 0, count = 0;
    buf[idx] = v;
    idx = (idx + 1) % VBAT_FILTER_TAPS;
    if (count < VBAT_FILTER_TAPS) count++;
    float sum = 0.0f;
    for (int i = 0; i < count; i++) sum += buf[i];
    batteryVoltage = sum / count;
}

// 读取电池电压（V）。
// 处理链：ADC 原始值 → 校准曲线换算成引脚电压(mV) → 乘分压比还原电池电压。
float readBatteryVoltage() {
    static bool initialized = false;                 // ADC 是否已配置（只做一次）
    static adc_oneshot_unit_handle_t adc_handle;     // ADC1 oneshot 单元句柄
    static adc_cali_handle_t cali_handle = nullptr;  // 校准句柄；nullptr 表示无校准，走线性近似

    if (!initialized) { // 首次调用时完成 ADC 配置（幂等）
        adc_oneshot_unit_init_cfg_t unit_cfg = {
            .unit_id = ADC_UNIT_1,
            .clk_src = ADC_RTC_CLK_SRC_DEFAULT,
            .ulp_mode = ADC_ULP_MODE_DISABLE,
        };
        ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &adc_handle));

        adc_oneshot_chan_cfg_t chan_cfg = {
            .atten = ADC_ATTEN_DB_12,        // 12dB 衰减，量程约 0~3.3V
            .bitwidth = ADC_BITWIDTH_12,     // 12bit 分辨率（0~4095）
        };
        ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, vbatChannel, &chan_cfg));

        // 校准方案由芯片决定：经典 ESP32 用 line fitting（eFuse Vref/两点校准），
        // 部分新芯片用 curve fitting。创建失败时保留 nullptr，下面退化为线性换算。
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
        adc_cali_curve_fitting_config_t cali_cfg = {
            .unit_id = ADC_UNIT_1,
            .chan = vbatChannel,
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_12,
        };
        adc_cali_create_scheme_curve_fitting(&cali_cfg, &cali_handle);
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
        adc_cali_line_fitting_config_t cali_cfg = {
            .unit_id = ADC_UNIT_1,
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_12,
            .default_vref = 1100,            // eFuse 未烧录 Vref 时使用的典型值（mV）
        };
        adc_cali_create_scheme_line_fitting(&cali_cfg, &cali_handle);
#endif
        initialized = true;
    }

    int raw = 0;
    if (adc_oneshot_read(adc_handle, vbatChannel, &raw) != ESP_OK) {
        return NAN; // 读数失败时透传无效值，与 updateBatteryVoltage() 的 NAN 语义一致
    }

    // 优先用校准曲线换算成引脚电压（mV）；无校准时按 3.3V/4095 线性近似
    int mv = 0;
    if (cali_handle != nullptr) {
        ESP_ERROR_CHECK(adc_cali_raw_to_voltage(cali_handle, raw, &mv));
    } else {
        mv = raw * 3300 / 4095;
    }

    // 乘分压比还原电池端电压（V）
    return mv / 1000.0f * VBAT_DIVIDER_RATIO;
}
