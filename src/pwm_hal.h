#pragma once
#include <stdint.h>

// ============================================================================
// PwmHal —— 双通道三定时器 LEDC 底层封装（共享 HF + 暖/冷独立 PFM）
//
//   * 使用 APB 80MHz 时钟源，配置三个独立硬件定时器：
//       - TIMER_0（高频共享）：19.5kHz / 12bit，用于日常读写亮度（零频闪、无啸叫）
//       - TIMER_1（暖白 PFM）：14bit 独立变频，用于暖白微光段锁定安全脉宽调频
//       - TIMER_2（冷白 PFM）：14bit 独立变频，用于冷白微光段锁定安全脉宽调频
//   * 两路通道各自可无爆闪地原子切换 HF <-> 专属 PFM 定时器
// ============================================================================
class PwmHal {
public:
    // 初始化两个通道（若 lf_freq_hz > 0 且 lf_res_bits > 0，同时配置暖/冷各自独立的 PFM 定时器）
    bool begin(uint8_t gpio_warm, uint8_t gpio_cool,
               uint32_t freq_hz, uint8_t res_bits,
               double lf_freq_hz = 0.0, uint8_t lf_res_bits = 0);

    // 动态精确重配两个低频/PFM 定时器（测试模式免重刷切换频率用）
    bool setLowFreq(double lf_freq_hz, uint8_t lf_res_bits);

    // 直接按底层硬件 Q10.8 分频寄存器值配置两个低频定时器（f = 80MHz*256 / (div_q8 * 2^bits)）
    bool setLowFreqDiv(uint32_t div_q8, uint8_t lf_res_bits);

    // 写入固定频率占空比与频段（low_freq=true 绑定该通道专属低频定时器，不改其当前频率）
    void write(uint8_t idx, uint32_t duty, bool low_freq = false);

    // 写入单通道独立 PFM 输出（自动设定该通道专属定时器的精确 Q10.8 频率 + 14bit 占空比，
    // 严格按“不产生正向脉宽过冲”的顺序更新寄存器）
    void writePfm(uint8_t idx, uint32_t duty, double freq_hz);

    // 读取硬件当前占空比、所处频段与精确实际频率
    uint32_t currentDuty(uint8_t idx) const;
    bool     isLowFreq(uint8_t idx) const;
    double   currentFreqHz(uint8_t idx) const;
    double   actualLowFreqHz(uint8_t idx = 0) const { return (idx <= 1) ? lf_actual_hz_[idx] : 0.0; }
    uint32_t lowFreqDivQ8(uint8_t idx = 0) const { return (idx <= 1) ? lf_div_q8_[idx] : 0; }

private:
    bool setChannelPfmDiv(uint8_t idx, uint32_t div_q8, uint8_t lf_res_bits);

    bool     ready_           = false;
    bool     lf_ready_        = false;
    uint8_t  gpio_[2]         = {0, 0};
    uint32_t hf_freq_hz_      = 19500;
    uint32_t hf_duty_limit_   = 4095;
    uint32_t lf_duty_limit_   = 16383;
    uint8_t  lf_res_bits_     = 14;
    uint32_t lf_div_q8_[2]    = {0, 0};
    double   lf_actual_hz_[2] = {0.0, 0.0};
    uint32_t last_duty_[2]    = {0, 0};
    bool     low_freq_[2]     = {false, false};
};
