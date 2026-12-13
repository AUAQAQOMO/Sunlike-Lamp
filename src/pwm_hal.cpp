#include "pwm_hal.h"
#include "config.h"
#include <driver/ledc.h>
#include <math.h>

namespace {

const ledc_mode_t    kMode       = LEDC_LOW_SPEED_MODE;                // ESP32-C3 只有一个 LEDC 组
const ledc_timer_t   kTimerHf    = LEDC_TIMER_0;                       // 高频共享定时器（19.5kHz / 12bit）
const ledc_timer_t   kTimerLf[2] = { LEDC_TIMER_1, LEDC_TIMER_2 };     // 暖/冷独立 PFM 定时器（14bit）
const ledc_channel_t kChannel[2] = { LEDC_CHANNEL_0, LEDC_CHANNEL_1 };

constexpr double   kApbClkHz  = 80000000.0;             // ESP32-C3 APB 时钟 80MHz
constexpr uint32_t kDivQ8Min  = 256u;                   // 分频系数下限 1.000 (256/256)
constexpr uint32_t kDivQ8Max  = (1024u << 8) - 1u;      // 分频系数上限 1023.996 (Q10.8)

}  // namespace

bool PwmHal::begin(uint8_t gpio_warm, uint8_t gpio_cool,
                   uint32_t freq_hz, uint8_t res_bits,
                   double lf_freq_hz, uint8_t lf_res_bits) {
    gpio_[0]         = gpio_warm;
    gpio_[1]         = gpio_cool;
    hf_freq_hz_      = freq_hz;
    hf_duty_limit_   = (1u << res_bits) - 1u;
    lf_ready_        = false;
    lf_duty_limit_   = hf_duty_limit_;
    lf_div_q8_[0]    = lf_div_q8_[1]    = 0;
    lf_actual_hz_[0] = lf_actual_hz_[1] = 0.0;
    last_duty_[0]    = last_duty_[1]    = 0;
    low_freq_[0]     = low_freq_[1]     = false;

    // 复位期间 GPIO 为浮空，LGS63042 的 EN 靠内部 800k 下拉保持关断；
    // 先写 LOW 到输出寄存器再置 OUTPUT，彻底消除引脚配置瞬间的微秒级毛刺脉冲。
    digitalWrite(gpio_warm, LOW);
    pinMode(gpio_warm, OUTPUT);
    digitalWrite(gpio_cool, LOW);
    pinMode(gpio_cool, OUTPUT);

    ledc_timer_config_t tcfg = {};
    tcfg.speed_mode      = kMode;
    tcfg.duty_resolution = static_cast<ledc_timer_bit_t>(res_bits);
    tcfg.timer_num       = kTimerHf;
    tcfg.freq_hz         = freq_hz;
    tcfg.clk_cfg         = LEDC_USE_APB_CLK;            // 80MHz APB 时钟：支持 19.5kHz / 12bit (4096 级)
    if (ledc_timer_config(&tcfg) != ESP_OK) {
        return false;                                    // 频率/分辨率组合非法
    }

    ready_ = true;

    if (lf_freq_hz > 0.0 && lf_res_bits > 0) {
        if (!setLowFreq(lf_freq_hz, lf_res_bits)) {
            ready_ = false;
            return false;
        }
    }

    for (int i = 0; i < 2; ++i) {
        ledc_channel_config_t ccfg = {};
        ccfg.gpio_num   = gpio_[i];
        ccfg.speed_mode = kMode;
        ccfg.channel    = kChannel[i];
        ccfg.intr_type  = LEDC_INTR_DISABLE;
        ccfg.timer_sel  = lf_ready_ ? kTimerLf[i] : kTimerHf;
        ccfg.duty       = 0;
        ccfg.hpoint     = 0;
        if (ledc_channel_config(&ccfg) != ESP_OK) {
            ready_ = false;
            return false;
        }
        low_freq_[i] = lf_ready_;
    }

    return true;
}

bool PwmHal::setChannelPfmDiv(uint8_t idx, uint32_t div_q8, uint8_t lf_res_bits) {
    if (!ready_ || idx > 1 || lf_res_bits == 0 || lf_res_bits > 14) {
        return false;
    }
    if (div_q8 < kDivQ8Min || div_q8 > kDivQ8Max) {
        return false;
    }

    const double actual_hz = (kApbClkHz * 256.0) / ((double)div_q8 * (double)(1u << lf_res_bits));
    const uint32_t approx_hz = (actual_hz >= 1.0) ? (uint32_t)lround(actual_hz) : 1u;

    // 首次初始化（或位宽改变时）先走一次 ledc_timer_config 以正确打开该定时器的时钟源与分频树
    if (lf_div_q8_[idx] == 0 || lf_res_bits != lf_res_bits_) {
        ledc_timer_config_t lf_cfg = {};
        lf_cfg.speed_mode      = kMode;
        lf_cfg.duty_resolution = static_cast<ledc_timer_bit_t>(lf_res_bits);
        lf_cfg.timer_num       = kTimerLf[idx];
        lf_cfg.freq_hz         = approx_hz;
        lf_cfg.clk_cfg         = LEDC_USE_APB_CLK;
        if (ledc_timer_config(&lf_cfg) != ESP_OK) {
            return false;
        }
    }

    if (ledc_timer_set(kMode, kTimerLf[idx], div_q8, lf_res_bits, LEDC_APB_CLK) != ESP_OK) {
        return false;
    }

    lf_div_q8_[idx]    = div_q8;
    lf_actual_hz_[idx] = actual_hz;
    return true;
}

bool PwmHal::setLowFreqDiv(uint32_t div_q8, uint8_t lf_res_bits) {
    if (!setChannelPfmDiv(0, div_q8, lf_res_bits) ||
        !setChannelPfmDiv(1, div_q8, lf_res_bits)) {
        return false;
    }
    lf_duty_limit_ = (1u << lf_res_bits) - 1u;
    lf_res_bits_   = lf_res_bits;
    lf_ready_      = true;
    return true;
}

bool PwmHal::setLowFreq(double lf_freq_hz, uint8_t lf_res_bits) {
    if (!ready_ || lf_freq_hz <= 0.0 || lf_res_bits == 0 || lf_res_bits > 14) {
        return false;
    }
    const double raw = (kApbClkHz * 256.0) / (lf_freq_hz * (double)(1u << lf_res_bits));
    if (raw < (double)kDivQ8Min || raw > (double)kDivQ8Max) {
        return false;
    }
    return setLowFreqDiv((uint32_t)lround(raw), lf_res_bits);
}

void PwmHal::write(uint8_t idx, uint32_t duty, bool low_freq) {
    if (!ready_ || idx > 1) return;
    if (!lf_ready_) low_freq = false;

    const uint32_t limit = low_freq ? lf_duty_limit_ : hf_duty_limit_;
    if (duty > limit) duty = limit;

    if (duty == last_duty_[idx] && low_freq == low_freq_[idx]) {
        return;
    }

    if (low_freq != low_freq_[idx]) {
        // 防跨定时器切频爆闪：
        //   * 熄灭态(last_duty==0) 或 HF(12bit)->LF(14bit)：先切定时器再写新占空比，
        //     绝不把较大的 14bit 数值写到 12bit 高频定时器上造成 4x 爆闪；
        //   * LF(14bit)->HF(12bit)：先写较小的 12bit 占空比再切高频定时器，同样杜绝正向尖峰。
        if (last_duty_[idx] == 0 || low_freq) {
            ledc_bind_channel_timer(kMode, kChannel[idx], low_freq ? kTimerLf[idx] : kTimerHf);
            ledc_set_duty(kMode, kChannel[idx], duty);
            ledc_update_duty(kMode, kChannel[idx]);
        } else {
            ledc_set_duty(kMode, kChannel[idx], duty);
            ledc_bind_channel_timer(kMode, kChannel[idx], kTimerHf);
            ledc_update_duty(kMode, kChannel[idx]);
        }
        low_freq_[idx] = low_freq;
    } else {
        ledc_set_duty(kMode, kChannel[idx], duty);
        ledc_update_duty(kMode, kChannel[idx]);         // 下一个 PWM 周期生效
    }
    last_duty_[idx] = duty;
}

void PwmHal::writePfm(uint8_t idx, uint32_t duty, double freq_hz) {
    if (!ready_ || idx > 1) return;
    if (!lf_ready_) {
        write(idx, duty, false);
        return;
    }

    if (duty > lf_duty_limit_) duty = lf_duty_limit_;

    // 换算精确 Q10.8 分频系数，并避开 1.2MHz 的慢拍频区：
    //   1.2M / f_actual = 0.96 * div_q8，当 rem = div_q8 % 25 落在 0..4 或 21..24 时，
    //   与整数倍的距离 <= 0.16，在 480Hz 下会产生 < 77Hz 肉眼可见慢拍频；
    //   将其微移至 [5, 20]（频率偏移 < 0.2% 不可察觉），保证拍频恒 >= 96Hz 肉眼完全无感。
    const double raw = (freq_hz > 0.0)
        ? (kApbClkHz * 256.0) / (freq_hz * (double)(1u << lf_res_bits_))
        : (double)kDivQ8Max;
    uint32_t div_q8 = (raw < (double)kDivQ8Min) ? kDivQ8Min
                    : (raw > (double)kDivQ8Max) ? kDivQ8Max
                    : (uint32_t)lround(raw);
    const uint32_t rem = div_q8 % 25u;
    if (rem <= 4u && (div_q8 + (5u - rem)) <= kDivQ8Max) {
        div_q8 += (5u - rem);
    } else if (rem >= 21u && div_q8 >= (kDivQ8Min + (rem - 20u))) {
        div_q8 -= (rem - 20u);
    }

    if (low_freq_[idx] && duty == last_duty_[idx] && div_q8 == lf_div_q8_[idx]) {
        return;
    }

    if (!low_freq_[idx]) {
        // HF -> PFM：先配好该路专属 PFM 定时器的频率，再切定时器并写入新 14bit 占空比，绝无爆闪
        if (div_q8 != lf_div_q8_[idx]) {
            setChannelPfmDiv(idx, div_q8, lf_res_bits_);
        }
        ledc_bind_channel_timer(kMode, kChannel[idx], kTimerLf[idx]);
        ledc_set_duty(kMode, kChannel[idx], duty);
        ledc_update_duty(kMode, kChannel[idx]);
        low_freq_[idx] = true;
        last_duty_[idx] = duty;
        return;
    }

    // 已在 PFM 模式内变频调光：按不产生脉宽过冲的顺序同时更新分频器与占空比
    //   * 变亮（duty 增大、div_q8 减小、周期变短）：先缩短周期再增大 duty -> 脉宽绝不向上冲过 5.3us；
    //   * 变暗（duty 减小、div_q8 增大、周期变长）：先减小 duty 再拉长周期 -> 脉宽同样绝不向上过冲。
    if (duty >= last_duty_[idx]) {
        if (div_q8 != lf_div_q8_[idx]) {
            setChannelPfmDiv(idx, div_q8, lf_res_bits_);
        }
        if (duty != last_duty_[idx]) {
            ledc_set_duty(kMode, kChannel[idx], duty);
            ledc_update_duty(kMode, kChannel[idx]);
        }
    } else {
        ledc_set_duty(kMode, kChannel[idx], duty);
        ledc_update_duty(kMode, kChannel[idx]);
        if (div_q8 != lf_div_q8_[idx]) {
            setChannelPfmDiv(idx, div_q8, lf_res_bits_);
        }
    }
    last_duty_[idx] = duty;
}

uint32_t PwmHal::currentDuty(uint8_t idx) const {
    if (!ready_ || idx > 1) return 0;
    return ledc_get_duty(kMode, kChannel[idx]);
}

bool PwmHal::isLowFreq(uint8_t idx) const {
    if (!ready_ || idx > 1) return false;
    return low_freq_[idx];
}

double PwmHal::currentFreqHz(uint8_t idx) const {
    if (!ready_ || idx > 1) return 0.0;
    return low_freq_[idx] ? lf_actual_hz_[idx] : (double)hf_freq_hz_;
}
