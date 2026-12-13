#include "light_engine.h"
#include "config.h"
#include <math.h>

namespace {

inline float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

#if ENABLE_MOONLIGHT_LF
// 方案 B（死区以上全高频 19.5kHz + 死区内锁定安全脉宽的独立变频 PFM）：
//   内部统一在 14bit 线性有效光通量空间（0..PWM_MOON_DUTY_MAX）进行混光与渐变插值：
//   * 单路高于 19.5kHz 死区（DUTY_MIN_WARM / COOL）时，运行在共享 19.5kHz/12bit 高频定时器；
//   * 单路低于 19.5kHz 死区时，暖/冷各自运行在独立 14bit PFM 定时器（TIMER_1/2），
//     将单次脉宽锁死在安全黄金宽度（暖 4.2us / 冷 3.2us，严格 < 5.3us 频闪带），
//     通过连续改变重复频率（250Hz ~ ~1900Hz）实现无台阶、无频闪坑、等光效衔接的极暗调光。
constexpr uint32_t kHfLossW = (PWM_HF_LOSS_WARM < DUTY_MIN_WARM) ? PWM_HF_LOSS_WARM : (DUTY_MIN_WARM - 1u);
constexpr uint32_t kHfLossC = (PWM_HF_LOSS_COOL < DUTY_MIN_COOL) ? PWM_HF_LOSS_COOL : (DUTY_MIN_COOL - 1u);

constexpr double kPfmTonUsW      = (double)PWM_PFM_TON_WARM_US;
constexpr double kPfmTonUsC      = (double)PWM_PFM_TON_COOL_US;
constexpr double kPfmLossUsW     = (double)PWM_PFM_LOSS_WARM_US;
constexpr double kPfmLossUsC     = (double)PWM_PFM_LOSS_COOL_US;
constexpr double kPfmFadeMinUsW  = (double)PWM_PFM_FADE_MIN_WARM_US;
constexpr double kPfmFadeMinUsC  = (double)PWM_PFM_FADE_MIN_COOL_US;
constexpr double kPfmEffUsW      = (kPfmTonUsW > kPfmLossUsW + 0.2) ? (kPfmTonUsW - kPfmLossUsW) : 0.2;
constexpr double kPfmEffUsC      = (kPfmTonUsC > kPfmLossUsC + 0.2) ? (kPfmTonUsC - kPfmLossUsC) : 0.2;

// 由高频死区门限自动反算 14bit 有效占空比切换点：
//   eff >= kLfEnter 时 effToHfDuty(eff) 严格 >= DUTY_MIN_WARM / DUTY_MIN_COOL
constexpr uint32_t hfDutyToEffCeil(uint32_t hw_target, uint32_t hf_loss) {
    return (hw_target <= hf_loss) ? 1u : (uint32_t)(
        (((uint64_t)(hw_target - hf_loss) * PWM_MOON_DUTY_MAX)
         + (uint64_t)(PWM_DUTY_MAX - hf_loss - 1u))
        / (uint64_t)(PWM_DUTY_MAX - hf_loss));
}

constexpr uint32_t kLfEnterW = hfDutyToEffCeil(DUTY_MIN_WARM, kHfLossW);
constexpr uint32_t kLfExitW  = hfDutyToEffCeil(DUTY_MIN_WARM + PWM_LF_HYST_HF, kHfLossW);
constexpr uint32_t kLfEnterC = hfDutyToEffCeil(DUTY_MIN_COOL, kHfLossC);
constexpr uint32_t kLfExitC  = hfDutyToEffCeil(DUTY_MIN_COOL + PWM_LF_HYST_HF, kHfLossC);

// 最低 PFM 频率（PWM_PFM_FREQ_MIN_HZ）下对应的单路最小有效光通量：
//   eff_min = round(t_eff_us * f_min / 1e6 * 16383)
constexpr uint32_t kMoonMinEffRawW = (uint32_t)((kPfmEffUsW * (double)PWM_PFM_FREQ_MIN_HZ * (double)PWM_MOON_DUTY_MAX / 1000000.0) + 0.5);
constexpr uint32_t kMoonMinEffRawC = (uint32_t)((kPfmEffUsC * (double)PWM_PFM_FREQ_MIN_HZ * (double)PWM_MOON_DUTY_MAX / 1000000.0) + 0.5);
constexpr uint32_t kMoonMinEffW    = (kMoonMinEffRawW < 1u) ? 1u : ((kMoonMinEffRawW >= kLfEnterW) ? (kLfEnterW - 1u) : kMoonMinEffRawW);
constexpr uint32_t kMoonMinEffC    = (kMoonMinEffRawC < 1u) ? 1u : ((kMoonMinEffRawC >= kLfEnterC) ? (kLfEnterC - 1u) : kMoonMinEffRawC);
constexpr uint32_t kEffMin         = kMoonMinEffW + kMoonMinEffC;

// 满亮上限：预留两路高频启动损耗余量，确保任意混色 100% 亮度下 hw_w + hw_c <= PWM_DUTY_MAX(4095)
constexpr uint32_t kEffMax = (PWM_MOON_DUTY_MAX > ((kHfLossW + kHfLossC) * 4u + kEffMin))
                           ? (PWM_MOON_DUTY_MAX - (kHfLossW + kHfLossC) * 4u)
                           : kEffMin;

inline uint32_t effToHfDuty(uint32_t eff, uint32_t hf_loss) {
    if (eff == 0) return 0;
    const uint32_t span = (PWM_DUTY_MAX > hf_loss) ? (PWM_DUTY_MAX - hf_loss) : 1;
    uint32_t hw = hf_loss + (uint32_t)lroundf((float)eff * (float)span / (float)PWM_MOON_DUTY_MAX);
    if (hw < 1) hw = 1;
    if (hw > PWM_DUTY_MAX) hw = PWM_DUTY_MAX;
    return hw;
}
#else
#if ENABLE_DEADZONE_LIMIT
// 单路死区偏移：有效占空比 eff=1 时对应硬件 DUTY_MIN_WARM / DUTY_MIN_COOL，
// 恰好跨过 LGS63042EP 在 19.5kHz/12bit 下的单路起亮门限；eff=0 时直接输出 0（彻底关断）。
constexpr uint32_t kDeadW  = (DUTY_MIN_WARM > 1) ? (DUTY_MIN_WARM - 1) : 0;
constexpr uint32_t kDeadC  = (DUTY_MIN_COOL > 1) ? (DUTY_MIN_COOL - 1) : 0;

// 最小有效总占空比 = 2：保证任意混合色温下，暖/冷两路至少各分到 1 级有效占空比
constexpr uint32_t kEffMin = 2;
#else
// 已关闭死区限制：无死区偏移，硬件直接输出 1~PWM_DUTY_MAX (4095)
constexpr uint32_t kDeadW  = 0;
constexpr uint32_t kDeadC  = 0;
constexpr uint32_t kEffMin = 1;
#endif

// 最大有效总占空比：即使两路同时叠加死区偏移，硬件总占空比也严格 <= PWM_DUTY_MAX(4095)
constexpr uint32_t kEffMax = (PWM_DUTY_MAX > (kDeadW + kDeadC + kEffMin))
                           ? (PWM_DUTY_MAX - kDeadW - kDeadC)
                           : kEffMin;

inline uint32_t toHwDuty(uint32_t eff, uint32_t dead) {
    if (eff == 0) return 0;
    const uint32_t hw = dead + eff;
    return (hw > PWM_DUTY_MAX) ? PWM_DUTY_MAX : hw;
}
#endif

// CIE 1931 L* -> 相对光通量 Y (0.0 ~ 1.0)：
//   * L* <= 8 (b <= 0.08)：线性段 Y = L* / 903.2963，暗端斜率恒正，消除幂函数斜率归零导致的空转死档；
//   * L* >  8 (b >  0.08)：三次方段 Y = ((L* + 16) / 116)^3，在 L*=8 处函数值与一阶导数均严格连续，
//     50% 视觉明度对应约 18.42% 物理功率（标准视觉中灰），全量程人眼明度感知均匀平滑。
inline float cie1931Luminance(float b) {
    const float L = b * 100.0f;
    if (L <= 8.0f) {
        return L / 903.2963f;
    }
    const float f = (L + 16.0f) / 116.0f;
    return f * f * f;
}

}  // namespace

// ---------------------------------------------------------------------------
// 初始化
// ---------------------------------------------------------------------------
bool LightEngine::begin() {
#if ENABLE_MOONLIGHT_LF
    if (!pwm_.begin(PIN_PWM_WARM, PIN_PWM_COOL,
                    PWM_FREQ_HZ, PWM_RES_BITS,
                    PWM_PFM_FREQ_MIN_HZ, PWM_MOON_RES_BITS)) {
        return false;
    }
#else
    if (!pwm_.begin(PIN_PWM_WARM, PIN_PWM_COOL, PWM_FREQ_HZ, PWM_RES_BITS)) {
        return false;
    }
#endif
    out_w_ = out_c_ = 0;
    target_w_ = target_c_ = 0;
    tw_active_ = false;
    return true;
}

// ---------------------------------------------------------------------------
// 写入 LEDC 硬件输出
//   * ENABLE_MOONLIGHT_LF=1：输入为统一 14bit 有效占空比 (0..kEffMax)：
//       - 死区以上：输出共享 19.5kHz/12bit（零频闪、无啸叫）；
//       - 死区以下：按锁定安全脉宽（暖 4.2us / 冷 3.2us）动态计算专属 PFM 频率与 14bit 占空比，
//         保证脉宽始终高于起亮死区且严格低于 5.3us 频闪临界区。
//   * ENABLE_MOONLIGHT_LF=0：输入为纯 12bit 硬件占空比 (0..PWM_DUTY_MAX)。
// ---------------------------------------------------------------------------
void LightEngine::writeHardware(uint32_t hw_w, uint32_t hw_c) {
#if ENABLE_MOONLIGHT_LF
    const uint32_t eff[2]      = { hw_w, hw_c };
    const uint32_t enter_th[2] = { kLfEnterW, kLfEnterC };
    const uint32_t exit_th[2]  = { kLfExitW,  kLfExitC  };
    const uint32_t hf_loss[2]  = { kHfLossW,  kHfLossC  };
    const uint32_t min_eff[2]  = { kMoonMinEffW,   kMoonMinEffC   };
    const double   ton_us[2]   = { kPfmTonUsW,     kPfmTonUsC     };
    const double   fade_min[2] = { kPfmFadeMinUsW, kPfmFadeMinUsC };
    const double   eff_us[2]   = { kPfmEffUsW,     kPfmEffUsC     };

    for (uint8_t i = 0; i < 2; ++i) {
        if (eff[i] == 0) {
            // 0 亮度保持绑定在专属 PFM 定时器并回位到最低频率，0 -> 1 起亮无需切定时器，彻底防爆闪
            pwm_.writePfm(i, 0, PWM_PFM_FREQ_MIN_HZ);
            continue;
        }

        bool use_pfm = pwm_.isLowFreq(i);
        if (!use_pfm && eff[i] < enter_th[i]) {
            use_pfm = true;
        } else if (use_pfm && eff[i] >= exit_th[i]) {
            use_pfm = false;
        }

        if (use_pfm) {
            // 由目标有效占空比反算 PFM 重复频率：f = (eff / 16383) / (t_eff_us * 1e-6)
            double f_pfm = ((double)eff[i] * 1000000.0) / ((double)PWM_MOON_DUTY_MAX * eff_us[i]);
            uint32_t hw_pfm = 0;

            if (f_pfm >= (double)PWM_PFM_FREQ_MIN_HZ) {
                if (f_pfm > 4880.0) f_pfm = 4880.0;
                // 锁定安全脉宽 t_on 不变：hw = round(t_on_us * f_pfm / 1e6 * 16383)
                hw_pfm = (uint32_t)llround((ton_us[i] * f_pfm * (double)PWM_MOON_DUTY_MAX) / 1000000.0);
            } else {
                // 开关灯瞬态淡入/淡出末段（0 < eff < min_eff）：频率钳位在 PWM_PFM_FREQ_MIN_HZ，
                // 脉宽在各自真实起灭门限 fade_min（暖 3.1us / 冷 0.7us）与 ton_us（4.2us / 3.2us）间线性过渡，
                // 避免暖白因起灭门限更高而在淡入滞后或淡出提前熄灭。
                f_pfm = (double)PWM_PFM_FREQ_MIN_HZ;
                const double span_us = (ton_us[i] > fade_min[i]) ? (ton_us[i] - fade_min[i]) : 0.0;
                const double cur_ton = fade_min[i] + span_us * ((double)eff[i] / (double)min_eff[i]);
                hw_pfm = (uint32_t)llround((cur_ton * f_pfm * (double)PWM_MOON_DUTY_MAX) / 1000000.0);
            }

            if (hw_pfm < 1u) hw_pfm = 1u;
            if (hw_pfm > PWM_MOON_DUTY_MAX) hw_pfm = PWM_MOON_DUTY_MAX;
            pwm_.writePfm(i, hw_pfm, f_pfm);
        } else {
            pwm_.write(i, effToHfDuty(eff[i], hf_loss[i]), false);
        }
    }
#else
    pwm_.write(0, hw_w);
    pwm_.write(1, hw_c);
#endif
}

// ---------------------------------------------------------------------------
// 亮度 -> 有效总占空比（kEffMin ~ kEffMax）
//   在扣除各路死区后的“有效发光区间”内做 CIE 1931 L* 视觉明度映射：
//     eff_total = kEffMin + (kEffMax - kEffMin) * CIE1931(brightness)
//   无论单路还是双路混光，总有效电流恒定，暗端无空档，全量程明度变化均匀。
// ---------------------------------------------------------------------------
uint32_t LightEngine::totalDutyOf(float b) const {
    b = clampf(b, 0.0f, 1.0f);
    if (b <= 0.0005f) return 0;

    float d = (float)kEffMin
            + (float)(kEffMax - kEffMin) * cie1931Luminance(b);
    if (d > (float)kEffMax) d = (float)kEffMax;
    if (d < (float)kEffMin) d = (float)kEffMin;
    return (uint32_t)lroundf(d);
}

// ---------------------------------------------------------------------------
// 亮度 + 色温 -> 两路稳态目标（总有效电流守恒）
//   * ENABLE_MOONLIGHT_LF=1：输出统一 14bit 有效占空比，任意混合色温下两路均满足
//     >= kMoonMinEffW / kMoonMinEffC（对应 400Hz 下 >= 1.5~1.8us 稳定宽脉冲）；
//   * ENABLE_MOONLIGHT_LF=0：输出 12bit 硬件占空比（含单路死区补偿）。
// ---------------------------------------------------------------------------
void LightEngine::calcTarget(uint32_t &warm, uint32_t &cool) const {
    if (!on_ || bright_ <= 0.0005f) {
        warm = 0;
        cool = 0;
        return;
    }

    uint32_t total = totalDutyOf(bright_);
    if (total == 0) {
        warm = 0;
        cool = 0;
        return;
    }
    if (total < kEffMin) total = kEffMin;
    if (total > kEffMax) total = kEffMax;

    uint32_t eff_w = 0;
    uint32_t eff_c = 0;

    // 色温两端（纯暖 3000K / 纯冷 5700K）：另一路彻底关断（0）
    if (cct_ <= 0.0005f) {
        eff_w = total;
        eff_c = 0;
    } else if (cct_ >= 0.9995f) {
        eff_w = 0;
        eff_c = total;
    } else {
        uint32_t c = (uint32_t)lroundf((float)total * cct_);
#if ENABLE_MOONLIGHT_LF
        // 混合色温：两路分别不低于各自的微光区稳定宽脉冲下限，保证稳态绝不进入打嗝区
        if (c < kMoonMinEffC) c = kMoonMinEffC;
        if (c > total - kMoonMinEffW) c = total - kMoonMinEffW;
#elif ENABLE_DEADZONE_LIMIT
        // 混合色温：两路都至少保留 1 级有效占空比（映射为硬件 >= DUTY_MIN_WARM / COOL），
        // 确保任意亮度下两路同时跨过死区起亮，不会出现某一路滞后点亮或暗端丢色。
        if (c < 1) c = 1;
        if (c > total - 1) c = total - 1;
#else
        if (c > total) c = total;
#endif
        eff_w = total - c;
        eff_c = c;
    }

#if ENABLE_MOONLIGHT_LF
    warm = eff_w;
    cool = eff_c;
#else
    warm = toHwDuty(eff_w, kDeadW);
    cool = toHwDuty(eff_c, kDeadC);
#endif
}

// ---------------------------------------------------------------------------
// 按“距离当前输出多远”决定本次渐变时长
//   取两路变化量的较大值 * FADE_MS_PER_DUTY，再钳到 [MIN, MAX]。
//   两路用同一时长 => 过渡过程中不会偏色。
// ---------------------------------------------------------------------------
uint32_t LightEngine::fadeMsForDistance(uint32_t warm, uint32_t cool, bool nudge) const {
    const uint32_t d0 = (warm > out_w_) ? (warm - out_w_) : (out_w_ - warm);
    const uint32_t d1 = (cool > out_c_) ? (cool - out_c_) : (out_c_ - cool);
    const uint32_t d  = (d0 > d1) ? d0 : d1;

    const uint32_t lo = nudge ? (uint32_t)FADE_MS_NUDGE_MIN : (uint32_t)FADE_MS_MIN;
    const uint32_t hi = nudge ? (uint32_t)FADE_MS_NUDGE_MAX : (uint32_t)FADE_MS_MAX;

#if ENABLE_MOONLIGHT_LF
    uint32_t ms = (d * FADE_MS_PER_DUTY + 2u) / 4u;    // 14bit 折算回 12bit 等效距离
#else
    uint32_t ms = d * FADE_MS_PER_DUTY;
#endif
    if (ms < lo) ms = lo;
    if (ms > hi) ms = hi;
    return ms;
}

// ---------------------------------------------------------------------------
// 启动一段渐变：从“当前输出”出发，避免中途改变目标时出现跳变
//   * ENABLE_MOONLIGHT_LF=1：开关灯在统一 14bit 线性光通量空间采用 gamma=2.2 感知均匀曲线，
//     两路同指数 => 全程色温恒定，平滑滑入 400Hz 微光区并同步柔和熄灭/点亮；
//   * ENABLE_MOONLIGHT_LF=0：沿用 12bit 死区对数比匹配幂指数，确保暖/冷同步跨过高频起灭门限；
//   * 已点亮期间的调光/调色温保持纯线性插值（tw_gamma = 1.0）。
// ---------------------------------------------------------------------------
void LightEngine::beginTween(uint32_t warm, uint32_t cool, uint32_t ms) {
    tw_from_w_  = out_w_;
    tw_from_c_  = out_c_;
    tw_to_w_    = warm;
    tw_to_c_    = cool;
    tw_start_   = millis();
    tw_dur_     = (ms < 1) ? 1 : ms;
    tw_gamma_w_ = 1.0f;
    tw_gamma_c_ = 1.0f;
    tw_is_off_  = false;

    const bool to_zero   = (warm == 0 && cool == 0 && (out_w_ > 0 || out_c_ > 0));
    const bool from_zero = (out_w_ == 0 && out_c_ == 0 && (warm > 0 || cool > 0));
#if ENABLE_MOONLIGHT_LF
    if (to_zero || from_zero) {
        constexpr float kBaseGamma = 2.2f;
        constexpr float kMaxGamma  = 4.0f;
        tw_is_off_  = to_zero;
        tw_gamma_w_ = kBaseGamma;
        tw_gamma_c_ = kBaseGamma;

        // 任意偏暖/偏冷混合色温下，按两路起始值到各自 PFM 末段门限的对数比匹配幂指数，
        // 保证两路在完全同一时刻进入 400Hz 末段并同步跨过起灭门限。
        const uint32_t ref_w = to_zero ? out_w_ : warm;
        const uint32_t ref_c = to_zero ? out_c_ : cool;
        if (ref_w > kMoonMinEffW && ref_c > kMoonMinEffC) {
            const float lw = logf((float)ref_w / (float)kMoonMinEffW);
            const float lc = logf((float)ref_c / (float)kMoonMinEffC);
            if (lw > 0.01f && lc > 0.01f) {
                if (lc >= lw) {
                    tw_gamma_w_ = kBaseGamma;
                    tw_gamma_c_ = clampf(kBaseGamma * (lc / lw), kBaseGamma, kMaxGamma);
                } else {
                    tw_gamma_c_ = kBaseGamma;
                    tw_gamma_w_ = clampf(kBaseGamma * (lw / lc), kBaseGamma, kMaxGamma);
                }
            }
        }
    }
#elif ENABLE_DEADZONE_LIMIT
    if (to_zero || from_zero) {
        constexpr float kBaseGamma = 1.0f;
        constexpr float kMaxGamma  = 4.0f;
        tw_is_off_  = to_zero;
        tw_gamma_w_ = kBaseGamma;
        tw_gamma_c_ = kBaseGamma;

        const uint32_t ref_w = to_zero ? out_w_ : warm;
        const uint32_t ref_c = to_zero ? out_c_ : cool;
        if (kDeadW > 0 && kDeadC > 0 && ref_w > kDeadW && ref_c > kDeadC) {
            const float lw = logf((float)ref_w / (float)kDeadW);
            const float lc = logf((float)ref_c / (float)kDeadC);
            if (lw > 0.01f && lc > 0.01f) {
                if (lc >= lw) {
                    tw_gamma_w_ = kBaseGamma;
                    tw_gamma_c_ = clampf(kBaseGamma * (lc / lw), kBaseGamma, kMaxGamma);
                } else {
                    tw_gamma_c_ = kBaseGamma;
                    tw_gamma_w_ = clampf(kBaseGamma * (lw / lc), kBaseGamma, kMaxGamma);
                }
            }
        }
    }
#else
    (void)to_zero;
    (void)from_zero;
#endif

    tw_active_ = true;

    // 让下一帧就能推进一次（处理 millis() 从 0 附近起步的回绕也安全）
    last_tick_ = tw_start_ - TWEEN_TICK_MS;
}

// ---------------------------------------------------------------------------
// 按经过时间在硬件占空比空间（0..PWM_DUTY_MAX）单段连续平滑插值，直接写入 LEDC
// ---------------------------------------------------------------------------
void LightEngine::stepTween() {
    const uint32_t now     = millis();
    const uint32_t elapsed = now - tw_start_;

    if (elapsed >= tw_dur_ || tw_dur_ <= 1) {
        out_w_     = tw_to_w_;
        out_c_     = tw_to_c_;
        tw_active_ = false;
    } else {
        const float k = (float)elapsed / (float)tw_dur_;
        if (tw_is_off_) {
            // 淡出：hw(k) = from * (1 - k)^gamma，丝滑减速归零；
            // 未到终点前非零通道至少保持 1（避免两路因取整误差差 1~2 帧先后落 0），终点帧严格同时归零。
            const float inv = 1.0f - k;
            if (tw_from_w_ > 0) {
                out_w_ = (uint32_t)lroundf((float)tw_from_w_ * powf(inv, tw_gamma_w_));
                if (out_w_ == 0) out_w_ = 1;
            } else {
                out_w_ = 0;
            }
            if (tw_from_c_ > 0) {
                out_c_ = (uint32_t)lroundf((float)tw_from_c_ * powf(inv, tw_gamma_c_));
                if (out_c_ == 0) out_c_ = 1;
            } else {
                out_c_ = 0;
            }
        } else if (tw_from_w_ == 0 && tw_from_c_ == 0 && (tw_gamma_w_ != 1.0f || tw_gamma_c_ != 1.0f)) {
            // 淡入：hw(k) = to * k^gamma，暗端柔缓起步且暖/冷同步跨过起亮门限
            out_w_ = (tw_to_w_ > 0) ? (uint32_t)lroundf((float)tw_to_w_ * powf(k, tw_gamma_w_)) : 0;
            out_c_ = (tw_to_c_ > 0) ? (uint32_t)lroundf((float)tw_to_c_ * powf(k, tw_gamma_c_)) : 0;
        } else {
            out_w_ = (uint32_t)lroundf((float)tw_from_w_ +
                                       ((float)tw_to_w_ - (float)tw_from_w_) * k);
            out_c_ = (uint32_t)lroundf((float)tw_from_c_ +
                                       ((float)tw_to_c_ - (float)tw_from_c_) * k);
        }
    }

    writeHardware(out_w_, out_c_);
}

// ---------------------------------------------------------------------------
// 主循环调度
// ---------------------------------------------------------------------------
void LightEngine::update() {
    uint32_t w, c;
    calcTarget(w, c);

    // 目标变化 -> 从当前输出重新开始一段渐变（旧的渐变直接被接管，无跳变）
    if (w != target_w_ || c != target_c_) {
        uint32_t ms = next_fade_ms_;
        if (ms == 0) {
            ms = fadeMsForDistance(w, c, nudge_fade_); // 普通调节：区分旋钮跟手过渡与云端平滑过渡
        } else {
            next_fade_ms_ = 0;                         // 开关灯指定的时长只生效一次
        }
        nudge_fade_ = false;
        beginTween(w, c, ms);
        target_w_ = w;
        target_c_ = c;
    } else if (next_fade_ms_ != 0 || nudge_fade_) {
        // 防御：同帧内相反开关操作抵消或量化值未变时，清掉残留的一次性时长标志
        next_fade_ms_ = 0;
        nudge_fade_   = false;
    }

    if (!tw_active_) return;

    const uint32_t now = millis();
    if ((now - last_tick_) < TWEEN_TICK_MS) return;
    last_tick_ = now;
    stepTween();
}

// ---------------------------------------------------------------------------
// 开关灯
// ---------------------------------------------------------------------------
void LightEngine::setPower(bool on, bool animate) {
    if (on_ == on) return;
    on_ = on;
    // 若上次是通过旋钮把亮度旋到 0 熄灭的，单击或云端开灯时自动恢复到可见唤醒亮度
    if (on_ && bright_ <= 0.0005f) {
        bright_ = BRIGHT_WAKE_ON_ZERO;
    }
    if (!animate) {
        next_fade_ms_ = 1;
    } else {
        // 开关灯渐变时长随亮度线性缩放：亮度越低越短，满亮达到 FADE_MS_ON / FADE_MS_OFF
        const float lo = on ? (float)FADE_MS_ON_MIN : (float)FADE_MS_OFF_MIN;
        const float hi = on ? (float)FADE_MS_ON     : (float)FADE_MS_OFF;
        const float b  = clampf(bright_, 0.0f, 1.0f);
        next_fade_ms_  = (uint32_t)lroundf(lo + (hi - lo) * b);
    }
    state_dirty_  = true;
}

void LightEngine::setPowerAdaptive(bool on) {
    if (on_ == on) return;
    on_ = on;
    if (on_ && bright_ <= 0.0005f) {
        bright_ = BRIGHT_WAKE_ON_ZERO;
    }
    next_fade_ms_ = 0;  // 0 触发 update() 中的 fadeMsForDistance 自适应时长(25~400ms)
    state_dirty_  = true;
}

void LightEngine::setBrightness(float b) {
    b = clampf(b, BRIGHT_MIN, 1.0f);
    if (b <= 0.0005f) b = 0.0f;
    if (fabsf(b - bright_) < 0.0005f) return;
    bright_       = b;
    state_dirty_  = true;
    // 亮度设为 0 时同步置为关断，避免逻辑状态显示 ON 但灯全灭
    if (bright_ == 0.0f && on_) {
        on_           = false;
        next_fade_ms_ = 0;
    }
}

void LightEngine::setCct(float t) {
    t = clampf(t, 0.0f, 1.0f);
    if (fabsf(t - cct_) < 0.0005f) return;
    cct_          = t;
    state_dirty_  = true;
}

// ---------------------------------------------------------------------------
// 旋钮调亮度：基于真实旋转角速度（相邻格时间差 dt）的平滑加速
//   * 慢拧（dt >= BRIGHT_VEL_SLOW_MS=160ms）：恒定最小步进 3/1000（0.3%/格），
//     匀速慢拧多少格都均匀上升，绝不会越拧越猛；
//   * 中快拧（20ms < dt < 160ms）：经一阶平滑后按速度二次曲线连续放大步进；
//   * 快甩（dt <= BRIGHT_VEL_FAST_MS=20ms）：达最大步进 55/1000（约 18 格拉满全程）；
//   * 同时按 elapsed / |steps| 折算单格间隔，使无线旋钮 25ms 合包发送获得与本地旋钮一致的手感。
// ---------------------------------------------------------------------------
void LightEngine::nudgeBrightness(int steps) {
    if (steps == 0) return;

    const uint32_t now     = millis();
    const int8_t   cur_dir = (steps > 0) ? 1 : -1;
    const float    dir     = (float)cur_dir;
    int n = (steps > 0) ? steps : -steps;
    if (n > 20) n = 20;

    const bool is_fresh = (!has_nudge_ || cur_dir != last_nudge_dir_ ||
                           (uint32_t)(now - last_nudge_ms_) > BRIGHT_ACCEL_TIMEOUT_MS);
    uint32_t dt_step = BRIGHT_VEL_SLOW_MS;
    if (is_fresh) {
        vel_dt_ms_ = BRIGHT_VEL_SLOW_MS;
        // 若停顿后的首包已合并了多格（无线旋钮 25ms 合包快甩），第 1 格按慢拧起步，
        // 同包后续格按 25ms 窗口内的真实单格间隔参与滤波，保证与本地逐格采样完全一致
        if (n > 1) {
            dt_step = 25u / (uint32_t)n;
            if (dt_step < 1) dt_step = 1;
        }
    } else {
        const uint32_t elapsed = (uint32_t)(now - last_nudge_ms_);
        dt_step = elapsed / (uint32_t)n;
        if (dt_step < 1) dt_step = 1;
        if (dt_step > BRIGHT_VEL_SLOW_MS) dt_step = BRIGHT_VEL_SLOW_MS;
    }

    const float prev_b = bright_;

    for (int i = 0; i < n; ++i) {
        if (!(is_fresh && i == 0)) {
            vel_dt_ms_ = (vel_dt_ms_ + dt_step) / 2;
        }

        uint32_t step_pm = STEP_BRIGHT_MIN_PM;
        if (vel_dt_ms_ < BRIGHT_VEL_SLOW_MS) {
            if (vel_dt_ms_ <= BRIGHT_VEL_FAST_MS) {
                step_pm = STEP_BRIGHT_MAX_PM;
            } else {
                const float u = (float)(BRIGHT_VEL_SLOW_MS - vel_dt_ms_) /
                                (float)(BRIGHT_VEL_SLOW_MS - BRIGHT_VEL_FAST_MS);
                step_pm = (uint32_t)STEP_BRIGHT_MIN_PM +
                          (uint32_t)lroundf((float)(STEP_BRIGHT_MAX_PM - STEP_BRIGHT_MIN_PM) * u * u);
            }
        }

        // 特例 1：从 0 熄灭顺时针拧亮的第 1 格先落在 1/1000（硬件最暗起亮档 eff=2），不跳过最低亮度
        if (bright_ <= 0.0005f && cur_dir > 0) {
            bright_ = 0.001f;
            continue;
        }

        float nb = bright_ + dir * ((float)step_pm / 1000.0f);
        if (nb >= 1.0f) {
            bright_ = 1.0f;
            break;
        }
        if (nb <= BRIGHT_MIN + 0.0005f) {
            // 特例 2：慢拧微调向下时，若当前还在 1/1000 之上，先停一次最暗档 1/1000 再下一格熄灭
            if (cur_dir < 0 && step_pm <= (uint32_t)(STEP_BRIGHT_MIN_PM * 2) && bright_ > 0.0015f) {
                bright_ = 0.001f;
            } else {
                bright_ = BRIGHT_MIN;
            }
            break;
        }
        bright_ = nb;
    }

    has_nudge_      = true;
    last_nudge_ms_  = now;
    last_nudge_dir_ = cur_dir;
    nudge_fade_     = true;

    if (bright_ <= 0.0005f) {
        bright_ = 0.0f;
        if (on_) {
            on_           = false;
            next_fade_ms_ = 0;          // 旋钮旋至 0：快速跟手熄灭，不拖 2s 关灯渐变
            state_dirty_  = true;
        }
    }

    if (fabsf(bright_ - prev_b) >= 0.0005f) {
        state_dirty_  = true;
    }
}

// ---------------------------------------------------------------------------
// 旋钮调色温：直接以 2% 为步进（同步启用紧凑跟手过渡）
// ---------------------------------------------------------------------------
void LightEngine::nudgeCct(int steps) {
    if (steps == 0) return;

    float t = cct_ + (float)steps * STEP_CCT;
    t = clampf(t, 0.0f, 1.0f);
    if (fabsf(t - cct_) < 0.0005f) return;

    cct_          = t;
    nudge_fade_   = true;
    state_dirty_  = true;
}

// ---------------------------------------------------------------------------
// 立即关断硬件输出（不等主循环）
//   用于 OTA onStart：ArduinoOTA.handle() 会独占 CPU，update() 不再被调度，
//   必须在这里直接写 LEDC 寄存器，否则升级期间灯会一直亮着。
// ---------------------------------------------------------------------------
void LightEngine::forceOff() {
    tw_active_ = false;
    out_w_     = 0;
    out_c_     = 0;
    // 同时把 target 归零：否则 OTA 中止、主循环恢复后，
    // calcTarget 得到的仍是旧目标（与 target_ 相同），update() 会认为“已到位”而不再输出，
    // 灯就会一直黑着。归零后 update() 会自动淡入回原状态。
    target_w_  = 0;
    target_c_  = 0;

    writeHardware(0, 0);
    // 不改 on_：灯的逻辑开关状态保持原样，重启后按 NVS 记忆恢复
}

// ---------------------------------------------------------------------------
// 立即输出当前目标值（不做渐变）
// ---------------------------------------------------------------------------
void LightEngine::reapplyNow() {
    uint32_t w, c;
    calcTarget(w, c);

    tw_active_    = false;
    out_w_        = w;
    out_c_        = c;
    target_w_     = w;
    target_c_     = c;
    next_fade_ms_ = 0;      // 清掉可能残留的一次性时长
    nudge_fade_   = false;

    writeHardware(w, c);
}

bool LightEngine::takeDirty() {
    bool d = state_dirty_;
    state_dirty_ = false;
    return d;
}
