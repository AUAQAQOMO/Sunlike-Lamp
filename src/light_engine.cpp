#include "light_engine.h"
#include "config.h"
#include <math.h>

namespace {

inline float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

// 单路死区偏移：有效占空比 eff=1 时对应硬件 DUTY_MIN_WARM / DUTY_MIN_COOL，
// 恰好跨过 LGS63042EP 在 19.5kHz/12bit 下的单路起亮门限；eff=0 时直接输出 0（彻底关断）。
constexpr uint32_t kDeadW  = (DUTY_MIN_WARM > 1) ? (DUTY_MIN_WARM - 1) : 0;
constexpr uint32_t kDeadC  = (DUTY_MIN_COOL > 1) ? (DUTY_MIN_COOL - 1) : 0;

// 最小有效总占空比 = 2：保证任意混合色温下，暖/冷两路至少各分到 1 级有效占空比
constexpr uint32_t kEffMin = 2;

// 最大有效总占空比：即使两路同时叠加死区偏移，硬件总占空比也严格 <= PWM_DUTY_MAX(4095)
constexpr uint32_t kEffMax = (PWM_DUTY_MAX > (kDeadW + kDeadC + kEffMin))
                           ? (PWM_DUTY_MAX - kDeadW - kDeadC)
                           : kEffMin;

inline uint32_t toHwDuty(uint32_t eff, uint32_t dead) {
    if (eff == 0) return 0;
    const uint32_t hw = dead + eff;
    return (hw > PWM_DUTY_MAX) ? PWM_DUTY_MAX : hw;
}

}  // namespace

// ---------------------------------------------------------------------------
// 初始化
// ---------------------------------------------------------------------------
bool LightEngine::begin() {
    if (!pwm_.begin(PIN_PWM_WARM, PIN_PWM_COOL, PWM_FREQ_HZ, PWM_RES_BITS)) {
        return false;
    }
    out_w_ = out_c_ = 0;
    target_w_ = target_c_ = 0;
    tw_active_ = false;
    return true;
}

// ---------------------------------------------------------------------------
// 有效占空比 -> 硬件占空比（叠加各路死区偏移后写入 LEDC）
// ---------------------------------------------------------------------------
void LightEngine::writeEffective(uint32_t eff_w, uint32_t eff_c) {
    pwm_.write(0, toHwDuty(eff_w, kDeadW));
    pwm_.write(1, toHwDuty(eff_c, kDeadC));
}

// ---------------------------------------------------------------------------
// 亮度 -> 有效总占空比（kEffMin ~ kEffMax）
//   在扣除各路死区后的“有效发光区间”内做 gamma 2.2 映射：
//     eff_total = kEffMin + (kEffMax - kEffMin) * brightness^2.2
//   无论单路还是双路混光，总有效电流恒定，且 1% 亮度即稳定起亮。
// ---------------------------------------------------------------------------
uint32_t LightEngine::totalDutyOf(float b) const {
    b = clampf(b, 0.0f, 1.0f);
    if (b <= 0.0005f) return 0;

    float d = (float)kEffMin
            + (float)(kEffMax - kEffMin) * powf(b, GAMMA_VALUE);
    if (d > (float)kEffMax) d = (float)kEffMax;
    if (d < (float)kEffMin) d = (float)kEffMin;
    return (uint32_t)lroundf(d);
}

// ---------------------------------------------------------------------------
// 亮度 + 色温 -> 两路有效占空比（总有效电流守恒 + 单路同步起亮保护）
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

    // 色温两端（纯暖 3000K / 纯冷 5700K）：另一路彻底关断（eff=0 -> hw=0）
    if (cct_ <= 0.0005f) {
        warm = total;
        cool = 0;
        return;
    }
    if (cct_ >= 0.9995f) {
        warm = 0;
        cool = total;
        return;
    }

    // 混合色温：两路都至少保留 1 级有效占空比（经 toHwDuty 映射后分别 >= DUTY_MIN_WARM / COOL），
    // 确保任意亮度下两路同时跨过死区起亮，不会出现某一路滞后点亮或暗端丢色。
    uint32_t c = (uint32_t)lroundf((float)total * cct_);
    if (c < 1) c = 1;
    if (c > total - 1) c = total - 1;

    warm = total - c;
    cool = c;
}

// ---------------------------------------------------------------------------
// 按“距离当前输出多远”决定本次渐变时长
//   取两路变化量的较大值 * FADE_MS_PER_DUTY，再钳到 [MIN, MAX]。
//   两路用同一时长 => 过渡过程中不会偏色。
// ---------------------------------------------------------------------------
uint32_t LightEngine::fadeMsForDistance(uint32_t warm, uint32_t cool) const {
    const uint32_t d0 = (warm > out_w_) ? (warm - out_w_) : (out_w_ - warm);
    const uint32_t d1 = (cool > out_c_) ? (cool - out_c_) : (out_c_ - cool);
    const uint32_t d  = (d0 > d1) ? d0 : d1;

    uint32_t ms = d * FADE_MS_PER_DUTY;
    if (ms < FADE_MS_MIN) ms = FADE_MS_MIN;
    if (ms > FADE_MS_MAX) ms = FADE_MS_MAX;
    return ms;
}

// ---------------------------------------------------------------------------
// 启动一段渐变：从“当前输出”出发，避免中途改变目标时出现跳变
// ---------------------------------------------------------------------------
void LightEngine::beginTween(uint32_t warm, uint32_t cool, uint32_t ms) {
    tw_from_w_ = out_w_;
    tw_from_c_ = out_c_;
    tw_to_w_   = warm;
    tw_to_c_   = cool;
    tw_start_  = millis();
    tw_dur_    = (ms < 1) ? 1 : ms;
    tw_active_ = true;

    // 让下一帧就能推进一次（处理 millis() 从 0 附近起步的回绕也安全）
    last_tick_ = tw_start_ - TWEEN_TICK_MS;
}

// ---------------------------------------------------------------------------
// 按经过时间线性插值（有效占空比空间），并叠加死区偏移后写入硬件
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
        uint32_t w = (uint32_t)lroundf((float)tw_from_w_ +
                                       ((float)tw_to_w_ - (float)tw_from_w_) * k);
        uint32_t c = (uint32_t)lroundf((float)tw_from_c_ +
                                       ((float)tw_to_c_ - (float)tw_from_c_) * k);

        // 淡入/淡出同步保护（在有效占空比空间执行，保证两路同帧起亮/同帧熄灭）：
        //   * 淡入（从全灭起步）：首帧推进（elapsed > 0）即让目标非零的通道从 1 级有效占空比起步，
        //     避免低亮度开灯时长时间黑屏，且确保双色温两路同帧跨过硬件死区起亮；
        //   * 淡出（双路 -> 全灭）：只要另一路尚未熄灭，低比例路保持 1 级有效占空比，保证两路同帧熄灭。
        const bool fade_in  = (tw_from_w_ == 0 && tw_from_c_ == 0);
        const bool dual_off = (tw_to_w_ == 0 && tw_to_c_ == 0 && tw_from_w_ > 0 && tw_from_c_ > 0);
        if (fade_in && elapsed > 0) {
            if (tw_to_w_ > 0 && w == 0) w = 1;
            if (tw_to_c_ > 0 && c == 0) c = 1;
        } else if (dual_off) {
            if (w > 0 && c == 0) c = 1;
            if (c > 0 && w == 0) w = 1;
        }

        out_w_ = w;
        out_c_ = c;
    }

    writeEffective(out_w_, out_c_);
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
            ms = fadeMsForDistance(w, c);       // 普通调节：按距离自适应
        } else {
            next_fade_ms_ = 0;                  // 开关灯指定的时长只生效一次
        }
        beginTween(w, c, ms);
        target_w_ = w;
        target_c_ = c;
    } else if (next_fade_ms_ != 0) {
        // 防御：同帧内相反开关操作抵消导致目标未变时，清掉残留的一次性时长，
        // 避免下一次普通调光误用长达 1.5s~2s 的开关灯渐变时长
        next_fade_ms_ = 0;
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
// 旋钮调亮度：连拧加速
//   * 第 1 格固定步进 STEP_BRIGHT_MIN_PM (1/1000)
//   * 在 BRIGHT_ACCEL_TIMEOUT_MS 内连续同向拧动，步进按 1 + (n-1)^2 平滑递增：
//       1 -> 2 -> 5 -> 10 -> 17 -> 26 -> 37 -> 50 (上限 STEP_BRIGHT_MAX_PM)
//   * 停顿超时或换向后自动重置回 1/1000；支持一路旋至 0 完全熄灭
// ---------------------------------------------------------------------------
void LightEngine::nudgeBrightness(int steps) {
    if (steps == 0) return;

    const uint32_t now     = millis();
    const int8_t   cur_dir = (steps > 0) ? 1 : -1;
    const float    dir     = (float)cur_dir;
    int n = (steps > 0) ? steps : -steps;
    if (n > 20) n = 20;

    // 换向或停顿超时 -> 重置连拧计数，下一次从 1/1000 起步
    if (cur_dir != last_nudge_dir_ || last_nudge_ms_ == 0 ||
        (now - last_nudge_ms_) > BRIGHT_ACCEL_TIMEOUT_MS) {
        nudge_streak_ = 0;
    }

    const float prev_b = bright_;

    for (int i = 0; i < n; ++i) {
        if (nudge_streak_ < 20) {
            nudge_streak_++;
        }
        const uint32_t k = (uint32_t)(nudge_streak_ - 1);
        uint32_t step_pm = (uint32_t)STEP_BRIGHT_MIN_PM + k * k;
        if (step_pm > (uint32_t)STEP_BRIGHT_MAX_PM) {
            step_pm = (uint32_t)STEP_BRIGHT_MAX_PM;
        }

        float nb = bright_ + dir * ((float)step_pm / 1000.0f);
        if (nb >= 1.0f) {
            bright_ = 1.0f;
            break;
        }
        if (nb <= BRIGHT_MIN + 0.0005f) {
            bright_ = BRIGHT_MIN;
            break;
        }
        bright_ = nb;
    }

    last_nudge_ms_  = (now == 0) ? 1 : now;
    last_nudge_dir_ = cur_dir;

    if (bright_ <= 0.0005f) {
        bright_ = 0.0f;
        if (on_) {
            on_           = false;
            next_fade_ms_ = 0;          // 旋钮旋至 0：快速自适应熄灭，不拖 2s 关灯渐变
            state_dirty_  = true;
        }
    }

    if (fabsf(bright_ - prev_b) >= 0.0005f) {
        state_dirty_  = true;
    }
}

// ---------------------------------------------------------------------------
// 旋钮调色温：直接以 2% 为步进（色温不参与占空比量化，无需自适应）
// ---------------------------------------------------------------------------
void LightEngine::nudgeCct(int steps) {
    if (steps == 0) return;

    float t = cct_ + (float)steps * STEP_CCT;
    t = clampf(t, 0.0f, 1.0f);
    if (fabsf(t - cct_) < 0.0005f) return;

    cct_          = t;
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

    writeEffective(0, 0);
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

    writeEffective(w, c);
}

bool LightEngine::takeDirty() {
    bool d = state_dirty_;
    state_dirty_ = false;
    return d;
}
