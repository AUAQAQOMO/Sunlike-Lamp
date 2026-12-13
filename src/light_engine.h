#pragma once
#include <stdint.h>
#include "config.h"
#include "pwm_hal.h"

// ============================================================================
// LightEngine —— 双色温混光引擎 + 渐变插值
//
// 核心约束（来自需求）：
//   任何色温下，两路平均电流之和 <= 单路满电流（666.7mA），
//   即 占空比_warm + 占空比_cool <= 1023，总功率恒定、调色温不改变亮度。
//
// 亮度曲线：gamma 2.2（感知线性）。支持一路旋至 0 完全熄灭（PWM 输出 0）；
//   非零段叠加单路死区偏移（保证 1% 即双路同步点亮），且旋钮步进做了
//   “保证占空比变化 >= 1 级”的自适应。
//
// 渐变：由本类在主循环里按时间插值（每 TWEEN_TICK_MS 写一次占空比），
//   可以做到秒级的柔和过渡；PWM 波形本身仍由 LEDC 硬件产生。
// ============================================================================
class LightEngine {
public:
    bool begin();

    // ---- 状态设置 ----
    void setPower(bool on, bool animate = true);
    // 备用：按占空比距离自适应过渡(25~400ms)。默认不使用（issue #4 要求唤醒走 1.5s 淡入），
    // 若将来想让“旋钮唤醒”更快，可把 main.cpp 里的 setPower(true) 换成它。
    void setPowerAdaptive(bool on);
    bool power() const { return on_; }

    void setBrightness(float b);       // 0.0 ~ 1.0
    void setCct(float t);              // 0.0=全暖(3000K) ~ 1.0=全冷(5700K)
    float brightness() const { return bright_; }
    float cct() const { return cct_; }
    uint32_t dutyWarm() const { return pwm_.currentDuty(0); }
    uint32_t dutyCool() const { return pwm_.currentDuty(1); }
    bool     isLowFreqWarm() const { return pwm_.isLowFreq(0); }
    bool     isLowFreqCool() const { return pwm_.isLowFreq(1); }
    double   freqWarmHz() const { return pwm_.currentFreqHz(0); }
    double   freqCoolHz() const { return pwm_.currentFreqHz(1); }

    // ---- 旋钮输入（steps 可正可负）----
    void nudgeBrightness(int steps);
    void nudgeCct(int steps);

    // ---- 主循环调度 ----
    void update();

    // ---- 立即生效（绕过渐变状态机，用于 OTA 关断与长按闪烁提示）----
    void forceOff();        // 立刻把两路 PWM 写 0，不等 update()
    void reapplyNow();      // 立刻输出当前目标值，不做渐变

    // 状态是否有变化（供持久化与云端上报使用），读取后自动清除
    bool takeDirty();

private:
    void     calcTarget(uint32_t &warm, uint32_t &cool) const;
    uint32_t totalDutyOf(float b) const;
    uint32_t fadeMsForDistance(uint32_t warm, uint32_t cool, bool nudge) const;
    void     beginTween(uint32_t warm, uint32_t cool, uint32_t ms);
    void     stepTween();
    void     writeHardware(uint32_t hw_w, uint32_t hw_c);

    PwmHal pwm_;

    float bright_ = 0.50f;      // 上电默认亮度
    float cct_    = 0.40f;      // 上电默认偏暖（约 4080K）
    bool  on_     = false;

    // 硬件 PWM 占空比空间（0..PWM_DUTY_MAX）：
    // 稳态目标由 calcTarget() 叠加单路死区偏移生成，渐变插值在硬件空间 0..4095 连续滑过死区，
    // 既保证 1/1000 起亮无空档，又彻底消除开关灯 0<->59/36 及色温两端的硬跳变。
    uint32_t target_w_ = 0;     // 期望目标（硬件占空比）
    uint32_t target_c_ = 0;
    uint32_t out_w_    = 0;     // 当前实际输出（硬件占空比）
    uint32_t out_c_    = 0;

    // ---- 渐变插值状态 ----
    uint32_t tw_from_w_ = 0;
    uint32_t tw_from_c_ = 0;
    uint32_t tw_to_w_   = 0;
    uint32_t tw_to_c_   = 0;
    uint32_t tw_start_  = 0;
    uint32_t tw_dur_    = 1;
    float    tw_gamma_w_ = 1.0f;  // 开关灯单段平滑幂指数（匹配暖/冷两路同步跨过起灭门限）
    float    tw_gamma_c_ = 1.0f;
    bool     tw_is_off_  = false; // true = 淡出用 (1-k)^gamma，false = 淡入用 k^gamma 或线性
    bool     tw_active_ = false;
    uint32_t last_tick_ = 0;

    uint32_t next_fade_ms_   = 0;     // 0 = 按占空比距离自适应；非 0 = 本次指定时长
    bool     nudge_fade_     = false; // true = 旋钮实时调节（使用紧凑上限 100ms 保证跟手）
    bool     state_dirty_    = false;

    // ---- 亮度旋钮角速度滤波状态 ----
    bool     has_nudge_      = false;
    uint32_t last_nudge_ms_  = 0;
    uint32_t vel_dt_ms_      = 160;
    int8_t   last_nudge_dir_ = 0;
};
