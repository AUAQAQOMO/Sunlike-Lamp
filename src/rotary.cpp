#include "rotary.h"
#include "config.h"

namespace {

// 标准正交解码表：索引 = (上一状态 << 2) | 当前状态，状态 = (A << 1) | B
// 返回值 +1/-1 表示方向，0 表示无变化或非法跳变（抖动/丢边沿）
const int8_t kEncTable[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

inline uint8_t readEncState() {
    return (uint8_t)((digitalRead(PIN_EC11_A) << 1) | digitalRead(PIN_EC11_B));
}

}  // namespace

void Rotary::begin() {
    // EC11 为无源开关，启用内部上拉（板上另有 R13/R14 等外部上拉与 RC 滤波，二者并联无妨）
    pinMode(PIN_EC11_A, INPUT_PULLUP);
    pinMode(PIN_EC11_B, INPUT_PULLUP);
    pinMode(PIN_EC11_KEY, INPUT_PULLUP);

    enc_prev_ = readEncState();
    accum_    = 0;

    raw_prev_             = (digitalRead(PIN_EC11_KEY) == HIGH);
    pressed_              = !raw_prev_;
    press_ms_             = millis();
    first_click_ms_       = 0;
    waiting_second_click_ = false;
    click_pending_        = false;
    double_click_pending_ = false;
    long_pending_         = false;
    reset_pending_        = false;
    // 开机时若按键处于按下状态（例如插电时按着旋钮或电容尚未充饱），标记已触发长按/复位，避免误触发
    long_fired_  = pressed_;
    reset_fired_ = pressed_;
}

void Rotary::poll() {
    const uint32_t now = millis();
    const bool raw = (digitalRead(PIN_EC11_KEY) == HIGH);   // HIGH = 松开

    // ------------------------------------------------------------------
    // 1. 正交解码
    // ------------------------------------------------------------------
    const uint8_t cur = readEncState();
    if (cur != enc_prev_) {
        accum_  += kEncTable[(enc_prev_ << 2) | cur];
        enc_prev_ = cur;
    }

    // ------------------------------------------------------------------
    // 2. 按键消抖（用“稳定时间”而不是简单的延时采样）
    // ------------------------------------------------------------------
    if (raw != raw_prev_) {
        raw_change_ms_ = now;
        raw_prev_      = raw;
    }

    const bool stable_pressed = !raw;
    if (stable_pressed != pressed_ && (now - raw_change_ms_) >= KEY_DEBOUNCE_MS) {
        pressed_ = stable_pressed;
        if (pressed_) {
            press_ms_    = now;
            long_fired_  = false;
            reset_fired_ = false;
        } else {
            const uint32_t held = now - press_ms_;
            if (!long_fired_ && held < CLICK_MAX_MS) {
                if (waiting_second_click_) {
                    // 在双击窗口内完成第二次短按 -> 立即触发双击
                    waiting_second_click_ = false;
                    double_click_pending_ = true;
                } else {
                    // 第一次短按松开 -> 等待双击窗口确认
                    waiting_second_click_ = true;
                    first_click_ms_       = now;
                }
            } else {
                waiting_second_click_ = false;
            }
        }
    }

    // ------------------------------------------------------------------
    // 3. 单击确认（等待双击窗口超时且未处于按下状态 -> 触发单击）
    // ------------------------------------------------------------------
    if (waiting_second_click_ && !pressed_ && (now - first_click_ms_) >= DOUBLE_CLICK_MS) {
        waiting_second_click_ = false;
        click_pending_        = true;
    }

    // ------------------------------------------------------------------
    // 4. 两段式长按判定（不必等松开，到点立即触发）
    //    * 满 5s  -> 进入 / 退出 AP 配网模式
    //    * 满 10s -> 恢复出厂设置并重启
    // ------------------------------------------------------------------
    if (pressed_) {
        const uint32_t held = now - press_ms_;
        if (!long_fired_ && held >= LONGPRESS_MS) {
            long_fired_           = true;
            long_pending_         = true;
            waiting_second_click_ = false;
        }
        if (!reset_fired_ && held >= FACTORY_RESET_MS) {
            reset_fired_          = true;
            reset_pending_        = true;
            waiting_second_click_ = false;
        }
    }
}

int Rotary::takeSteps() {
    const int32_t detents = accum_ / ENC_TICKS_PER_DETENT;
    if (detents == 0) return 0;

    accum_ -= detents * ENC_TICKS_PER_DETENT;   // 保留不足一格的部分
    return (int)(detents * ENC_DIR);
}

bool Rotary::takeClick() {
    if (!click_pending_) return false;
    click_pending_ = false;
    return true;
}

bool Rotary::takeDoubleClick() {
    if (!double_click_pending_) return false;
    double_click_pending_ = false;
    return true;
}

bool Rotary::takeLongPress() {
    if (!long_pending_) return false;
    long_pending_ = false;
    return true;
}

bool Rotary::takeFactoryReset() {
    if (!reset_pending_) return false;
    reset_pending_ = false;
    return true;
}

void Rotary::suppressResetUntilRelease() {
    if (pressed_) {
        reset_fired_   = true;
        reset_pending_ = false;
    }
}
