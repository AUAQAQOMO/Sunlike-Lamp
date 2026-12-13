// ============================================================================
// Sunlike 双色温台灯 —— 主程序
//
// 职责：初始化外设、跑主循环、把本地交互（旋钮/按键）与云端指令统一到
//       LightEngine，并负责掉电记忆与云端状态回传。
// ============================================================================
#include <Arduino.h>

#include "config.h"
#include "light_engine.h"
#include "rotary.h"
#include "state_store.h"
#include "app_link.h"
#include "esp_now_link.h"

// app_link.cpp 里通过 extern 引用这个对象
LightEngine g_light;

static Rotary     g_rotary;
static StateStore g_store;

static bool     s_persist_pending = false;   // 待写入 NVS
static uint32_t s_last_change_ms  = 0;
#if !PWM_TEST_MODE
static bool     s_report_pending  = false;   // 待回传云端（被节流时为 true）
#endif
static bool     s_cct_mode        = false;   // false=旋钮调亮度（默认），true=旋钮调色温（双击切换）
static uint32_t s_cct_mode_act_ms = 0;       // 色温模式下最近一次操作时刻（超时自动回亮度模式）

static void tickCctModeAutoReset() {
    if (!s_cct_mode) return;
    if (!g_light.power() || (uint32_t)(millis() - s_cct_mode_act_ms) >= CCT_MODE_TIMEOUT_MS) {
        s_cct_mode = false;
        Serial.println(F("[KEY] 色温模式闲置/关灯 -> 自动切回默认亮度模式"));
    }
}

static void debugLogTick() {
#if DEBUG_LIGHT_LOG
    static uint32_t s_last_dbg_ms = 0;
    const uint32_t now = millis();
    if ((now - s_last_dbg_ms) >= DEBUG_LIGHT_LOG_MS) {
        s_last_dbg_ms = now;
        const float b = g_light.brightness();
        const float t = g_light.cct();
        char w_tag[20];
        char c_tag[20];
        if (g_light.isLowFreqWarm()) {
            snprintf(w_tag, sizeof(w_tag), "PFM %uHz", (unsigned)(g_light.freqWarmHz() + 0.5));
        } else {
            snprintf(w_tag, sizeof(w_tag), "HF");
        }
        if (g_light.isLowFreqCool()) {
            snprintf(c_tag, sizeof(c_tag), "PFM %uHz", (unsigned)(g_light.freqCoolHz() + 0.5));
        } else {
            snprintf(c_tag, sizeof(c_tag), "HF");
        }
        Serial.printf("[DBG] %s [%s] | 亮度 %d/1000 | 色温 %dK (%d/1000) | PWM W=%u(%s) C=%u(%s)\n",
                      g_light.power() ? "ON " : "OFF",
                      s_cct_mode ? "CCT" : "BRI",
                      (int)(b * 1000.0f + 0.5f),
                      (int)(CCT_WARM_K + t * (CCT_COOL_K - CCT_WARM_K) + 0.5f),
                      (int)(t * 1000.0f + 0.5f),
                      (unsigned)g_light.dutyWarm(),
                      w_tag,
                      (unsigned)g_light.dutyCool(),
                      c_tag);
    }
#endif
}

// ---------------------------------------------------------------------------
// 恢复出厂设置：快闪 3 下确认 -> 清空灯光记忆、无线旋钮配对、WiFi/云端配网 -> 重启
// ---------------------------------------------------------------------------
static void performFactoryReset() {
    Serial.println(F("[KEY] 持续长按满 10s -> 恢复出厂设置并重启"));
    if (!g_light.power()) {
        g_light.setPower(true, false);
    }
    g_light.reapplyNow();
    delay(150);

    for (int i = 0; i < 3; ++i) {
        g_light.forceOff();
        delay(150);
        g_light.reapplyNow();
        delay(150);
    }
    g_light.forceOff();

    g_store.clear();
    espnow_link_clear();
    app_link_reset();                       // 清配网信息后重启（不返回）
}

// 供 net_provision.cpp 在 AP 配网阻塞循环内调用：
//   保持本地旋钮调亮度/色温/开关、双击切模式、掉电记忆防抖与串口调试日志正常工作；
//   * 若进入配网后未松手继续按满 10s -> 直接恢复出厂设置并重启；
//   * 若松手后再次长按 5s -> 退出配网模式（并屏蔽本次按压后续 10s 复位，防误清零）。
//   返回 true 表示本帧有用户调光/调色温/开关操作。
bool lamp_poll_portal_controls(bool &exit_requested) {
    exit_requested = false;
    g_rotary.poll();

    // 两段式长按第二段（持续按满 10s）：立即恢复出厂并重启
    if (g_rotary.takeFactoryReset()) {
        performFactoryReset();
    }

    bool acted = false;
    if (g_rotary.takeDoubleClick() && g_light.power()) {
        s_cct_mode = !s_cct_mode;
        if (s_cct_mode) s_cct_mode_act_ms = millis();
        app_link_notify_user_active();
        Serial.printf("[KEY] 双击切换调节模式 -> %s\n", s_cct_mode ? "色温" : "亮度");
    }

    // 始终取走累计步数（避免关灯期间误拧残留到开灯后生效）；
    // 关灯状态下屏蔽调节，但亮度为 0 熄灭时允许顺时针增大亮度直接点亮
    const int steps = g_rotary.takeSteps();
    if (steps != 0) {
        app_link_notify_user_active();
        if (g_light.power()) {
            if (s_cct_mode) {
                g_light.nudgeCct(steps);
                s_cct_mode_act_ms = millis();
            } else {
                g_light.nudgeBrightness(steps);
            }
            acted = true;
        } else if (!s_cct_mode && steps > 0 && g_light.brightness() <= 0.0005f) {
            g_light.nudgeBrightness(steps);
            g_light.setPowerAdaptive(true);
            acted = true;
        }
    }

    if (g_rotary.takeClick()) {
        app_link_notify_user_active();
        g_light.setPower(!g_light.power());
        acted = true;
    }

    tickCctModeAutoReset();

    // 配网期间再长按 5s -> 主动退出配网模式，并屏蔽本次按压后续 10s 复位防止按过头误清零
    if (g_rotary.takeLongPress()) {
        g_rotary.suppressResetUntilRelease();
        exit_requested = true;
    }

    if (g_light.takeDirty()) {
        s_persist_pending = true;
        s_last_change_ms  = millis();
    }
    if (s_persist_pending) {
        const uint32_t delay_ms = (!g_light.power()) ? 500 : PERSIST_DELAY_MS;
        if ((millis() - s_last_change_ms) >= delay_ms) {
            LampState cur = { g_light.brightness(), g_light.cct(), g_light.power() };
            g_store.save(cur);
            s_persist_pending = false;
        }
    }

    debugLogTick();
    return acted;
}

#if PWM_TEST_MODE
// ============================================================================
// 单路裸 PWM 逐级测试模式（PWM_TEST_MODE = 1）
//   跳过一切调光曲线、死区偏移、渐变与联网，直接以最小硬件分辨率逐级调试单路 PWM。
// ============================================================================
static PwmHal   s_test_pwm;
static uint8_t  s_test_ch       = 0;                 // 0 = WARM(3000K), 1 = COOL(5700K)
static bool     s_test_both     = false;             // false = 单路（另一路强制为 0），true = 双路同时亮
static bool     s_test_on       = true;              // 单击暂停/恢复输出（方便反复测 0->N 起亮）
static bool     s_test_lf       = true;              // true = LF(低频 14bit)，false = HF(19.5kHz 12bit)
static double   s_test_lf_hz    = (double)PWM_MOON_FREQ_HZ; // 当前 LF 目标频率（支持小数，底层写 Q10.8 分频）
static uint32_t s_test_duty[2]  = {0, 0};            // 两路各自独立记忆当前原始硬件 duty
static int32_t  s_test_step     = 1;                 // 旋钮每格步进（默认 1，可用串口 s <N> 改）
static char     s_cmd_buf[48];
static size_t   s_cmd_len       = 0;

static uint32_t testDutyLimit() {
    return s_test_lf ? (uint32_t)PWM_MOON_DUTY_MAX : (uint32_t)PWM_DUTY_MAX;
}

static void testPrintHelp() {
    Serial.println(F("---------------- 裸 PWM 测试模式 ----------------"));
    Serial.println(F(" 旋钮：旋转 = 原始 duty +/-step（默认 1）"));
    Serial.println(F("       单击 = 开/关输出（反复测起亮）"));
    Serial.println(F("       双击 = 切换 暖白(WARM) / 冷白(COOL) 单路"));
    Serial.println(F("       长按 5s = 切换 LF(低频14bit) / HF(19.5kHz 12bit)"));
    Serial.println(F(" 串口指令（115200 回车发送，免重刷）："));
    Serial.println(F("   w / c       切换纯暖 / 纯冷单路"));
    Serial.println(F("   both        切换单路 / 双路同时输出"));
    Serial.println(F("   lf / hf     切换低频 / 高频定时器"));
    Serial.println(F("   f <Hz>      精确设 LF 小数频率（如 f 786.66 / f 787.15 / f 2000）"));
    Serial.println(F("   d <div_q8>  直接设/微调底层 Q10.8 分频寄存器（如 d 1589 / d+1 / d-1）"));
    Serial.println(F("   <数字>      直接设当前通道 duty（如 34 / 44 / 0）"));
    Serial.println(F("   +N / -N     增减当前通道 duty（如 +10 / -5）"));
    Serial.println(F("   s <步进>    改旋钮每格步进（如 s 1 / s 5 / s 10）"));
    Serial.println(F("   ?           打印本帮助与当前状态"));
    Serial.println(F("-------------------------------------------------"));
}

static void testApplyAndPrint() {
    const uint32_t lim = testDutyLimit();
    if (s_test_duty[0] > lim) s_test_duty[0] = lim;
    if (s_test_duty[1] > lim) s_test_duty[1] = lim;

    const uint32_t out_w = (s_test_on && (s_test_both || s_test_ch == 0)) ? s_test_duty[0] : 0;
    const uint32_t out_c = (s_test_on && (s_test_both || s_test_ch == 1)) ? s_test_duty[1] : 0;

    s_test_pwm.write(0, out_w, s_test_lf);
    s_test_pwm.write(1, out_c, s_test_lf);

    const double   freq  = s_test_lf ? s_test_pwm.actualLowFreqHz() : (double)PWM_FREQ_HZ;
    const uint8_t  bits  = s_test_lf ? (uint8_t)PWM_MOON_RES_BITS : (uint8_t)PWM_RES_BITS;
    const uint32_t cur_d = s_test_duty[s_test_ch];
    const uint32_t freq_milli = (uint32_t)llround(freq * 1000.0);
    const uint32_t ton_x100   = (freq > 0.0 && lim > 0)
        ? (uint32_t)llround(((double)cur_d * 100000000.0) / (freq * (double)lim))
        : 0;
    const uint32_t pct_x1000  = (uint32_t)(((uint64_t)cur_d * 100000ULL + lim / 2ULL) / lim);

    if (s_test_lf) {
        Serial.printf("[TEST] %s | CH=%s(%s) | LF %u.%03uHz(div=%u)/%ubit | W=%u C=%u | t_on=%u.%02uus | %u.%03u%% | step=%d\n",
                      s_test_on ? "ON " : "OFF",
                      (s_test_ch == 0) ? "WARM" : "COOL",
                      s_test_both ? "双路" : "单路",
                      (unsigned)(freq_milli / 1000u),
                      (unsigned)(freq_milli % 1000u),
                      (unsigned)s_test_pwm.lowFreqDivQ8(),
                      (unsigned)bits,
                      (unsigned)out_w,
                      (unsigned)out_c,
                      (unsigned)(ton_x100 / 100u),
                      (unsigned)(ton_x100 % 100u),
                      (unsigned)(pct_x1000 / 1000u),
                      (unsigned)(pct_x1000 % 1000u),
                      (int)s_test_step);
    } else {
        Serial.printf("[TEST] %s | CH=%s(%s) | HF %uHz/%ubit | W=%u C=%u | t_on=%u.%02uus | %u.%03u%% | step=%d\n",
                      s_test_on ? "ON " : "OFF",
                      (s_test_ch == 0) ? "WARM" : "COOL",
                      s_test_both ? "双路" : "单路",
                      (unsigned)PWM_FREQ_HZ,
                      (unsigned)bits,
                      (unsigned)out_w,
                      (unsigned)out_c,
                      (unsigned)(ton_x100 / 100u),
                      (unsigned)(ton_x100 % 100u),
                      (unsigned)(pct_x1000 / 1000u),
                      (unsigned)(pct_x1000 % 1000u),
                      (int)s_test_step);
    }
}

static void testHandleLine(char *line) {
    while (*line == ' ' || *line == '\t') ++line;
    size_t n = strlen(line);
    while (n > 0 && (line[n - 1] == ' ' || line[n - 1] == '\t' || line[n - 1] == '\r' || line[n - 1] == '\n')) {
        line[--n] = '\0';
    }
    if (n == 0) return;

    if (strcmp(line, "?") == 0 || strcmp(line, "h") == 0 || strcmp(line, "help") == 0) {
        testPrintHelp();
        testApplyAndPrint();
        return;
    }
    if (strcmp(line, "w") == 0 || strcmp(line, "W") == 0) {
        s_test_ch   = 0;
        s_test_both = false;
        testApplyAndPrint();
        return;
    }
    if (strcmp(line, "c") == 0 || strcmp(line, "C") == 0) {
        s_test_ch   = 1;
        s_test_both = false;
        testApplyAndPrint();
        return;
    }
    if (strcmp(line, "both") == 0) {
        s_test_both = !s_test_both;
        testApplyAndPrint();
        return;
    }
    if (strcmp(line, "lf") == 0 || strcmp(line, "LF") == 0) {
        s_test_lf = true;
        testApplyAndPrint();
        return;
    }
    if (strcmp(line, "hf") == 0 || strcmp(line, "HF") == 0) {
        s_test_lf = false;
        testApplyAndPrint();
        return;
    }
    if (line[0] == 'f' || line[0] == 'F') {
        const double hz = strtod(line + 1, nullptr);
        if (hz >= 5.0 && hz <= 4882.0 && s_test_pwm.setLowFreq(hz, PWM_MOON_RES_BITS)) {
            s_test_lf_hz = s_test_pwm.actualLowFreqHz();
            s_test_lf    = true;
            testApplyAndPrint();
        } else {
            Serial.println(F("[TEST] 频率非法（14bit 下有效范围 5.0 ~ 4882.0 Hz）"));
        }
        return;
    }
    if (line[0] == 'd' || line[0] == 'D') {
        const char *p = line + 1;
        while (*p == ' ' || *p == '\t') ++p;
        long target_div = 0;
        if (*p == '+' || *p == '-') {
            target_div = (long)s_test_pwm.lowFreqDivQ8() + strtol(p, nullptr, 10);
        } else {
            target_div = strtol(p, nullptr, 10);
        }
        if (target_div >= 256 && target_div < (1024L << 8) &&
            s_test_pwm.setLowFreqDiv((uint32_t)target_div, PWM_MOON_RES_BITS)) {
            s_test_lf_hz = s_test_pwm.actualLowFreqHz();
            s_test_lf    = true;
            testApplyAndPrint();
        } else {
            Serial.println(F("[TEST] div_q8 非法（有效范围 256 ~ 262143）"));
        }
        return;
    }
    if (line[0] == 's' || line[0] == 'S') {
        const long st = strtol(line + 1, nullptr, 10);
        if (st >= 1 && st <= 500) {
            s_test_step = (int32_t)st;
            testApplyAndPrint();
        } else {
            Serial.println(F("[TEST] 步进范围应为 1~500"));
        }
        return;
    }
    if (line[0] == '+' || line[0] == '-') {
        const long delta = strtol(line, nullptr, 10);
        int32_t v = (int32_t)s_test_duty[s_test_ch] + (int32_t)delta;
        const int32_t lim = (int32_t)testDutyLimit();
        if (v < 0) v = 0;
        if (v > lim) v = lim;
        s_test_duty[s_test_ch] = (uint32_t)v;
        s_test_on = true;
        testApplyAndPrint();
        return;
    }
    if (line[0] >= '0' && line[0] <= '9') {
        long v = strtol(line, nullptr, 10);
        const long lim = (long)testDutyLimit();
        if (v < 0) v = 0;
        if (v > lim) v = lim;
        s_test_duty[s_test_ch] = (uint32_t)v;
        s_test_on = true;
        testApplyAndPrint();
        return;
    }

    Serial.printf("[TEST] 未识别指令：%s（输入 ? 查看帮助）\n", line);
}

void setup() {
    Serial.begin(115200);
    delay(50);

    Serial.println();
    if (!s_test_pwm.begin(PIN_PWM_WARM, PIN_PWM_COOL,
                          PWM_FREQ_HZ, PWM_RES_BITS,
                          s_test_lf_hz, PWM_MOON_RES_BITS)) {
        Serial.println(F("[FATAL] LEDC 初始化失败"));
    }
    g_rotary.begin();
    testPrintHelp();
    testApplyAndPrint();
}

void loop() {
    g_rotary.poll();

    // 旋转：严格按 +/-step 逐级改当前单通道原始硬件 duty
    const int steps = g_rotary.takeSteps();
    if (steps != 0) {
        int32_t v = (int32_t)s_test_duty[s_test_ch] + (int32_t)steps * s_test_step;
        const int32_t lim = (int32_t)testDutyLimit();
        if (v < 0) v = 0;
        if (v > lim) v = lim;
        s_test_duty[s_test_ch] = (uint32_t)v;
        s_test_on = true;
        testApplyAndPrint();
    }

    // 单击：开 / 关输出（关时置 0，开时恢复当前 duty）
    if (g_rotary.takeClick()) {
        s_test_on = !s_test_on;
        testApplyAndPrint();
    }

    // 双击：切换单通道 WARM <-> COOL（非当前路强制清 0）
    if (g_rotary.takeDoubleClick()) {
        s_test_ch   = (s_test_ch == 0) ? 1 : 0;
        s_test_both = false;
        testApplyAndPrint();
    }

    // 长按 5s：切换 LF <-> HF（不触发配网/恢复出厂）
    if (g_rotary.takeLongPress()) {
        g_rotary.suppressResetUntilRelease();
        s_test_lf = !s_test_lf;
        testApplyAndPrint();
    }
    (void)g_rotary.takeFactoryReset();

    // 串口非阻塞读行
    while (Serial.available() > 0) {
        const char ch = (char)Serial.read();
        if (ch == '\r' || ch == '\n') {
            if (s_cmd_len > 0) {
                s_cmd_buf[s_cmd_len] = '\0';
                testHandleLine(s_cmd_buf);
                s_cmd_len = 0;
            }
        } else if (s_cmd_len + 1 < sizeof(s_cmd_buf)) {
            s_cmd_buf[s_cmd_len++] = ch;
        }
    }

    delay(1);
}

#else

void setup() {
    Serial.begin(115200);
    delay(50);                             // C3 走 UART0（板上 TX/RX 排针），无需等待 USB 枚举

    Serial.println();
    Serial.println(F("=============================================="));
    Serial.printf(" Sunlike 台灯固件  ESP32-C3  v%s\n", FW_VERSION);
    Serial.printf(" 构建 %s %s\n", __DATE__, __TIME__);
#if ENABLE_MOONLIGHT_LF
    Serial.printf(" PWM: 日常 %uHz/%ubit | 微光 独立PFM(>=%uHz/%ubit 锁安全脉宽)\n",
                  (unsigned)PWM_FREQ_HZ, (unsigned)PWM_RES_BITS,
                  (unsigned)(PWM_PFM_FREQ_MIN_HZ + 0.5), (unsigned)PWM_MOON_RES_BITS);
#else
    Serial.println(F(" PWM: APB 80MHz / 19.5kHz / 12bit (4096 级)"));
#endif
    Serial.println(F("=============================================="));

    // 1) LEDC 初始化（内部会先把两个 EN 拉低，确保上电不闪）
    if (!g_light.begin()) {
        Serial.println(F("[FATAL] LEDC 初始化失败：检查 PWM 频率与分辨率组合"));
    }

    // 2) 恢复掉电记忆
    g_store.begin();
    const LampState st = g_store.load();

    g_light.setBrightness(st.brightness);
    g_light.setCct(st.cct);
    g_light.setPower(st.on, true);      // 直接淡入点亮（1500ms 同时覆盖芯片内部软启动）

    // 注：避免使用 %f（部分 newlib-nano 配置不输出浮点）
    Serial.printf("[BOOT] 亮度 %d/1000 / 色温 %dK / 上次状态 %s\n",
                  (int)(st.brightness * 1000.0f + 0.5f),
                  (int)(CCT_WARM_K + st.cct * (CCT_COOL_K - CCT_WARM_K) + 0.5f),
                  st.on ? "on" : "off");
    Serial.printf("[BOOT] FreeHeap=%u / MinFree=%u\n",
                  (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap());

    // 3) 旋钮与云端
    g_rotary.begin();
    app_link_begin();

    // 4) ESP-NOW（无线旋钮）：必须在 WiFi 初始化之后
    espnow_link_begin();
}

void loop() {
    // 云端消息 + OTA
    app_link_run();

    // 执行无线旋钮控制器下发的命令（回调已入队，这里统一落到 LightEngine）
    espnow_link_poll();

    // 旋钮采样（主循环约 1kHz，足够覆盖手转 EC11 的全部边沿）
    g_rotary.poll();

    // ------------------------------------------------------------------
    // 双击：切换 亮度 / 色温 调节模式（仅开灯状态生效）
    // ------------------------------------------------------------------
    if (g_rotary.takeDoubleClick() && g_light.power()) {
        s_cct_mode = !s_cct_mode;
        if (s_cct_mode) s_cct_mode_act_ms = millis();
        app_link_notify_user_active();
        Serial.printf("[KEY] 双击切换调节模式 -> %s\n", s_cct_mode ? "色温" : "亮度");
    }

    // ------------------------------------------------------------------
    // 旋转：开灯状态按当前模式调亮度或色温；
    //       关灯状态屏蔽调节，特例：亮度为 0 熄灭时，在亮度模式下增大亮度可直接点亮
    // ------------------------------------------------------------------
    const int steps = g_rotary.takeSteps();
    if (steps != 0) {
        app_link_notify_user_active();
        if (g_light.power()) {
            if (s_cct_mode) {
                g_light.nudgeCct(steps);
                s_cct_mode_act_ms = millis();
            } else {
                g_light.nudgeBrightness(steps);
            }
        } else if (!s_cct_mode && steps > 0 && g_light.brightness() <= 0.0005f) {
            g_light.nudgeBrightness(steps);
            g_light.setPowerAdaptive(true);
        }
    }

    // ------------------------------------------------------------------
    // 单击：开 / 关
    // ------------------------------------------------------------------
    if (g_rotary.takeClick()) {
        app_link_notify_user_active();
        g_light.setPower(!g_light.power());
        s_report_pending = true;
    }

    // 色温模式 30s 无操作或关灯后自动切回默认亮度模式
    tickCctModeAutoReset();

    // ------------------------------------------------------------------
    // 两段式长按：满 5s 进 AP 配网；不松手继续按满 10s 恢复出厂并重启
    // ------------------------------------------------------------------
    if (g_rotary.takeFactoryReset()) {
        performFactoryReset();
    }
    if (g_rotary.takeLongPress()) {
        Serial.println(F("[KEY] 长按 5s -> 进入 AP 配网模式（继续按满 10s 恢复出厂，松手后再长按 5s 退出）"));
        app_link_enter_provision();
    }

    // ------------------------------------------------------------------
    // 渐变调度：按时间插值下发新占空比（PWM 波形由 LEDC 硬件维持）
    // ------------------------------------------------------------------
    g_light.update();

    // ------------------------------------------------------------------
    // 状态变化 -> 延迟写 NVS + 回传云端
    // ------------------------------------------------------------------
    if (g_light.takeDirty()) {
        s_persist_pending = true;
        s_last_change_ms  = millis();
        s_report_pending  = true;
    }

    if (s_persist_pending) {
        // 关灯操作优先保存（500ms），避免用户关灯后立刻拔电导致未记忆；
        // 连续调光维持 2000ms 防抖，保护 Flash
        const uint32_t delay_ms = (!g_light.power()) ? 500 : PERSIST_DELAY_MS;
        if ((millis() - s_last_change_ms) >= delay_ms) {
            LampState cur = { g_light.brightness(), g_light.cct(), g_light.power() };
            g_store.save(cur);
            s_persist_pending = false;
        }
    }

    if (s_report_pending) {
        if (app_link_report(false)) {   // 返回 false 表示被节流，下轮再试
            s_report_pending = false;
        }
    }

    debugLogTick();

    delay(1);
}

#endif  // PWM_TEST_MODE
