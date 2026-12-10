// ============================================================================
// Sunlike 无线旋钮控制器 —— 主程序
//
// 职责：采集 EC11 → 合并成增量 → 通过 ESP-NOW 发给台灯；
//       处理配对、断链重扫、无操作休眠。
//
// 与台灯本体保持一致的交互：
//   直接旋转    调亮度 / 调色温（由双击切换，默认调亮度）
//   单击        开/关
//   双击        切换 亮度 / 色温 调节模式
//   长按 5s     清除配对并重启（灯闪不了，只能靠台灯不再响应来判断）
// ============================================================================
#include <Arduino.h>

#include "config.h"
#include "espnow_proto.h"       // 命令字 ESPNOW_CMD_xxx
#include "rotary.h"
#include "espnow_link.h"
#include "power_mgmt.h"

static Rotary g_rotary;

// 待发送的增量（多格会合并成一次发送，避免手快时刷爆 ESP-NOW）
static int      s_accBright  = 0;
static int      s_accCct     = 0;
static uint32_t s_lastSendMs   = 0;
static bool     s_cctMode      = false;   // false=调亮度（默认），true=调色温（双击切换）
static uint32_t s_cctModeActMs = 0;       // 色温模式下最近一次操作时刻（超时自动回亮度模式）

static uint32_t s_lastActiveMs = 0;

static int8_t clampDelta(int d) {
    if (d >  ESPNOW_DELTA_LIMIT) return  (int8_t) ESPNOW_DELTA_LIMIT;
    if (d < -ESPNOW_DELTA_LIMIT) return -(int8_t) ESPNOW_DELTA_LIMIT;
    return (int8_t)d;
}

// 把累计的增量发出去（受最小间隔限制，剩余部分留到下一轮）
static void flushPending() {
    if (!espnow_paired()) {
        s_accBright = 0;
        s_accCct    = 0;
        return;
    }
    if (s_accBright == 0 && s_accCct == 0) {
        return;
    }

    const uint32_t now = millis();
    if (now - s_lastSendMs < ESPNOW_CMD_MIN_INTERVAL_MS) {
        return;
    }
    s_lastSendMs = now;

    if (s_accBright != 0) {
        const int8_t d = clampDelta(s_accBright);
        if (espnow_send_command(ESPNOW_CMD_NUDGE_BRIGHT, d)) {
            s_accBright -= d;
        }
    }
    if (s_accCct != 0) {
        const int8_t d = clampDelta(s_accCct);
        if (espnow_send_command(ESPNOW_CMD_NUDGE_CCT, d)) {
            s_accCct -= d;
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(50);

    Serial.println();
    Serial.println(F("=============================================="));
    Serial.printf(" Sunlike 无线旋钮  v%s\n", FW_VERSION);
    Serial.printf(" 构建 %s %s\n", __DATE__, __TIME__);
    Serial.println(F(" PWM: 无（控制器不驱动 LED）"));
    Serial.println(F("=============================================="));

    power_init();                       // 必须最先做：配置唤醒源

    g_rotary.begin();
    espnow_init();

    s_lastActiveMs = millis();

    Serial.printf("[BOOT] %s / 信道 %d / 唤醒来源 %s / FreeHeap=%u\n",
                  espnow_paired() ? "已配对" : "未配对（扫描中）",
                  (int)espnow_channel(),
                  power_woke_from_sleep() ? "睡眠" : "上电",
                  (unsigned)ESP.getFreeHeap());
}

void loop() {
    espnow_poll();
    g_rotary.poll();

    // ---- 双击：切换 亮度 / 色温 调节模式 ----
    if (g_rotary.takeDoubleClick()) {
        s_lastActiveMs = millis();
        s_cctMode = !s_cctMode;
        if (s_cctMode) {
            s_cctModeActMs = s_lastActiveMs;
        }
        Serial.printf("[KEY] 双击切换调节模式 -> %s\n", s_cctMode ? "色温" : "亮度");
    }

    // ---- 旋转：按当前模式调亮度或调色温（双击切换）----
    const int steps = g_rotary.takeSteps();
    if (steps != 0) {
        s_lastActiveMs = millis();
        if (s_cctMode) {
            s_accCct += steps;
            s_cctModeActMs = s_lastActiveMs;
        } else {
            s_accBright += steps;
        }
    }

    // ---- 单击：开/关 ----
    if (g_rotary.takeClick()) {
        s_lastActiveMs = millis();
        if (espnow_paired()) {
            espnow_send_command(ESPNOW_CMD_TOGGLE, 0);
        }
    }

    // ---- 长按 5s：清除配对并重启（重启后重新扫描）----
    if (g_rotary.takeLongPress()) {
        Serial.println(F("[KEY] 长按 5s -> 清除配对并重启"));
        espnow_clear_pairing();
        delay(300);
        ESP.restart();
    }

    flushPending();

    // ---- 色温模式闲置自动回默认亮度模式（控制器无指示灯，避免隔一会儿拿起误调色温）----
    const uint32_t now = millis();
    if (s_cctMode && (uint32_t)(now - s_cctModeActMs) >= CCT_MODE_TIMEOUT_MS) {
        s_cctMode = false;
        Serial.println(F("[KEY] 色温模式闲置 30s -> 自动切回默认亮度模式"));
    }

    // ---- 无操作休眠 ----
    static uint32_t lastCheckMs = 0;
    if (now - lastCheckMs >= SLEEP_CHECK_MS) {
        lastCheckMs = now;
        if (now - s_lastActiveMs >= SLEEP_IDLE_MS &&
            s_accBright == 0 && s_accCct == 0 && !espnow_busy() && !g_rotary.isBusy()) {
            s_cctMode = false;          // 睡前也确保回到默认亮度模式
            espnow_prepare_sleep();     // 睡前停 ESP-NOW 与 WiFi，真正压低轻睡电流
            power_sleep();              // 阻塞直到被旋钮/按键唤醒

            // 唤醒瞬间立刻采一次 EC11（不阻塞拉起 WiFi，首条有效指令入队时自动拉起射频并发送）
            g_rotary.poll();
            espnow_on_wakeup();
            s_lastActiveMs = millis();
            Serial.println(F("[PWR] 已唤醒"));
        }
    }

    delay(1);
}
