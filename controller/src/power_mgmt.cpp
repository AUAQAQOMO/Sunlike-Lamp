#include "power_mgmt.h"

#include <Arduino.h>
#include <esp_sleep.h>
#include <driver/gpio.h>

#include "config.h"

namespace {
bool s_wokeFromSleep = false;
}

void power_init() {
    const esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
    s_wokeFromSleep = (cause == ESP_SLEEP_WAKEUP_GPIO);

    // 三个引脚都做低电平唤醒源。
    //   * C3 没有 RTC IO（SOC_RTCIO_PIN_COUNT = 0），rtc_gpio_* 系列 API 不存在；
    //     但 GPIO 由常电域供电，light sleep 期间 INPUT_PULLUP 的上拉是保持的，
    //     所以非 RTC 引脚（GPIO6）也能安全地当唤醒源。
    //   * 不用 deep sleep 的原因见 power_mgmt.h。
    gpio_wakeup_enable((gpio_num_t)PIN_EC11_A,   GPIO_INTR_LOW_LEVEL);
    gpio_wakeup_enable((gpio_num_t)PIN_EC11_B,   GPIO_INTR_LOW_LEVEL);
    gpio_wakeup_enable((gpio_num_t)PIN_EC11_KEY, GPIO_INTR_LOW_LEVEL);
    esp_sleep_enable_gpio_wakeup();
}

bool power_woke_from_sleep() {
    return s_wokeFromSleep;
}

void power_sleep() {
    Serial.flush();
    delay(20);                          // 让串口最后一帧发完

    // 睡前按 A/B 当前静止电平动态配置唤醒极性：
    // 若旋钮恰好停在低电平档位（如半周期 EC11 的 00 定位点），写死 LOW_LEVEL 会 0ms 秒醒、
    // 导致控制器永远睡不下去并快速耗光电池。改为“与当前电平相反的电平触发”，
    // 无论停在 00/01/10/11 哪种状态都能真正入睡，且任意方向拧动必醒。
    gpio_wakeup_enable((gpio_num_t)PIN_EC11_A,
                       digitalRead(PIN_EC11_A) == HIGH ? GPIO_INTR_LOW_LEVEL : GPIO_INTR_HIGH_LEVEL);
    gpio_wakeup_enable((gpio_num_t)PIN_EC11_B,
                       digitalRead(PIN_EC11_B) == HIGH ? GPIO_INTR_LOW_LEVEL : GPIO_INTR_HIGH_LEVEL);
    gpio_wakeup_enable((gpio_num_t)PIN_EC11_KEY, GPIO_INTR_LOW_LEVEL);

    esp_light_sleep_start();            // 阻塞直到被 GPIO 唤醒
}
