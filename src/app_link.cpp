// ============================================================================
// app_link —— 巴法云(bemfa) MQTT 接入 + ArduinoOTA
//
// 云端链路：米家 App / 小爱同学 -> 巴法云 -> MQTT(bemfa.com:9501) -> 本机
//
// 为什么用巴法云：米家第三方平台接入（点灯科技等）自 2025-07-01 起已下线，
// 个人 DIY 设备只能通过巴法云这类“其他平台设备”通道进入米家。
// 设备类型由主题名后三位决定，002 = 灯泡，详见 config.h 的 BEMFA_TOPIC。
//
// 消息格式（灯泡 002）：
//   on / off                 开关
//   on#80                    开灯 + 亮度 80（1~100）
//   on#60#4000               第三段 2000~7000 视为色温（K）
//   on#100#16711680          第三段为十进制 RGB，本灯无彩色，忽略
// ============================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <PubSubClient.h>
#include <ArduinoOTA.h>
#include <math.h>

#include "app_link.h"
#include "config.h"
#include "light_engine.h"
#include "esp_now_link.h"
#include "net_provision.h"

extern LightEngine g_light;

namespace {

bool     s_enabled             = false;   // 网络栈是否已启动（含配网）
bool     s_cloud               = false;   // 是否具备云端凭证
bool     s_has_wifi_cred       = false;   // 是否存在可用 WiFi 凭证（无凭证时不反复扫信道）
bool     s_wifi_connected_prev = false;   // 记录连接边沿，连上路由器后立即重关 WiFi 省电
bool     s_wifi_connecting     = false;   // 当前是否处于限时连网扫描窗口内
uint8_t  s_wifi_fail_count     = 0;       // 连续连网失败次数（用于阶梯退避）
uint8_t  s_last_wifi_ch        = 1;       // 断网后锁定供 ESP-NOW 使用的信道（默认 1，连过后记路由器信道）
bool     s_need_channel_lock   = false;   // 停扫后若底层异步未就绪，稍后补锁信道
bool     s_ota_started         = false;
bool     s_subscribed          = false;
uint32_t s_last_report         = 0;
uint32_t s_wifi_attempt_ms     = 0;       // 本轮连网尝试开始时刻
uint32_t s_wifi_next_try_ms    = 0;       // 静默期结束、允许下次重连的时刻
uint32_t s_last_ch_lock_ms     = 0;       // 上次尝试补锁信道的时刻
uint8_t  s_mqtt_fail_count     = 0;       // 连续 MQTT 重连失败次数（阶梯退避，避免外网断连反复卡主循环）
uint32_t s_mqtt_next_try_ms    = 0;       // 允许下次 MQTT 重连的时刻
uint32_t s_last_sub_ms         = 0;
bool     s_has_local_act       = false;   // 本地旋钮是否已有过操作
uint32_t s_last_local_act_ms   = 0;       // 最近一次本地旋钮操作时刻

// MQTT 阶梯重连间隔（2s 阻塞超时下，外网断连时从 8s 逐步退避到 60s，并避让用户操作）
const uint32_t MQTT_RETRY_1_MS          = 8000;
const uint32_t MQTT_RETRY_2_MS          = 15000;
const uint32_t MQTT_RETRY_3_MS          = 30000;
const uint32_t MQTT_RETRY_MAX_MS        = 60000;
const uint32_t MQTT_DEFER_USER_MS       = 10000;   // 本地或无线旋钮 10s 内有操作时延后阻塞重连

// 有凭证但无网时的限时连网 + 静默锁信道参数：
// 关闭底层自动无限重连（否则 STA 会在 1~13 信道死循环扫频，无线旋钮 100% 失联），
// 改为短窗口尝试连网 -> 失败即停扫并锁定单信道供 ESP-NOW 稳定工作 -> 阶梯退避后再探网。
const uint32_t WIFI_CONNECT_WINDOW_MS   = 10000;   // 单次连网窗口上限（足够弱网 DHCP）
const uint32_t WIFI_FAST_FAIL_MIN_MS    = 3000;    // 明确 NO_AP/CONNECT_FAILED 时提前停扫
const uint32_t WIFI_DROP_RETRY_DELAY_MS = 15000;   // 运行中断网后先锁信道静默 15s 再重连
const uint32_t WIFI_COOLDOWN_1_MS       = 30000;   // 第 1 次失败静默 30s（兼顾停电同时开机）
const uint32_t WIFI_COOLDOWN_2_MS       = 60000;   // 第 2 次失败静默 60s
const uint32_t WIFI_COOLDOWN_MAX_MS     = 180000;  // 持续无网静默 3 分钟（>95% 时间稳定在单信道）
const uint32_t WIFI_DEFER_ESPNOW_MS     = 15000;   // 无线旋钮 15s 内有操作时延后后台扫网

// 上一次成功上报的值，用于去重（云端按消息条数计费，能少发就少发）
int32_t  s_last_pw  = -1;
int32_t  s_last_bri = -1;

// 云端凭证：App 配网下发的优先，其次用 config.h 里写死的
String s_uid;
String s_topic;
ProvisionData s_prov;

WiFiClient   s_net;
PubSubClient s_mqtt(s_net);

inline bool topicIsLamp() {
    const size_t n = s_topic.length();
    return n >= 3 && s_topic.substring(n - 3) == "002";
}

// 主题兜底：NVS 里的主题若为空/损坏（例如旧固件遗留数据），用它保证设备仍能工作。
// 与 net_provision 的 defaultTopic() 规则保持一致：lamp + MAC 后 6 位 + 002
String fallbackTopic() {
    String mac = WiFi.macAddress();
    mac.replace(":", "");
    if (mac.length() > 6) mac = mac.substring(mac.length() - 6);
    return String("lamp") + mac + "002";
}

// OTA 密码：config.h 填了就用填的；留空则用 MAC 后 6 位派生，保证每台设备不同，
// 避免“一个密码泄露 = 全部量产机可被局域网刷入任意固件”。
String otaPassword() {
    if (strlen(OTA_PASSWORD) >= 1) return String(OTA_PASSWORD);

    String mac = WiFi.macAddress();
    mac.replace(":", "");
    if (mac.length() > 6) mac = mac.substring(mac.length() - 6);
    return String("sl") + mac;
}

// ---------------------------------------------------------------------------
// 解析一条云端指令，直接驱动本地引擎
//   无法识别的消息直接忽略，失败也不影响灯（本地始终可用）
// ---------------------------------------------------------------------------
void applyCommand(const String & cmd) {
    if (cmd.length() == 0) return;

    if (cmd == "off") {
        g_light.setPower(false);
        return;
    }

    if (cmd.startsWith("on")) {
        // on#亮度#RGB：用不到的功能可以省略，所以字段数不固定
        const int p1 = cmd.indexOf('#');
        const int p2 = (p1 >= 0) ? cmd.indexOf('#', p1 + 1) : -1;

        if (p1 >= 0) {
            const String briStr = (p2 >= 0) ? cmd.substring(p1 + 1, p2)
                                            : cmd.substring(p1 + 1);
            if (briStr == "0") {
                g_light.setBrightness(0.0f); // 显式下发 0% -> 自动关断
                return;
            }
            const int32_t bri = briStr.toInt();
            if (bri >= 1 && bri <= 100) {
                g_light.setBrightness((float)bri / 100.0f);
            }
        }

        // 先应用下发的亮度再开灯：避免原亮度为 0 时被先抬到默认唤醒亮度
        g_light.setPower(true);

        // 第三段：巴法云文档写的是“rgb 值或色温”。
        //   十进制 RGB 一般 ≥ 65536（如红色 16711680），色温是 2000~7000 的整数，
        //   这里按数值大小区分：小的当色温用，大的当 RGB 忽略（本灯只有冷暖白）。
        if (p2 >= 0) {
            const int32_t third = cmd.substring(p2 + 1).toInt();
            if (third >= 2000 && third <= 7000) {
                g_light.setCct((float)(third - CCT_WARM_K) /
                               (float)(CCT_COOL_K - CCT_WARM_K));
            }
        }
        return;
    }

    // 其他消息（例如云端的自定义主题推送）直接忽略
}

void onMqttMessage(char * topic, byte * payload, unsigned int len) {
    (void)topic;                            // 只订阅了一个主题

    String cmd;
    cmd.reserve(len + 1);
    for (unsigned int i = 0; i < len; ++i) {
        cmd += (char)payload[i];
    }
    cmd.trim();                              // 容忍云端多打的空白/换行

    Serial.printf("[CLOUD] 收到指令: %s\n", cmd.c_str());
    applyCommand(cmd);

    // 这里用非 force 上报：状态与上次相同时直接跳过，避免云端回推造成消息回环
    // （每轮两条消息，既消耗巴法云额度又可能被限流）。
    // 真正的状态变化仍会立即发出；万一被 300ms 节流丢掉，主循环的 takeDirty 会补发。
    app_link_report(false);
}

// 启用 ESP-NOW 时必须彻底关闭 WiFi Modem Sleep：
// Arduino WiFi 连上路由器后会恢复默认省电，导致主板间歇休眠漏收无线旋钮指令。
void disableWifiPowerSaveIfNeeded() {
#if ENABLE_ESP_NOW
    WiFi.setSleep(false);
    esp_wifi_set_ps(WIFI_PS_NONE);
#endif
}

// 尝试将射频锁定到 s_last_wifi_ch；若底层仍在收尾扫频返回失败，则标记待主循环重试
void tryLockEspNowChannel(uint32_t now) {
#if ENABLE_ESP_NOW
    const esp_err_t r = esp_wifi_set_channel(s_last_wifi_ch, WIFI_SECOND_CHAN_NONE);
    s_need_channel_lock = (r != ESP_OK || WiFi.channel() != (int)s_last_wifi_ch);
    s_last_ch_lock_ms   = now;
#else
    (void)now;
    s_need_channel_lock = false;
#endif
}

// 停止 STA 扫频并把射频锁定在固定信道，确保离线时无线旋钮不受信道跳变影响
void stopWiFiScanAndLockChannel() {
    esp_wifi_scan_stop();                   // 先显式停止可能残留的主动扫频
    WiFi.disconnect(false);                 // 保留 STA 与 NVS 凭证，仅停止扫频/握手
    disableWifiPowerSaveIfNeeded();
    tryLockEspNowChannel(millis());
}

// 发起一次有界 WiFi 连接尝试（调用前已确认 s_has_wifi_cred == true）
void beginWiFiAttempt(uint32_t now, bool logVerbose) {
    s_need_channel_lock = false;
    disableWifiPowerSaveIfNeeded();
    if (s_prov.valid()) {
        WiFi.begin(s_prov.ssid.c_str(), s_prov.pswd.c_str());
        if (logVerbose) {
            Serial.printf("[NET] 连接 WiFi：%s（App 配网）\n", s_prov.ssid.c_str());
        } else {
            Serial.printf("[NET] 后台重试连接 WiFi：%s\n", s_prov.ssid.c_str());
        }
    } else if (strlen(LOCAL_WIFI_SSID) >= 1) {
        WiFi.begin(LOCAL_WIFI_SSID, LOCAL_WIFI_PASSWORD);
        if (logVerbose) {
            Serial.printf("[NET] 连接 WiFi：%s\n", LOCAL_WIFI_SSID);
        } else {
            Serial.printf("[NET] 后台重试连接 WiFi：%s\n", LOCAL_WIFI_SSID);
        }
    } else {
        WiFi.begin();                       // 无参调用 = 使用 NVS 中已保存的凭证
        if (logVerbose) {
            Serial.println(F("[NET] 连接 WiFi：使用芯片内已保存的凭证"));
        } else {
            Serial.println(F("[NET] 后台重试连接 WiFi（芯片已保存凭证）"));
        }
    }
    s_wifi_connecting = true;
    s_wifi_attempt_ms = now;
}

uint32_t wifiCooldownForFailures(uint8_t fails) {
    if (fails <= 1) return WIFI_COOLDOWN_1_MS;
    if (fails == 2) return WIFI_COOLDOWN_2_MS;
    return WIFI_COOLDOWN_MAX_MS;
}

// ---------------------------------------------------------------------------
// WiFi：优先用 App 配网下发的，其次 config.h 里写死的，最后复用芯片 NVS
//       * 关闭底层 AutoReconnect，避免路由器离线时 STA 在 1~13 信道无限扫频拖垮 ESP-NOW；
//       * 无任何凭证时直接静默锁定信道 1；有凭证时走限时连接 + 静默锁信道 + 阶梯退避重连。
// ---------------------------------------------------------------------------
void startWiFi() {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(false);
    disableWifiPowerSaveIfNeeded();
    s_wifi_connected_prev = false;
    s_wifi_connecting     = false;
    s_wifi_fail_count     = 0;

    if (s_prov.valid() || strlen(LOCAL_WIFI_SSID) >= 1) {
        s_has_wifi_cred = true;
    } else {
        wifi_config_t conf = {};
        s_has_wifi_cred = (esp_wifi_get_config(WIFI_IF_STA, &conf) == ESP_OK &&
                           conf.sta.ssid[0] != '\0');
    }

    const uint32_t now = millis();
    if (s_has_wifi_cred) {
        beginWiFiAttempt(now, true);
    } else {
        stopWiFiScanAndLockChannel();
        Serial.printf("[NET] 无 WiFi 凭证，保持 STA 静默（固定信道 %d 供 ESP-NOW 使用）\n",
                      (int)s_last_wifi_ch);
    }
}

uint32_t mqttBackoffForFailures(uint8_t fails) {
    if (fails <= 1) return MQTT_RETRY_1_MS;
    if (fails == 2) return MQTT_RETRY_2_MS;
    if (fails == 3) return MQTT_RETRY_3_MS;
    return MQTT_RETRY_MAX_MS;
}

bool isUserRecentlyActive(uint32_t window_ms) {
    if (s_has_local_act && (uint32_t)(millis() - s_last_local_act_ms) < window_ms) {
        return true;
    }
#if ENABLE_ESP_NOW
    if (espnow_link_recently_active(window_ms)) {
        return true;
    }
#endif
    return false;
}

void mqttReconnect() {
    const uint32_t now = millis();
    if ((int32_t)(now - s_mqtt_next_try_ms) < 0) return;

    // 正在操作本地或无线旋钮时延后阻塞的 TCP 握手，保证调光手感与渐变不卡顿
    if (isUserRecentlyActive(MQTT_DEFER_USER_MS)) return;

    // ClientID 必须是私钥本身，否则会回落到账号密码鉴权而失败
    if (s_mqtt.connect(s_uid.c_str())) {
        s_mqtt_fail_count  = 0;
        s_mqtt_next_try_ms = millis();
        s_subscribed       = false;         // 交给下面的订阅重试逻辑去订阅
        s_last_sub_ms      = 0;
        Serial.printf("[CLOUD] 巴法云已连接，准备订阅 %s\n", s_topic.c_str());
        s_last_pw  = -1;                    // 重新上线后强制补报一次完整状态
        s_last_bri = -1;
        app_link_report(true);
    } else {
        if (s_mqtt_fail_count < 10) {
            s_mqtt_fail_count++;
        }
        const uint32_t wait_ms = mqttBackoffForFailures(s_mqtt_fail_count);
        s_mqtt_next_try_ms = millis() + wait_ms;
        Serial.printf("[CLOUD] 巴法云连接失败 (state=%d)，%lus 后重试\n",
                      s_mqtt.state(), (unsigned long)(wait_ms / 1000));
    }
}

// 订阅可能因为主题还没在控制台创建而失败，所以失败 3s 重试、成功 30s 刷新一次
void subscribeTick() {
    const bool needRetry   = !s_subscribed && (millis() - s_last_sub_ms >= 3000);
    const bool needRefresh =  s_subscribed && (millis() - s_last_sub_ms >= 30000);
    if (!needRetry && !needRefresh) return;

    s_last_sub_ms = millis();
    const bool ok = s_mqtt.subscribe(s_topic.c_str());

    if (ok) {
        if (!s_subscribed) {
            s_subscribed = true;
            Serial.printf("[CLOUD] 已订阅 %s\n", s_topic.c_str());
            app_link_report(true);
        }
    } else {
        s_subscribed = false;
        Serial.printf("[CLOUD] 订阅 %s 失败（主题是否已在巴法云控制台创建？）\n",
                      s_topic.c_str());
    }
}

}  // namespace

// ---------------------------------------------------------------------------
// 初始化
// ---------------------------------------------------------------------------
void app_link_begin() {
    // App 配网下发的凭证优先于 config.h 里写死的
    const bool hasProv = provision_load(s_prov);
    s_uid   = hasProv && s_prov.uid.length()   >= 8 ? s_prov.uid   : String(BEMFA_UID);
    s_topic = hasProv && s_prov.topic.length() >= 3 ? s_prov.topic : String(BEMFA_TOPIC);

    s_mqtt.setServer(BEMFA_HOST, BEMFA_PORT);
    s_mqtt.setCallback(onMqttMessage);
    s_mqtt.setKeepAlive(60);
    s_mqtt.setBufferSize(256);              // 默认 128，留点余量

    // 连接超时直接决定“断网时旋钮有多卡”：PubSubClient::connect() 是阻塞的，
    // 每重试一次主循环就停这么久。2s + 8s 重试间隔 => 最坏占用约 20% 的时间。
    s_mqtt.setSocketTimeout(2);

    // 上电后第一次连接立即发起，不用白等一个完整重试窗口
    s_mqtt_fail_count  = 0;
    s_mqtt_next_try_ms = millis();

    // 没有云端凭证也要把 WiFi 和配网跑起来：凭证正是通过配网下发的
    s_cloud   = s_uid.length() >= 8;
    s_enabled = true;
    startWiFi();

    // 兜底：主题为空（旧固件遗留 / NVS 损坏）会导致设备永远订阅失败。
    // 必须放在 startWiFi() 之后：WiFi 未初始化时 macAddress() 返回全 0，
    // 会生成 "lamp000000002" 这种所有设备共用的主题，反而造成串控。
    if (s_topic.length() < 3) {
        s_topic = fallbackTopic();
        Serial.printf("[CLOUD] 主题缺失，改用 MAC 兜底主题 %s\n", s_topic.c_str());
    }

    if (!s_cloud) {
        Serial.println(F("[CLOUD] 无云端凭证 -> 本地运行（长按旋钮 5s 进入 AP 配网）"));
        return;
    }
    if (!topicIsLamp()) {
        Serial.println(F("[CLOUD] 主题后三位不是 002，米家不会识别成灯泡！"));
    }
    Serial.printf("[CLOUD] 巴法云主题 %s（%s:%d，凭证来自%s，私钥长度 %d）\n",
                  s_topic.c_str(), BEMFA_HOST, BEMFA_PORT,
                  hasProv ? "App 配网" : "config.h", (int)s_uid.length());
}

// ---------------------------------------------------------------------------
// 主循环
// ---------------------------------------------------------------------------
void app_link_run() {
    if (s_enabled) {
        const wl_status_t st = WiFi.status();
        const uint32_t now   = millis();

        if (st == WL_CONNECTED) {
            s_need_channel_lock = false;
            if (!s_wifi_connected_prev) {
                s_wifi_connected_prev = true;
                s_wifi_connecting     = false;
                s_wifi_fail_count     = 0;
                s_mqtt_fail_count     = 0;
                s_mqtt_next_try_ms    = now;
                // 路由器握手完成后协议栈可能重新开启 Modem Sleep，这里立即再次关闭
                disableWifiPowerSaveIfNeeded();
                const int ch = WiFi.channel();
                if (ch >= 1 && ch <= 13) {
                    s_last_wifi_ch = (uint8_t)ch;
                }
                Serial.printf("[NET] WiFi 已连接，信道 %d，IP %s\n",
                              ch, WiFi.localIP().toString().c_str());
            }
            if (s_cloud) {
                if (!s_mqtt.connected()) {
                    s_subscribed = false;
                    mqttReconnect();
                }
                s_mqtt.loop();
                if (s_mqtt.connected()) subscribeTick();
            }
        } else if (s_has_wifi_cred) {
            if (s_wifi_connected_prev) {
                // 运行中断网：先断 MQTT 并立刻停扫锁回原信道，保证无线旋钮不断联
                s_wifi_connected_prev = false;
                if (s_mqtt.connected()) s_mqtt.disconnect();
                stopWiFiScanAndLockChannel();
                s_wifi_connecting  = false;
                s_wifi_fail_count  = 0;
                s_wifi_next_try_ms = now + WIFI_DROP_RETRY_DELAY_MS;
                Serial.printf("[NET] WiFi 已断开，锁定信道 %d 维持无线旋钮（%lus 后重试）\n",
                              (int)s_last_wifi_ch,
                              (unsigned long)(WIFI_DROP_RETRY_DELAY_MS / 1000));
            } else if (s_wifi_connecting) {
                // 有界连网窗口：明确找不到 AP/鉴权失败则提前收手，否则最多等 10s
                const uint32_t elapsed = (uint32_t)(now - s_wifi_attempt_ms);
                const bool fastFail = (st == WL_NO_SSID_AVAIL || st == WL_CONNECT_FAILED) &&
                                      elapsed >= WIFI_FAST_FAIL_MIN_MS;
                if (fastFail || elapsed >= WIFI_CONNECT_WINDOW_MS) {
                    stopWiFiScanAndLockChannel();
                    s_wifi_connecting = false;
                    if (s_wifi_fail_count < 10) {
                        s_wifi_fail_count++;
                    }
                    const uint32_t cooldown = wifiCooldownForFailures(s_wifi_fail_count);
                    s_wifi_next_try_ms = now + cooldown;
                    Serial.printf("[NET] WiFi 暂不可达，停止扫频并锁定信道 %d 供无线旋钮使用（%lus 后重试）\n",
                                  (int)s_last_wifi_ch,
                                  (unsigned long)(cooldown / 1000));
                }
            } else if ((int32_t)(now - s_wifi_next_try_ms) >= 0) {
                // 静默期满：若用户刚操作过无线旋钮，则延后扫网，避免打断当前调光
                const bool ctrlBusy =
#if ENABLE_ESP_NOW
                    espnow_link_recently_active(WIFI_DEFER_ESPNOW_MS);
#else
                    false;
#endif
                if (!ctrlBusy) {
                    if (s_mqtt.connected()) s_mqtt.disconnect();
                    beginWiFiAttempt(now, false);
                }
            }
        }

        // 停扫后若 esp_wifi_set_channel() 因底层异步状态返回失败，每 50ms 补锁直到落定
        if (st != WL_CONNECTED && !s_wifi_connecting && s_need_channel_lock &&
            (uint32_t)(now - s_last_ch_lock_ms) >= 50) {
            tryLockEspNowChannel(now);
        }
    }

    // OTA 只要有 WiFi 就启用，与云端解耦（纯本地模式下 WiFi 未启动，自然不会进来）。
    // OTA 与 MQTT 各跑各的；LEDC 的 PWM 由硬件维持，上传期间灯也不会闪。
    if (!s_ota_started && WiFi.status() == WL_CONNECTED) {
        // 主机名加 MAC 后缀：同一局域网里有多台同型号灯时，mDNS 名字冲突会让后启动的
        // 设备抢不到 sunlike-lamp.local，售后就不知道该刷哪一台
        String otaHost = String(OTA_HOSTNAME);
        {
            String mac = WiFi.macAddress();
            mac.replace(":", "");
            if (mac.length() >= 4) {
                otaHost += "-";
                otaHost += mac.substring(mac.length() - 4);
            }
        }
        ArduinoOTA.setHostname(otaHost.c_str());

        const String otaPwd = otaPassword();
        ArduinoOTA.setPassword(otaPwd.c_str());

        ArduinoOTA.onStart([]() {
            // 注意：进入 OTA 后 ArduinoOTA.handle() 会独占 CPU，主循环的 update() 不再执行，
            // 所以只调用 setPower() 是不够的（它只改状态位），必须直接写硬件占空比。
            // 只关硬件、不改变逻辑开关状态：若 OTA 中途失败，主循环恢复后会淡入回原亮度
            g_light.forceOff();
            Serial.println(F("[OTA] 开始接收固件，LED 已立即关断"));
        });
        ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
            static uint8_t last_pct = 255;
            uint8_t pct = (uint8_t)(progress * 100 / total);
            if (pct / 10 != last_pct / 10) {
                last_pct = pct;
                Serial.printf("[OTA] %u%%\n", pct);
            }
        });
        ArduinoOTA.onEnd([]() {
            Serial.println(F("[OTA] 接收完成，设备即将重启"));
        });
        ArduinoOTA.onError([](ota_error_t error) {
            Serial.printf("[OTA] 接收错误 (代码 %u)\n", error);
        });

        ArduinoOTA.begin();
        s_ota_started = true;
        Serial.printf("[OTA] 就绪：%s.local（密码 %s）\n", otaHost.c_str(), otaPwd.c_str());
    }

    if (s_ota_started) {
        ArduinoOTA.handle();
    }
}

// ---------------------------------------------------------------------------
// 状态回传
// ---------------------------------------------------------------------------
bool app_link_report(bool force) {
    if (!s_cloud) return true;              // 还没配网，视为“无需上报”
    if (!s_mqtt.connected()) return false;  // 云端还没连上，返回 false 让调用方稍后重试

    const uint32_t now = millis();
    if (!force && (now - s_last_report) < REPORT_MIN_INTERVAL) {
        return false;                       // 被节流，调用方应该稍后重试
    }

    // 与下发严格互逆：下发 v/100，上报 b*100
    int32_t bri = (int32_t)lroundf(g_light.brightness() * 100.0f);
    if (bri < 1)   bri = 1;
    if (bri > 100) bri = 100;

    const int32_t pw = g_light.power() ? 1 : 0;

    // 状态没变化就不发（force 用于响应云端查询，必须发）
    if (!force && pw == s_last_pw && bri == s_last_bri) {
        return true;
    }

    s_last_report = now;
    s_last_pw     = pw;
    s_last_bri    = bri;

    char payload[16];
    if (!pw) {
        strcpy(payload, "off");
    } else {
        snprintf(payload, sizeof(payload), "on#%d", (int)bri);
    }

    // 发到 <topic>/set：推送给订阅者（米家 App），且不会回推给自己，无回环风险
    char pub_topic[48];
    snprintf(pub_topic, sizeof(pub_topic), "%s/set", s_topic.c_str());

    if (!s_mqtt.publish(pub_topic, payload)) {
        s_last_pw  = -1;                    // 发布失败，下一轮重发
        s_last_bri = -1;
        return false;
    }
    return true;
}

void app_link_notify_user_active() {
    s_has_local_act     = true;
    s_last_local_act_ms = millis();
}

// ---------------------------------------------------------------------------
// 手动进入 AP 配网模式（长按 5s 触发；配网模式下再长按 5s 或超时退出）
// ---------------------------------------------------------------------------
void app_link_enter_provision() {
    if (s_mqtt.connected()) {
        s_mqtt.disconnect();
    }
    s_subscribed = false;

    provision_runPortal();

    // 退出配网后恢复 STA WiFi、OTA 注册与 ESP-NOW
    s_ota_started = false;
    startWiFi();
    espnow_link_resume();
}

// ---------------------------------------------------------------------------
// 恢复出厂
//   清掉 App 配网存下的 WiFi/私钥/主题，并删除芯片里保存的 WiFi，
//   重启后连不上会自动进 AP 配网。灯光记忆由调用方（main.cpp）清空。
// ---------------------------------------------------------------------------
void app_link_reset() {
    Serial.println(F("[CLOUD] 清除配网信息，设备即将重启（如需配网请长按旋钮 5s）"));
    if (s_mqtt.connected()) {
        s_mqtt.disconnect();
    }
    provision_clear();
    delay(200);
    ESP.restart();
}

bool app_link_online() {
    return s_cloud && WiFi.status() == WL_CONNECTED && s_mqtt.connected();
}
