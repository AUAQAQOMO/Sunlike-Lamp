<div align="center">

# Sunlike 双色温智能台灯固件

**基于 ESP32-C3 + 双路 LGS63042EP 升压恒流的开源智能台灯与 ESP-NOW 无线旋钮系统**

[![Platform](https://img.shields.io/badge/MCU-ESP32--C3-blue.svg)](https://www.espressif.com/)
[![Framework](https://img.shields.io/badge/Framework-Arduino--ESP32%202.0.17-00979D.svg)](https://github.com/espressif/arduino-esp32)
[![Build](https://img.shields.io/badge/Build-PlatformIO-orange.svg)](https://platformio.org/)
[![PWM](https://img.shields.io/badge/PWM-19.5kHz%20%2F%2012--bit-success.svg)](#核心技术与设计说明)
[![Wireless](https://img.shields.io/badge/Wireless-ESP--NOW%20%2B%20MQTT%20%2B%20OTA-informational.svg)](#系统架构)

[核心特性](#一核心特性) ·
[系统架构](#二系统架构与目录结构) ·
[硬件概览](#三硬件与引脚定义) ·
[交互说明](#四交互与操作指南) ·
[快速开始](#五构建与烧录) ·
[配网与米家](#六巴法云配网与米家接入) ·
[无线旋钮](#七无线旋钮控制器) ·
[技术细节](#八核心技术与设计说明)

</div>

---

## 一、核心特性

* **高精度无频闪双路恒流调光**
  * 采用 ESP32-C3 **APB 80MHz / 19.5kHz / 12-bit（4096 级）**硬件 LEDC 输出，相比 10-bit 暗端精细度提升 4 倍，消除肉眼可见频闪与暗端台阶感。
  * 在「有效占空比空间」完成 **CIE 1931 $L^*$ 视觉明度曲线**混光与 **总有效电流守恒**（调色温不改变视觉亮度，暗端 0~8% 线性斜率彻底消除空转死档，50% 亮度对应 18.4% 标准视觉中灰），并为 3000K / 5700K 两路独立叠加硬件起亮死区补偿（`DUTY_MIN_WARM = 59` / `DUTY_MIN_COOL = 36`），确保任意色温下双路同步起亮、同步熄灭。
* **丝滑调光手感**
  * 支持一路旋至 `0/1000` 彻底熄灭；亮度为 `0` 熄灭时顺时针旋转可直接从 `1/1000` 最暗档点亮。
  * 亮度旋钮采用**真实旋转角速度（相邻格时间差 $\Delta t$）平滑分级**：匀速慢拧恒定 `3/1000`（0.3%/格，格格有物理变化且绝不越拧越窜），快速甩动平滑放大至 `55/1000`（约一圈拉满全程），无线旋钮合包与本地旋钮手感完全一致。
  * 主循环 60Hz 软件插值渐变（PWM 波形全程由 LEDC 硬件维持）：开关灯时长随亮度线性缩放（开灯 250~1500ms / 关灯 300~2000ms），旋钮实时调光收紧至 32~100ms 紧凑跟手，云端跨度调光保持 25~350ms 柔和过渡。
* **高可靠 ESP-NOW 无线旋钮生态（`controller/`）**
  * 电池供电独立无线旋钮，与台灯本体交互完全一致；采用**增量指令协议**，与手机 App / 小爱语音并行控制不冲突。
  * **抗丢包与自愈**：MAC 层发送回调确认 + 同 `seq` 最多 3 次自动重传 + 主板 `seq` 去重（防重复开关）；单条指令耗尽重传即触发 200ms/信道快速重扫，3 秒内找回台灯自动补发开关指令。
  * **真低功耗休眠**：无操作 60 秒关闭 WiFi 射频域进入 Light Sleep；休眠前按 EC11 A/B 静止电平动态配置反极性唤醒（杜绝 `00` 定位点秒醒）；唤醒先以 1kHz 完整采集首下操作，待首条指令入队再按需拉起射频。
  * **有网/无网均稳定**：主板连接 WiFi 后强制关闭 Modem Sleep；路由器离线或无 WiFi 凭证时自动停止无限扫频、锁定固定信道，并采用阶梯退避（30s → 60s → 180s）且在旋钮活跃 15s 内延后探网。
* **米家 / 小爱生态 + OTA + 掉电记忆**
  * 通过 **巴法云 MQTT** 接入米家 App 与小爱同学语音控制，支持手动长按 5 秒进入 **AP 配网**（配网期间仍可平滑调光，停手 2 秒后恢复慢闪提示）以及局域网 **ArduinoOTA** 无线升级。
  * 外网断连时 MQTT 采用 **8s → 15s → 30s → 60s 阶梯退避**并避让旋钮操作（最近 10s 有操作不触发阻塞重连），断网期间本地与无线旋钮始终丝滑可用。
  * 亮度、色温、开关状态防抖写入 NVS 掉电记忆（调光 2s 防抖、关灯 500ms 优先保存）。

---

## 二、系统架构与目录结构

### 系统架构

```mermaid
flowchart LR
    subgraph Cloud["云端与局域网"]
        MI["米家 App / 小爱同学"]
        BEMFA["巴法云 MQTT (bemfa.com:9501)"]
        APAPP["巴法 App / 小程序 (AP 配网 UDP 8266)"]
        OTA["ArduinoOTA 无线升级"]
        MI <--> BEMFA
    end

    subgraph Lamp["台灯驱动主板 (src/ · ESP32-C3)"]
        AL["app_link (WiFi / MQTT / OTA)"]
        NP["net_provision (AP 配网门户)"]
        ENL["esp_now_link (接收队列32 + seq去重)"]
        ROT["rotary (本地 EC11 1kHz 轮询)"]
        LE["LightEngine (混光 / 死区补偿 / 60Hz渐变)"]
        PWM["PwmHal (LEDC 19.5kHz / 12-bit)"]
        NVS["StateStore (NVS 掉电记忆)"]
        DRV["2× LGS63042EP (3000K / 5700K LED)"]

        AL <--> NP
        AL --> LE
        ENL --> LE
        ROT --> LE
        LE --> PWM --> DRV
        LE <--> NVS
        LE -. 状态回传 .-> AL
    end

    subgraph Ctrl["无线旋钮控制器 (controller/ · ESP32-C3)"]
        CROT["rotary (EC11 1kHz 轮询)"]
        CEN["espnow_link (TX队列 / MAC重传 / 快速重扫)"]
        PWR["power_mgmt (Light Sleep 动态极性唤醒)"]

        CROT --> CEN
        CROT -. 唤醒/活跃 .-> PWR
        PWR <--> CEN
    end

    BEMFA <--> AL
    APAPP -. AP 模式 .-> NP
    OTA -. 局域网 .-> AL
    CEN <== "ESP-NOW 14B 增量协议" ==> ENL
```

### 目录结构

```text
Sunlike-Lamp/
├── platformio.ini              # 台灯主板 PlatformIO 配置 (espressif32@6.9.0 / 双 OTA 分区)
├── src/                        # 台灯主板固件源码
│   ├── config.h                # 全部可调参数（引脚、PWM、死区门限、交互时序、巴法云配置）
│   ├── main.cpp                # 主循环调度、两段式长按、NVS 防抖保存、串口调试日志
│   ├── pwm_hal.{h,cpp}         # ESP32-C3 LEDC 硬件封装（APB 80MHz / 19.5kHz / 12-bit）
│   ├── light_engine.{h,cpp}    # 双色温混光引擎（CIE 1931 明度曲线、角速度步进、死区偏移、60Hz 渐变）
│   ├── rotary.{h,cpp}          # EC11 正交解码 + 按键消抖/单击/双击/两段式长按状态机
│   ├── state_store.{h,cpp}     # NVS 掉电记忆（仅差异键写入，保护 Flash）
│   ├── espnow_proto.h          # 无线控制器与台灯共享的 14 字节二进制协议定义
│   ├── esp_now_link.{h,cpp}    # 台灯侧 ESP-NOW 接收（32 槽队列、seq 去重、信道回传）
│   ├── net_provision.{h,cpp}   # 巴法官方 AP 配网协议（UDP 8266 + 配网期间可平滑调光）
│   └── app_link.{h,cpp}        # WiFi 限时扫频/锁信道管理、巴法云 MQTT 阶梯重连、ArduinoOTA
│
└── controller/                 # 无线旋钮控制器独立工程（详见 controller/README.md）
    ├── platformio.ini          # 控制器 PlatformIO 配置（纯 ESP-NOW，无第三方库依赖）
    ├── README.md               # 无线控制器详细使用与排查说明
    └── src/
        ├── config.h            # 控制器引脚、交互、重传、重扫与休眠参数
        ├── main.cpp            # 增量合并、模式超时复位、低功耗休眠调度
        ├── rotary.{h,cpp}      # EC11 正交解码 + 单击/双击/5s 长按 + 防打断忙状态检测
        ├── espnow_proto.h      # 与主板一致的 14 字节通信协议
        ├── espnow_link.{h,cpp} # MAC 回调重传、快速重扫、开关补发、睡前停 WiFi / 唤醒拉起
        └── power_mgmt.{h,cpp}  # Light Sleep 与 A/B 动态反极性 GPIO 唤醒
```

---

## 三、硬件与引脚定义

### 硬件拓扑
* **台灯驱动板**：USB-C → `CH224K`（PD 诱骗 20V）→ `LGS5145`（降压 3.3V）→ `ESP32-C3-MINI-1U-H4`；两路 `LGS63042EP` 升压恒流分别驱动 **3000K 暖白** 与 **5700K 冷白** 灯组（9V×4 串×7 并），采样电阻 `R_sense = 300mΩ`，单路满电流 `0.2V / 0.3Ω = 666.7mA`（总功率约 24W，两路平均电流之和恒定 ≤ 单路满电流）。
* **无线旋钮板**：USB-C 5V（仅供电）→ `TP4056` → 1S 锂电 → `ME6211` 3.3V → `ESP32-C3-MINI-1U-H4` + EC11 编码器（无指示灯）。

### 引脚映射

| 功能 | 台灯主板（`src/config.h`） | 无线控制器（`controller/src/config.h`） | 说明 |
|---|---|---|---|
| 3000K 暖白 PWM | `GPIO0` | — | 接 U4 (`LGS63042EP`) EN 引脚 |
| 5700K 冷白 PWM | `GPIO1` | — | 接 U5 (`LGS63042EP`) EN 引脚 |
| EC11 A 相 | `GPIO6` | `GPIO5` | 内部上拉，1kHz 正交解码 |
| EC11 B 相 | `GPIO4` | `GPIO6` | 注意两端 A/B 引脚顺序不同 |
| EC11 按键 KEY | `GPIO5` | `GPIO4` | 低电平有效 |
| 烧录与日志串口 | `UART0 (TX/RX 排针)` | `UART0 (H1 排针)` | USB-C 均未接 MCU DP/DM |

> **硬件使用提醒**
> 1. **电源适配器**：满功率输入约 1.4A@20V，建议使用 **支持 20V 且功率 ≥ 30W 的 PD 充电器**；若插 5V 非 PD 电源，升压比过高会导致灯暗或无法点亮（CH224K 的 PG 引脚未接 MCU）。
> 2. **烧录方式**：主板与控制器 USB-C 口分别用于 PD 诱骗和充电，烧写与串口监控请使用板上 UART0 排针（进下载模式按住 `BOOT` 再点 `RST`）。

---

## 四、交互与操作指南

台灯本体旋钮与无线旋钮保持高度一致的交互逻辑：

| 操作 | 台灯本体旋钮 | 无线旋钮控制器 |
|---|---|---|
| **直接旋转** | 开灯时按当前模式调亮度（按旋转角速度平滑分级 `3→55/1000`，慢拧匀速不窜、快甩一圈拉满，可拧至 `0` 熄灭）或调色温（2%/格）；关灯时屏蔽调节（**特例**：亮度为 `0` 熄灭且在亮度模式下，顺时针旋转直接从 `1/1000` 点亮） | 与台灯本体完全一致（发送增量命令驱动台灯） |
| **单击（<600ms）** | 开 / 关灯（若原亮度为 `0`，开灯自动唤醒至 20%） | 开 / 关灯 |
| **双击（≤350ms）** | 开灯状态下切换 **亮度 / 色温** 调节模式；色温模式闲置 **30 秒** 或 **关灯后** 自动切回默认亮度模式 | 切换 **亮度 / 色温** 调节模式；闲置 **30 秒** 或 **进休眠前** 自动切回默认亮度模式 |
| **长按 5 秒** | **进入 / 退出 AP 配网模式**（不自动进入；配网期间慢闪，支持旋钮平滑调光且操作后静默 2 秒不闪） | 清除控制器本地配对信息并重启重新扫描 |
| **持续长按满 10 秒** | 5 秒进配网后不松手继续按满 10 秒 → 快闪 3 下 **恢复出厂设置**（清空灯光记忆、无线旋钮配对、WiFi 与云端凭证）并重启 | — |

> 注：因为支持双击检测，单击按键需等待 `350ms` 双击窗口结束后触发；退出 AP 配网时持续按过头会自动屏蔽本次按压的 10 秒复位，防止误清零。

---

## 五、构建与烧录

### 1. 环境准备
* 安装 [PlatformIO](https://platformio.org/)（VSCode 插件或 CLI）；首次编译会自动拉取 `espressif32@6.9.0`（arduino-esp32 2.0.17）、`PubSubClient` 与 `ArduinoJson`。

### 2. 可选配置（`src/config.h`）

| 宏定义 | 默认值 | 说明 |
|---|---|---|
| `BEMFA_UID` / `BEMFA_TOPIC` | `""` | **量产建议留空**（靠 App 配网下发，每台设备独立主题）；单台调试可直接填写巴法私钥与 `002` 结尾主题 |
| `LOCAL_WIFI_SSID` / `PASSWORD` | `""` | 留空时优先用 App 配网凭证，其次复用芯片 NVS；若均无凭证则保持纯本地模式（锁定信道 1 供 ESP-NOW 使用） |
| `ENABLE_ESP_NOW` | `1` | `1` 启用无线旋钮并关闭主板 WiFi 省电；不配无线旋钮的批次可设为 `0` |
| `DUTY_MIN_WARM` / `DUTY_MIN_COOL` | `59` / `36` | 3000K / 5700K 12-bit 单路起亮门限，可按实测灯珠与恒流芯片个体微调 |
| `DEBUG_LIGHT_LOG` | `1` | 串口每秒打印一次 `[DBG]` 亮度、色温与两路真实 LEDC 寄存器占空比，量产时可置 `0` |

### 3. 编译与上传

```bash
# 1) 编译并烧录台灯主板（仓库根目录）
pio run -t upload
pio device monitor

# 2) 编译并烧录无线旋钮控制器
cd controller
pio run -t upload
pio device monitor
```

### 4. OTA 无线升级（台灯主板联网后可用）
主板连上 WiFi 后自动启用 ArduinoOTA：
* 主机名：`sunlike-lamp-<MAC后4位>.local`
* 默认密码：未在 `config.h` 填写 `OTA_PASSWORD` 时自动派生为 `sl<MAC后6位>`（启动串口会打印）
* 取消 `platformio.ini` 中 `upload_protocol = espota` 相关注释并填入 IP 与密码即可无线刷机；OTA 期间会自动关断 LED 输出防止亮屏。

---

## 六、巴法云配网与米家接入

### 1. 云端准备
1. 注册 **巴法云** 账号（巴法 App 或微信小程序“一键配网”），获取 32 位 **私钥**；
2. 创建一个 MQTT 设备主题，**末尾三位必须为 `002`**（巴法云据此识别为灯泡）；
3. 在 **米家 App → 添加设备 → 其他平台设备 → 巴法云** 绑定账号，设备即同步到米家并支持 **小爱同学** 语音控制。

### 2. 设备 AP 配网
1. 长按台灯主板旋钮 **5 秒**，台灯开始慢闪并开启无密码热点 `bemfa_<MAC后6位>`；
2. 手机连接该热点，使用巴法 App / “一键配网”小程序选择 **AP 配网** 下发 WiFi 与密钥；
3. 配网成功后自动保存并重启上线；如需中途取消，再次长按主板旋钮 **5 秒** 即可退出（超时 5 分钟也会自动退出）。

### 3. 云端指令格式
订阅主题收到的控制指令：
```text
on              # 开灯（若亮度为 0 则唤醒到 20%）
off             # 关灯
on#80           # 开灯并设亮度为 80%（on#0 自动关断）
on#60#4000      # 开灯 + 亮度 60% + 色温 4000K（第三段 2000~7000 视为色温，大数值 RGB 自动忽略）
```
台灯状态回传至 `<主题>/set`，格式为 `on#<1~100>` 或 `off`（因巴法云 002 协议第三段易被米家误判为 RGB 彩光，固件仅回传开关与亮度）。

---

## 七、无线旋钮控制器

完整文档见 [`controller/README.md`](controller/README.md)，简要配对与使用流程如下：

1. **首次配对**：台灯先上电（有网、断网、未配网均可），再给无线控制器上电。控制器自动以 **200ms/信道** 扫描 1~13 信道（全扫约 2.6 秒），收到台灯 `PAIR_RESP` 后双方将配对 MAC 与信道写入 NVS，此后断电重启无需再配。
2. **自动信道跟随**：路由器重启更换信道时，控制器可通过 30 秒周期 `PING/ACK` 自动跟随，或在单条指令失败后自动触发快速重扫并补发开关指令。
3. **重新配对**：若需更换新控制器，先持续长按台灯本体旋钮 **10 秒** 恢复出厂清除旧配对，再长按无线控制器 **5 秒** 清除自身配对重启即可自动重配。
4. **方向/格数适配**：若控制器旋转方向相反或两格才动一档，分别调整 `controller/src/config.h` 中的 `ENC_DIR`（`+1` / `-1`）和 `ENC_TICKS_PER_DETENT`（`4` / `2`）。

---

## 八、核心技术与设计说明

<details>
<summary><strong>1. 12-bit / 19.5kHz PWM 与单路独立死区补偿混光公式</strong></summary>

* ESP32-C3 LEDC 选择 `LEDC_USE_APB_CLK`（80MHz），在 12-bit（4096 级）下最高频率为 `80MHz / 4096 = 19531.25Hz`，设为 `19500Hz` 确保分频系数 ≥ 1.0，每级占空比仅 **12.5ns**。
* LGS63042EP 升压恒流芯片在 EN 数字调光下存在约 450~750ns 的最小导通脉宽死区（暖/冷两路因电路与灯珠差异略有不同），实测标定 `DUTY_MIN_WARM = 59`（`kDeadW = 58`）、`DUTY_MIN_COOL = 36`（`kDeadC = 35`）。
* 混光引擎在扣除双路死区后的有效区间 `[kEffMin=2, kEffMax=4002]` 内采用 **CIE 1931 $L^*$ 视觉明度公式**计算（保证硬件两路占空比之和严格 `≤ 4095`，且在 $L^*=8$ 处数值与一阶导数均连续）：

```text
L*        = 100 * B                         // B ∈ (0, 1]，B = 0 时两路输出 0
Y         = (L* <= 8) ? (L* / 903.2963) : ((L* + 16) / 116)^3
eff_total = 2 + (4002 - 2) * Y
eff_cool  = clamp(round(eff_total * T), 1, eff_total - 1)   // 纯端 T=0/1 时另一路彻底置 0
eff_warm  = eff_total - eff_cool

hw_warm   = (eff_warm == 0) ? 0 : (58 + eff_warm)
hw_cool   = (eff_cool == 0) ? 0 : (35 + eff_cool)
```

</details>

<details>
<summary><strong>2. 为什么不用 LEDC 硬件 Fade 而采用主循环 60Hz 插值渐变？</strong></summary>

* `ledc_set_fade_with_time()` 内部使用整数 `scale` 表示每周期占空比变化步长（最小为 1），在 19.5kHz / 12-bit 下满量程最快约 210ms，无法原生表达 1500ms / 2000ms 的秒级柔和渐变；同时 IDF 4.4 缺少 `ledc_fade_stop()`，硬件渐变进行中调用 `ledc_set_duty()` 会返回 `ESP_ERR_INVALID_STATE`。
* 改为 `LightEngine::update()` 每 16ms（~60Hz）在有效占空比空间线性插值并写入 LEDC：
  * 任何时刻都能从**当前实际输出**无缝接管新目标，旋钮始终跟手无跳变；
  * 淡入首帧双路同步跨过死区，淡出末帧双路同步熄灭，过渡全程无偏色；
  * 19.5kHz PWM 波形依然完全由 LEDC 硬件外设独立维持，不受 CPU 调度影响。

</details>

<details>
<summary><strong>3. ESP-NOW 稳定性与离线 WiFi 共存机制</strong></summary>

* **彻底关闭主板 Modem Sleep**：在初始化、退出 AP 配网以及每次 `WL_CONNECTED` 握手完成后强制 `WiFi.setSleep(false)` + `esp_wifi_set_ps(WIFI_PS_NONE)`，杜绝路由器连接后自动恢复省电导致的 100~300ms 间歇吞包。
* **有凭证但无网时照常使用无线旋钮**：主板关闭底层 `WiFi.setAutoReconnect(false)`，改为单次限时 10s 连网（明确无热点/鉴权失败 3s 提前收手）→ 停止扫频并异步校验锁定到固定信道（断网锁回路由器原信道，从未连过锁信道 1）→ 30s / 60s / 180s 阶梯退避探网，且旋钮 15s 内有操作自动延后探网。
* **可靠传输与去重**：控制器注册 `esp_now_register_send_cb()`，所有指令按单包在途队列顺序发送（不撞包）；失败按相同 `seq` 退避 18ms 最多重传 3 次，主板 1000ms 窗口内对重复 `seq` 去重，既不吞键也绝不二次翻转；主板命令队列扩至 32 槽，可承受短时阻塞不丢步。

</details>

<details>
<summary><strong>4. 常见问题排查</strong></summary>

| 现象 | 排查与调整 |
|---|---|
| 1% 亮度不亮、闪烁或偏亮 | 微调 `src/config.h` 的 `DUTY_MIN_WARM` / `DUTY_MIN_COOL`（不亮/闪调大，偏亮调小） |
| 旋转方向相反 | 将对应端 `config.h` 的 `ENC_DIR` 改为 `-1` |
| 转两格才动一档 | 将对应端 `config.h` 的 `ENC_TICKS_PER_DETENT` 改为 `2` |
| 无线控制器配不上台灯 | 检查台灯串口是否打印 `[NOW] 就绪`、是否已绑定旧控制器（需主板长按 10s 恢复出厂）、两板距离拉开 >20cm |
| 满亮度时灯闪烁/重启 | 更换支持 20V 且输出功率 ≥ 30W 的 PD 充电头 |

</details>
