#pragma once
#include <stdint.h>

// ============================================================================
// espnow_link —— 控制器侧的 ESP-NOW 链路
//
// 状态机：
//   SCANNING：在 1~13 信道轮询广播配对请求（每信道驻留 200ms，优先从上次信道开始）
//   PAIRED  ：固定到台灯上报的信道，单播发送增量命令（带 MAC 回调确认与同 seq 重传）+ 定期 PING
//
// 断链自愈：
//   连续指令重传均失败或 PING 连续 2 次无应答 -> 回到 SCANNING（优先试旧信道），
//   但保留已配对的 MAC，因此只会认回原来那台台灯，不会误配到邻居家的灯。
// ============================================================================

void    espnow_init();
void    espnow_poll();                                  // 主循环调用
bool    espnow_paired();
bool    espnow_busy();                                  // 仍有待发/重传中的指令（休眠前检查）
bool    espnow_send_command(uint8_t cmd, int8_t delta);
void    espnow_clear_pairing();                         // 清除 NVS 并回到扫描
void    espnow_prepare_sleep();                         // 轻睡前关闭 ESP-NOW 与 WiFi 射频（压低休眠电流）
void    espnow_on_wakeup();                             // light sleep 唤醒后延迟按需拉起射频（不阻塞首下采样）
void    espnow_resume();                                // 拉起 WiFi 并重建 ESP-NOW 链路（保留待发队列）
uint8_t espnow_channel();
