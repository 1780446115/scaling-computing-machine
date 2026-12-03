/*
 * cfg.h — 限额与运行参数（NVS 持久化 + BLE 配置服务 0xFFF0/0xFFF1）
 *
 * 三件事：
 *   1) 会话计数：每场（去抖窗口内）计 1，存 NVS，重启不丢
 *   2) 上限：默认 30，达到后停止改写（仍可透传），刷固件/擦 flash 才会归零
 *   3) 运行参数：金额(fee, 分) / 用量(usage, 0.01L) 可在运行时改，不用重编
 *
 * 配置协议（纯文本，nRF Connect 直接写）：
 *   读：返回 "count=7 limit=30 fee=1 usage=18"
 *   写：GET | RESET | LIMIT=30 | FEE=1 | USAGE=18
 */
#ifndef RELAY_CFG_H
#define RELAY_CFG_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_gatts_api.h"

#define CFG_APP_ID 2

/* 计数时机：
 *   0（默认）= 真的改写了一帧才计（需要规则表已填）
 *   1         = 每次 App 连上就计 —— 规则表还空时也能测限额
 */
#ifndef CFG_COUNT_ON_CONNECT
#define CFG_COUNT_ON_CONNECT 0
#endif

/* 去抖窗口（毫秒）：同一场多次改写只计一次 */
#ifndef CFG_DEBOUNCE_MS
#define CFG_DEBOUNCE_MS 120000
#endif

void     cfg_init(void);        /* NVS 加载参数（在 nvs_flash_init 之后调） */
void     cfg_start(void);       /* 注册配置 GATTS app（在 bluedroid_enable 之后调） */

/* relay 的 gatts_cb 开头调它：属于 0xFFF0 的事件返回 true 并已处理，relay 直接 return */
bool     cfg_event(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if,
                   esp_ble_gatts_cb_param_t *param);

bool     cfg_can_patch(void);   /* count < limit 才允许改写 */
uint32_t cfg_count(void);
uint32_t cfg_limit(void);
uint32_t cfg_fee(void);
uint32_t cfg_usage(void);

/* 改写成功后调一次；内部去抖，防止同一场重复计数 */
void     cfg_session_tick(void);
void     cfg_reset_count(void);

#endif /* RELAY_CFG_H */
