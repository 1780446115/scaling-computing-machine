/* relay.c —— ESP32-WROOM-32 BLE 双角色中转/测试夹具
 * GATTS: 模拟外设(0xFFE0/0xFFE1)  GATTC: 连接真实设备  双向桥 + 串口帧行
 * 仅用于自有设备、自有账号的协议一致性测试。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "nvs_flash.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"   /* esp_bt_dev_get_address (IDF v5.x) */
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_gattc_api.h"
#include "esp_gatt_common_api.h"

#include "patch.h"
#include "cfg.h"          /* 限额计数 + 运行时金额/用量（0xFFF0 配置服务） */

#define TAG "relay"

/* ---------------- 可配置常量 ---------------- */

/* 扫描响应中的设备编号字符串（Complete Local Name）—— 目标设备编号 */
#define RELAY_LOCAL_NAME     "003-003112"

/* 目标匹配方式：三者任一命中即连 */
#define RELAY_MATCH_BY_ADDR  1
#define RELAY_MATCH_BY_MFG   1
#define RELAY_MATCH_BY_NAME  1
static const uint8_t s_target_bda[6] = { 0x00, 0x0E, 0x0B, 0x0E, 0x80, 0x21 };
static const uint8_t s_target_mfg_cid[2] = { 0x48, 0x4D }; /* Manufacturer 公司 ID */
#define RELAY_TARGET_NAME    "003-003112"

/* 广播里的 Manufacturer 载荷 MAC 用哪个：
 *   1 = 用 s_target_bda（默认）。App 的设备列表按载荷 MAC/名字匹配，
 *       载荷必须等于目标设备 MAC，否则列表里不出现。
 *   0 = 用本机实际 BD_ADDR（仅在做自洽性对照时用）。 */
#ifndef RELAY_ADV_MAC_FROM_TARGET
#define RELAY_ADV_MAC_FROM_TARGET 1
#endif

/* 编译期把 BT 接口 MAC 设为指定值（须在 esp_bt_controller_init 之前） */
#ifndef RELAY_SET_MAC
#define RELAY_SET_MAC 0
#endif
#if RELAY_SET_MAC
static const uint8_t s_mac_override[6] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
#endif

/* 桥参数 */
#define FRAME_MAX      512
#define QUEUE_DEPTH    12          /* 8~16 */
#define READY_WAIT_MS  30000       /* 对侧未就绪最多等 30s */
#define HEX_DUMP_MAX   64          /* 串口 HEX 超 64 字节截断，len 写真值 */

#define APP_ID_GATTS   0
#define APP_ID_GATTC   1
#define INVALID_CONN   0xFFFF

/* ---------------- 状态 ---------------- */

/* GATTS 侧（对 App） */
static esp_gatt_if_t s_gatts_if = ESP_GATT_IF_NONE;
static uint16_t s_svc_handle;
static uint16_t s_char_handle;      /* 0xFFE1 值句柄 */
static uint16_t s_cccd_handle;      /* 0x2902 句柄 */
static uint16_t s_app_conn = INVALID_CONN;
static uint16_t s_app_mtu = 23;
static bool     s_notify_on;        /* App 写 CCCD=01 00 后置位 */
static bool     s_scan_rsp_ready;   /* 扫描响应配置完成后才开广播 */
/* FFE1 值：Read 返回目标设备 MAC（与真机行为一致：nRF 读回 6B MAC） */
static uint8_t  s_char_value[6] = { 0x00, 0x0E, 0x0B, 0x0E, 0x80, 0x21 };
static uint8_t  s_cccd_value[2] = { 0x00, 0x00 };

/* GATTC 侧（对真实设备） */
static esp_gatt_if_t s_gattc_if = ESP_GATT_IF_NONE;
static uint16_t s_peer_conn = INVALID_CONN;
static uint8_t  s_peer_bda[6];
static uint16_t s_peer_mtu = 23;
static bool     s_peer_opening;     /* 正在 open，避免重复发起 */
static bool     s_peer_ready;       /* CCCD 写成功后置位 */
static uint16_t s_peer_svc_start, s_peer_svc_end;
static bool     s_peer_svc_found;
static uint16_t s_peer_char_handle; /* 对端 0xFFE1 句柄 */
static uint16_t s_peer_cccd_handle;
static TickType_t s_peer_retry_after; /* 异常断开后的退避，防扫描-连接死循环 */

static QueueHandle_t s_frame_q;

/* 桥帧消息 */
typedef struct {
    uint8_t  dir;                   /* 0=App→设备 1=设备→App */
    uint16_t len;
    uint8_t  data[FRAME_MAX];
} frame_msg_t;

/* ---------------- 工具 ---------------- */

/* UUID 比对：同时支持 16-bit 与 128-bit（蓝牙基础 UUID 内嵌 16-bit）两种形态 */
static bool uuid_is(const esp_bt_uuid_t *u, uint16_t want)
{
    if (u->len == ESP_UUID_LEN_16)
        return u->uuid.uuid16 == want;
    if (u->len == ESP_UUID_LEN_128) {
        /* 基础 UUID 0000xxxx-0000-1000-8000-00805F9B34FB 的小端字节序 */
        static const uint8_t base[16] = {
            0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80,
            0x00, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
        };
        uint8_t tmp[16];
        memcpy(tmp, base, 16);
        tmp[12] = (uint8_t)(want & 0xFF);
        tmp[13] = (uint8_t)(want >> 8);
        return memcmp(u->uuid.uuid128, tmp, 16) == 0;
    }
    return false;
}

/* 串口帧行：#RAW/#PKT <dir> <len> <HEX大写无空格>，超 64 字节截断但 len 写真值。
 * 用 printf 保证行首即 '#'，便于离线脚本逐行解析。 */
static void log_frame(const char *kind, uint8_t dir, uint16_t len, const uint8_t *d)
{
    char hex[HEX_DUMP_MAX * 2 + 1];
    uint16_t n = (len > HEX_DUMP_MAX) ? HEX_DUMP_MAX : len;
    for (uint16_t i = 0; i < n; i++)
        sprintf(hex + 2 * i, "%02X", d[i]);
    hex[2 * n] = '\0';
    printf("#%s %u %u %s\n", kind, (unsigned)dir, (unsigned)len, hex);
    fflush(stdout);
}

/* 入队（回调上下文，不阻塞）；队满丢弃并打 WARN */
static void enqueue_frame(uint8_t dir, const uint8_t *data, uint16_t len)
{
    if (len == 0) return;
    if (len > FRAME_MAX) {
        ESP_LOGW(TAG, "帧长 %u 超上限 %d，丢弃 dir=%u", (unsigned)len, FRAME_MAX, (unsigned)dir);
        return;
    }
    frame_msg_t *m = malloc(sizeof(frame_msg_t));
    if (m == NULL) {
        ESP_LOGW(TAG, "帧分配失败，丢弃 dir=%u", (unsigned)dir);
        return;
    }
    m->dir = dir;
    m->len = len;
    memcpy(m->data, data, len);
    if (xQueueSend(s_frame_q, &m, 0) != pdTRUE) {
        ESP_LOGW(TAG, "队列满，丢弃 dir=%u len=%u", (unsigned)dir, (unsigned)len);
        free(m);
    }
}

/* ---------------- 广播 / 扫描 ---------------- */

#ifndef RELAY_ADV_GATE_PEER
#define RELAY_ADV_GATE_PEER 1   /* 1 = 表链路就绪前不对 App 露脸 */
#endif

static bool s_adv_on;   /* 广播是否在跑，供看门狗判定 */

static void start_adv(void)
{
    if (s_app_conn != INVALID_CONN) return; /* 有连接不广播 */
#if RELAY_ADV_GATE_PEER
    /* 表链路未就绪就不广播。否则 App 会先连上来，写入落到桩上，
     * 桩回的样本校验不过 → App 判「当前设备可能存在异常」。 */
    if (!s_peer_ready) return;
#endif
    esp_err_t ret = esp_ble_gap_start_advertising(&(esp_ble_adv_params_t){
        .adv_int_min = 0x20, .adv_int_max = 0x40,
        .adv_type = ADV_TYPE_IND,
        .own_addr_type = BLE_ADDR_TYPE_PUBLIC, /* 与实际使用的公共地址一致 */
        .channel_map = ADV_CHNL_ALL,
        .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
    });
    if (ret != ESP_OK)
        ESP_LOGW(TAG, "start adv failed: %s", esp_err_to_name(ret));
}

static void start_scan(void)
{
    if (s_peer_conn != INVALID_CONN || s_peer_opening) return;
    /* 扫描可能还处于 active（BTM 会报 already active 并拒掉 start），先停一次 */
    esp_ble_gap_stop_scanning();
    esp_err_t ret = esp_ble_gap_start_scanning(0); /* 持续扫描，连上即停 */
    if (ret != ESP_OK)
        ESP_LOGW(TAG, "start scan failed: %s", esp_err_to_name(ret));
}

/* 按字节构造主广播包，精确 25 字节：
 * 02 01 06 | 09 FF 48 4D <6B MAC> | 0B 16 00 B0 <8B 0> */
static void config_adv_raw(void)
{
    uint8_t raw[25];
    size_t i = 0;
    raw[i++] = 0x02; raw[i++] = 0x01; raw[i++] = 0x06;          /* Flags */
    raw[i++] = 0x09; raw[i++] = 0xFF;                            /* len=9, Manufacturer */
    raw[i++] = s_target_mfg_cid[0]; raw[i++] = s_target_mfg_cid[1];
#if RELAY_ADV_MAC_FROM_TARGET
    memcpy(&raw[i], s_target_bda, 6);              /* 载荷 MAC = 目标 MAC */
#else
    const uint8_t *mac = esp_bt_dev_get_address();
    if (mac != NULL) {
        memcpy(&raw[i], mac, 6);
    } else {
        ESP_LOGW(TAG, "esp_bt_dev_get_address 返回 NULL，MAC 字段填 0");
        memset(&raw[i], 0, 6);
    }
#endif
    i += 6;
    raw[i++] = 0x0B; raw[i++] = 0x16;                            /* len=11, ServiceData */
    raw[i++] = 0x00; raw[i++] = 0xB0;                            /* UUID 0xB000 小端 */
    memset(&raw[i], 0, 8);
    i += 8;
    esp_err_t ret = esp_ble_gap_config_adv_data_raw(raw, (uint32_t)i); /* i == 25 */
    if (ret != ESP_OK)
        ESP_LOGW(TAG, "config adv raw failed: %s", esp_err_to_name(ret));
}

/* 扫描响应：Complete Local Name (0x09) = 设备编号字符串 */
static void config_scan_rsp_raw(void)
{
    const char *name = RELAY_LOCAL_NAME;
    size_t n = strlen(name);
    uint8_t raw[31];
    raw[0] = (uint8_t)(n + 1);
    raw[1] = 0x09;
    memcpy(&raw[2], name, n);
    esp_err_t ret = esp_ble_gap_config_scan_rsp_data_raw(raw, (uint32_t)(n + 2));
    if (ret != ESP_OK)
        ESP_LOGW(TAG, "config scan rsp failed: %s", esp_err_to_name(ret));
}

/* 解析一段 AD 结构：
 *   Manufacturer：公司 ID + 6B MAC 都要命中（只比公司 ID 会把自己也认成目标）
 *   名字：0x08/0x09
 * 注意目标名字在扫描响应里、不在主包里，所以 adv 与 rsp 两段都要看。 */
static bool ad_block_match(const uint8_t *buf, uint8_t len)
{
    uint16_t i = 0;
    while (buf != NULL && i + 1 < len) {
        uint8_t l = buf[i];
        if (l == 0) break;
        if ((uint16_t)i + 1 + l > len) break;              /* 越界防护 */
        uint8_t type = buf[i + 1];
        const uint8_t *p = &buf[i + 2];
        uint8_t plen = (uint8_t)(l - 1);
#if RELAY_MATCH_BY_MFG
        if (type == 0xFF && plen >= 8 &&
            p[0] == s_target_mfg_cid[0] && p[1] == s_target_mfg_cid[1]) {
            if (memcmp(p + 2, s_target_bda, 6) == 0) return true;
            uint8_t rev[6];
            for (int k = 0; k < 6; k++) rev[k] = s_target_bda[5 - k];
            if (memcmp(p + 2, rev, 6) == 0) return true;
        }
#endif
#if RELAY_MATCH_BY_NAME
        if ((type == 0x08 || type == 0x09) && plen == strlen(RELAY_TARGET_NAME) &&
            memcmp(p, RELAY_TARGET_NAME, plen) == 0)
            return true;
#endif
        i = (uint16_t)(i + l + 1);
    }
    return false;
}

static bool adv_content_match(const uint8_t *adv, uint8_t adv_len,
                              const uint8_t *rsp, uint8_t rsp_len)
{
    return ad_block_match(adv, adv_len) || ad_block_match(rsp, rsp_len);
}

/* 扫描命中后先停扫，等 STOP_COMPLETE 再发起连接
 * —— esp_ble_gap_stop_scanning() 是异步的，紧接着 open 时扫描可能还在跑，
 *    控制器会丢掉 CONNECT_IND，表现就是等 30 秒后报 133。
 */
static bool    s_peer_pending;
static uint8_t s_pending_bda[6];
static uint8_t s_pending_bda_type = BLE_ADDR_TYPE_PUBLIC; /* 取自 scan_rst.ble_addr_type，不写死 */
static uint8_t s_peer_bda_type    = BLE_ADDR_TYPE_PUBLIC;

/* ---------------- GAP 回调 ---------------- */

static void gap_cb(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT:
        config_scan_rsp_raw();
        break;
    case ESP_GAP_BLE_SCAN_RSP_DATA_RAW_SET_COMPLETE_EVT:
        s_scan_rsp_ready = true;
        start_adv();
        break;
    case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
        if (param->adv_start_cmpl.status != ESP_BT_STATUS_SUCCESS) {
            ESP_LOGW(TAG, "adv start status %d", param->adv_start_cmpl.status);
        } else {
            s_adv_on = true;
            ESP_LOGI(TAG, "adv started");
        }
        break;
    case ESP_GAP_BLE_SCAN_PARAM_SET_COMPLETE_EVT:
        start_scan();
        break;
    case ESP_GAP_BLE_SCAN_START_COMPLETE_EVT:
        if (param->scan_start_cmpl.status != ESP_BT_STATUS_SUCCESS)
            ESP_LOGW(TAG, "scan start status %d", param->scan_start_cmpl.status);
        else
            ESP_LOGI(TAG, "scan started");
        break;
    case ESP_GAP_BLE_SCAN_STOP_COMPLETE_EVT:
        /* 扫描真正停下来了，这才能安全地发 CONNECT_IND */
        if (s_peer_pending && s_peer_conn == INVALID_CONN) {
            s_peer_pending = false;
            memcpy(s_peer_bda, s_pending_bda, 6);
            s_peer_opening = true;
            s_peer_bda_type = s_pending_bda_type;
            ESP_LOGI(TAG, "scan stopped, opening %02X:%02X:%02X:%02X:%02X:%02X at=%u",
                     s_peer_bda[0], s_peer_bda[1], s_peer_bda[2],
                     s_peer_bda[3], s_peer_bda[4], s_peer_bda[5],
                     (unsigned)s_peer_bda_type);
            esp_err_t cret = esp_ble_gattc_open(s_gattc_if, s_peer_bda, s_peer_bda_type, true);
            if (cret != ESP_OK)
                ESP_LOGW(TAG, "gattc_open ret=%s", esp_err_to_name(cret));
        }
        break;
    case ESP_GAP_BLE_SCAN_RESULT_EVT:
        if (param->scan_rst.search_evt != ESP_GAP_SEARCH_INQ_RES_EVT) break;
        if (s_peer_conn != INVALID_CONN || s_peer_opening) break;
        if (xTaskGetTickCount() < s_peer_retry_after) break; /* 退避期内忽略 */
        bool hit = false;
        const uint8_t *own = esp_bt_dev_get_address();
        if (own != NULL && memcmp(param->scan_rst.bda, own, 6) == 0)
            break;                                        /* 跳过自己的广播，防自连 */
#if RELAY_MATCH_BY_ADDR
        if (memcmp(param->scan_rst.bda, s_target_bda, 6) == 0) hit = true;
#endif
        if (!hit) {
            /* ble_adv = adv 段 + scan_rsp 段 连续存放 */
            const uint8_t *adv = param->scan_rst.ble_adv;
            const uint8_t *rsp = (adv != NULL) ? adv + param->scan_rst.adv_data_len : NULL;
            hit = adv_content_match(adv, param->scan_rst.adv_data_len,
                                    rsp, param->scan_rst.scan_rsp_len);
        }
        if (!hit) break;
        esp_ble_gap_stop_scanning();
        memcpy(s_pending_bda, param->scan_rst.bda, 6);
        s_pending_bda_type = param->scan_rst.ble_addr_type;   /* 0=public 1=random */
        s_peer_pending = true;
        ESP_LOGI(TAG, "target found %02X:%02X:%02X:%02X:%02X:%02X rssi=%d evt=0x%02X at=%u, stop scan then open",
                 s_pending_bda[0], s_pending_bda[1], s_pending_bda[2],
                 s_pending_bda[3], s_pending_bda[4], s_pending_bda[5],
                 (int)param->scan_rst.rssi, (unsigned)param->scan_rst.ble_evt_type,
                 (unsigned)s_pending_bda_type);
        break;
    default:
        break;
    }
}

/* ---------------- GATTS：对外模拟外设 ---------------- */

static void gatts_cb(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if,
                     esp_ble_gatts_cb_param_t *param)
{
    /* 配置服务 0xFFF0 的事件在这里分流；Bluedroid 回调全局唯一，不能注册第二个 */
    if (cfg_event(event, gatts_if, param))
        return;

    switch (event) {
    case ESP_GATTS_REG_EVT:
        s_gatts_if = gatts_if;
        esp_ble_gap_set_device_name(RELAY_LOCAL_NAME);
        config_adv_raw();
        /* 顺序：create_service → add_char → add_char_descr → start_service */
        esp_ble_gatts_create_service(gatts_if, &(esp_gatt_srvc_id_t){
            .id = { .uuid = { .len = ESP_UUID_LEN_16, .uuid.uuid16 = 0xFFE0 },
                    .inst_id = 0 },
            .is_primary = true,
        }, 8);
        break;

    case ESP_GATTS_CREATE_EVT:
        if (param->create.status != ESP_GATT_OK) {
            ESP_LOGW(TAG, "create service failed %d", param->create.status);
            break;
        }
        s_svc_handle = param->create.service_handle;
        esp_ble_gatts_add_char(s_svc_handle,
            &(esp_bt_uuid_t){ .len = ESP_UUID_LEN_16, .uuid.uuid16 = 0xFFE1 },
            ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
            ESP_GATT_CHAR_PROP_BIT_READ | ESP_GATT_CHAR_PROP_BIT_WRITE_NR |
            ESP_GATT_CHAR_PROP_BIT_NOTIFY, /* 0x16 */
            /* attr_max_len 必须给足：App 写入帧最长 20B；写 6 会被协议栈直接拒掉 */
            &(esp_attr_value_t){ .attr_max_len = 512, .attr_len = 6,
                                 .attr_value = s_char_value },
            &(esp_attr_control_t){ .auto_rsp = ESP_GATT_AUTO_RSP });
        break;

    case ESP_GATTS_ADD_CHAR_EVT:
        if (param->add_char.status != ESP_GATT_OK) {
            ESP_LOGW(TAG, "add char failed %d", param->add_char.status);
            break;
        }
        s_char_handle = param->add_char.attr_handle;
        esp_ble_gatts_add_char_descr(s_svc_handle,
            &(esp_bt_uuid_t){ .len = ESP_UUID_LEN_16, .uuid.uuid16 = 0x2902 },
            ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
            &(esp_attr_value_t){ .attr_max_len = 2, .attr_len = 2,
                                 .attr_value = s_cccd_value },
            &(esp_attr_control_t){ .auto_rsp = ESP_GATT_AUTO_RSP });
        break;

    case ESP_GATTS_ADD_CHAR_DESCR_EVT:
        if (param->add_char_descr.status != ESP_GATT_OK) {
            ESP_LOGW(TAG, "add cccd failed %d", param->add_char_descr.status);
            break;
        }
        s_cccd_handle = param->add_char_descr.attr_handle;
        esp_ble_gatts_start_service(s_svc_handle);
        break;

    case ESP_GATTS_START_EVT:
        ESP_LOGI(TAG, "service 0xFFE0 started, char 0x%04X cccd 0x%04X",
                 s_char_handle, s_cccd_handle);
        if (s_scan_rsp_ready) start_adv();
        break;

    case ESP_GATTS_CONNECT_EVT:
        /* 实测：本机主动连表时，Bluedroid 会同时向 GATTS 回调投一份 connect，
         * remote_bda 就是 s_peer_bda。不拦的话 s_app_conn 被表顶掉，
         * start_adv() 里「有连接就不广播」永远成立 → 板子从 App 列表消失。 */
        if ((s_peer_conn != INVALID_CONN || s_peer_opening) &&
            memcmp(param->connect.remote_bda, s_peer_bda, 6) == 0) {
            ESP_LOGW(TAG, "gatts connect from peer(meter) bda, ignored");
            break;
        }
        if (s_app_conn != INVALID_CONN) {
            /* 第二个连接直接拒绝并断开 */
            ESP_LOGW(TAG, "second app conn %u rejected", param->connect.conn_id);
            esp_ble_gatts_close(gatts_if, param->connect.conn_id);
            break;
        }
        s_app_conn = param->connect.conn_id;
        s_app_mtu = 23;
        s_notify_on = false;
        esp_ble_gap_stop_advertising(); /* 有连接时停止广播 */
        s_adv_on = false;
        ESP_LOGI(TAG, "app connected conn=%u  count=%lu/%lu", param->connect.conn_id,
                 (unsigned long)cfg_count(), (unsigned long)cfg_limit());
#if CFG_COUNT_ON_CONNECT
        /* 每次连接计 1 场：规则表还没填也能测限额（cfg.h 里改宏） */
        cfg_session_tick();
#endif
        break;

    case ESP_GATTS_MTU_EVT:
        s_app_mtu = param->mtu.mtu;
        ESP_LOGI(TAG, "app mtu %u", (unsigned)s_app_mtu);
        break;

    case ESP_GATTS_WRITE_EVT:
        if (param->write.is_prep) break; /* 不支持长写 */
        if (param->write.handle == s_cccd_handle && param->write.len >= 2) {
            /* CCCD=01 00 视为开启通知（AUTO 模式协议栈已自动应答/存值） */
            s_notify_on = (param->write.value[0] == 0x01 && param->write.value[1] == 0x00);
            ESP_LOGI(TAG, "app notify %s", s_notify_on ? "on" : "off");
        } else if (param->write.handle == s_char_handle) {
            ESP_LOGI(TAG, "app write h=0x%04X len=%u",
                     param->write.handle, (unsigned)param->write.len);
            /* 完整 hex 落日志：#RAW 0 <len> <HEX>，事后能直接喂校准脚本 */
            {
                char hx[3 * 64 + 1];
                uint16_t n = param->write.len > 64 ? 64 : param->write.len;
                for (uint16_t i = 0; i < n; i++)
                    snprintf(hx + 3 * (int)i, 4, "%02X ", param->write.value[i]);
                hx[3 * (int)n] = '\0';
                ESP_LOGI(TAG, "#RAW 0 %u %s", (unsigned)param->write.len, hx);
            }
/* ---- 无表桩：按命令回真实样本帧（虚拟水表 v0）----
 * 55 族：开闸/关闸/兜底三档，取自 160118 实测
 * A5 族：App 在我们应答不被接受后发的查询，逐次换变体试
 * 关掉：把下面的 1 改成 0 重编
 */
#ifndef STUB_ENABLE
#define STUB_ENABLE 1
#endif
#if STUB_ENABLE
            /* 三种情况都不许桩插话：正在连表、上电 30s 内、表已就绪 */
            if (s_peer_conn == INVALID_CONN && !s_peer_opening &&
                xTaskGetTickCount() > pdMS_TO_TICKS(30000) && param->write.len >= 1) {
                static uint8_t s_stub_step;
                static uint8_t s_aa_step;
                const uint8_t *rsp = NULL;
                uint16_t rlen = 0;
                uint8_t head = param->write.value[0];

                if (head == 0x55) {
                    /* 开闸应答：55 00 01 1E 00 F5 ...（20B，场1 实测原样） */
                    static const uint8_t RSP_OPEN[20] = {
                        0x55, 0x00, 0x01, 0x1E, 0x00, 0xF5, 0x02, 0x02, 0x01, 0x01,
                        0x06, 0x39, 0x32, 0x00, 0x00, 0x00, 0x15, 0x5B, 0x00, 0x01
                    };
                    static const uint8_t RSP_CLOSE[7] = {
                        0x55, 0x00, 0x01, 0x03, 0x00, 0xF1, 0xF3
                    };
                    static const uint8_t RSP_END[7] = {
                        0x55, 0x00, 0x01, 0x03, 0x05, 0xF1, 0xF6
                    };
                    uint8_t cmd = param->write.len >= 5 ? param->write.value[3] : 0xFF;
                    uint8_t arg = param->write.len >= 5 ? param->write.value[4] : 0xFF;
                    if (cmd == 0x03 && arg == 0xF5) {      /* 开闸 */
                        rsp = RSP_OPEN;  rlen = sizeof(RSP_OPEN);
                        ESP_LOGI(TAG, "STUB OPEN");
                    } else if (cmd == 0x05) {              /* 关闸 */
                        rsp = RSP_CLOSE; rlen = sizeof(RSP_CLOSE);
                        ESP_LOGI(TAG, "STUB CLOSE");
                    } else {
                        rsp = RSP_END;   rlen = sizeof(RSP_END);
                    }
                } else if (head == 0xA5) {
                    /* A5 族：每次换一个变体，看哪一个能让 App 停止轮询 */
                    static const uint8_t V0[6] = {
                        0x00, 0x0E, 0x0B, 0x0E, 0x80, 0x21          /* Read FFE1 的 MAC */
                    };
                    static const uint8_t V1[20] = {
                        0x55, 0x00, 0x01, 0x19, 0x00, 0xF0, 0x04, 0xB7, 0xEC, 0x01,
                        0xDC, 0x35, 0x3D, 0xA6, 0xC3, 0x04, 0xB7, 0xEC, 0x32, 0xD8
                    };
                    static const uint8_t V2[20] = {
                        0x55, 0x00, 0x01, 0x14, 0x02, 0xF0, 0x04, 0xB7, 0xEC, 0x00,
                        0x00, 0x26, 0x36, 0xDB, 0xCA, 0x00, 0x00, 0x00, 0x00, 0x00
                    };
                    static const uint8_t V3[7] = {
                        0x55, 0x00, 0x01, 0x03, 0x05, 0xF1, 0xF6
                    };
                    uint8_t sel = (uint8_t)(s_stub_step & 3);
                    s_stub_step++;
                    switch (sel) {
                    case 0: rsp = V0; rlen = sizeof(V0); break;
                    case 1: rsp = V1; rlen = sizeof(V1); break;
                    case 2: rsp = V2; rlen = sizeof(V2); break;
                    default: rsp = V3; rlen = sizeof(V3); break;
                    }
                    ESP_LOGI(TAG, "STUB A5 variant=%u", (unsigned)sel);
                } else if (head == 0xAA) {
                    /* AA = 0x55 的位取反，App 发它像是一次极性/唤醒探测
                     * 四档全试：回显 / 0x55 / MAC / 结束帧
                     */
                    static const uint8_t A0[1] = { 0xAA };
                    static const uint8_t A1[1] = { 0x55 };
                    static const uint8_t A2[6] = { 0x00, 0x0E, 0x0B, 0x0E, 0x80, 0x21 };
                    static const uint8_t A3[7] = { 0x55, 0x00, 0x01, 0x03, 0x05, 0xF1, 0xF6 };
                    uint8_t asel = (uint8_t)(s_aa_step & 3);
                    s_aa_step++;
                    switch (asel) {
                    case 0: rsp = A0; rlen = sizeof(A0); break;
                    case 1: rsp = A1; rlen = sizeof(A1); break;
                    case 2: rsp = A2; rlen = sizeof(A2); break;
                    default: rsp = A3; rlen = sizeof(A3); break;
                    }
                    ESP_LOGI(TAG, "STUB AA variant=%u", (unsigned)asel);
                }

                if (rsp != NULL && rlen > 0) {
                    esp_err_t r = esp_ble_gatts_send_indicate(
                        s_gatts_if, param->write.conn_id, param->write.handle,
                        rlen, (uint8_t *)rsp, false);
                    ESP_LOGI(TAG, "STUB rsp=%uB ret=%s",
                             (unsigned)rlen, esp_err_to_name(r));
                }
            }
#endif
            if (s_peer_conn != INVALID_CONN)
                enqueue_frame(0, param->write.value, param->write.len);
        }
        break;

    case ESP_GATTS_DISCONNECT_EVT:
        /* 对称防护：表的断开也会被投到这里，不能让它清掉 App 的连接状态 */
        if (memcmp(param->disconnect.remote_bda, s_peer_bda, 6) == 0) {
            ESP_LOGW(TAG, "gatts disconnect from peer(meter) bda, ignored");
            break;
        }
        ESP_LOGI(TAG, "app disconnected, resume adv");
        s_app_conn = INVALID_CONN;
        s_notify_on = false;
        s_app_mtu = 23;
        start_adv(); /* 断开后恢复广播 */
        break;

    default:
        break;
    }
}

/* ---------------- GATTC：连接真实设备 ---------------- */

/* 找到对端 0xFFE1 后：写 CCCD 订阅，写成功才算链路就绪 */
static void peer_subscribe(void)
{
    esp_gattc_descr_elem_t descr[4];
    uint16_t count = 4; /* 传入数组容量 */
    esp_err_t ret = esp_ble_gattc_get_descr_by_char_handle(
        s_gattc_if, s_peer_conn, s_peer_char_handle,
        (esp_bt_uuid_t){ .len = ESP_UUID_LEN_16, .uuid.uuid16 = 0x2902 },
        descr, &count);
    if (ret == ESP_GATT_OK && count > 0) {
        s_peer_cccd_handle = descr[0].handle;
        uint8_t en[2] = { 0x01, 0x00 };
        esp_ble_gattc_write_char_descr(s_gattc_if, s_peer_conn, s_peer_cccd_handle,
                                       sizeof(en), en, ESP_GATT_WRITE_TYPE_RSP,
                                       ESP_GATT_AUTH_REQ_NONE);
    } else {
        /* 对端无 CCCD：直接注册通知并放行，打 WARN 供分析 */
        ESP_LOGW(TAG, "peer cccd not found (ret=%s), register notify directly",
                 esp_err_to_name(ret));
        esp_ble_gattc_register_for_notify(s_gattc_if, s_peer_bda, s_peer_char_handle);
        s_peer_ready = true;
    }
}

static void gattc_cb(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                     esp_ble_gattc_cb_param_t *param)
{
    switch (event) {
    case ESP_GATTC_REG_EVT:
        s_gattc_if = gattc_if;
        esp_ble_gap_set_scan_params(&(esp_ble_scan_params_t){
            .scan_type = BLE_SCAN_TYPE_PASSIVE,  /* 主动扫描会不断向表发 SCAN_REQ，
                                                  * 表的射频可能一直在回包，接不到 CONNECT_IND */
            .own_addr_type = BLE_ADDR_TYPE_PUBLIC, /* 与实际使用的公共地址一致 */
            .scan_filter_policy = BLE_SCAN_FILTER_ALLOW_ALL,
            .scan_interval = 0x50, .scan_window = 0x30,
            .scan_duplicate = BLE_SCAN_DUPLICATE_DISABLE,
        });
        break;

    case ESP_GATTC_OPEN_EVT:
        s_peer_opening = false;
        if (param->open.status != ESP_GATT_OK) {
            ESP_LOGW(TAG, "peer open failed %d, resume scan", param->open.status);
            s_peer_retry_after = xTaskGetTickCount() + pdMS_TO_TICKS(3000);
            start_scan();
            break;
        }
        s_peer_conn = param->open.conn_id;
        memcpy(s_peer_bda, param->open.remote_bda, 6);
        s_peer_svc_found = false;
        s_peer_ready = false;
        s_peer_mtu = 23;
        /* 不向表发 MTU 请求：App 那条链路实测就是 23（无 MTU 交换事件），
         * 只有 20B 净荷。我们若把对表链路抬到 40+，表会用 37B 单帧回传，
         * 而 App 侧收不下 → BT_GATT: invalid response/indicate pkt size: 37, PDU 23。
         * 保持 23，表就会像面对手机一样把长帧拆成 ≤20B 分片，行为与真机一致。 */
        ESP_LOGI(TAG, "peer connected conn=%u (mtu 23, mirror app link)", s_peer_conn);
        esp_ble_gattc_search_service(gattc_if, s_peer_conn, NULL); /* 枚举全部服务 */
        break;

    case ESP_GATTC_CFG_MTU_EVT:
        if (param->cfg_mtu.status == ESP_GATT_OK) {
            s_peer_mtu = param->cfg_mtu.mtu;
            ESP_LOGI(TAG, "peer mtu %u", (unsigned)s_peer_mtu);
        }
        break;

    case ESP_GATTC_SEARCH_RES_EVT:
        /* 16-bit 与 128-bit 两种形态都比对 */
        if (uuid_is(&param->search_res.srvc_id.uuid, 0xFFE0)) {
            s_peer_svc_found = true;
            s_peer_svc_start = param->search_res.start_handle;
            s_peer_svc_end = param->search_res.end_handle;
            ESP_LOGI(TAG, "peer svc 0xFFE0 [%04X-%04X]",
                     s_peer_svc_start, s_peer_svc_end);
        }
        break;

    case ESP_GATTC_SEARCH_CMPL_EVT: {
        if (param->search_cmpl.status != ESP_GATT_OK || !s_peer_svc_found) {
            ESP_LOGW(TAG, "peer svc 0xFFE0 not found, close & backoff");
            s_peer_retry_after = xTaskGetTickCount() + pdMS_TO_TICKS(10000);
            esp_ble_gattc_close(gattc_if, s_peer_conn);
            break;
        }
        esp_gattc_char_elem_t chars[16];
        uint16_t count = 16; /* 传入数组容量 */
        esp_err_t ret = esp_ble_gattc_get_all_char(gattc_if, s_peer_conn,
                                                   s_peer_svc_start, s_peer_svc_end,
                                                   chars, &count, 0);
        if (ret != ESP_GATT_OK) {
            ESP_LOGW(TAG, "get_all_char failed: %s", esp_err_to_name(ret));
            s_peer_retry_after = xTaskGetTickCount() + pdMS_TO_TICKS(10000);
            esp_ble_gattc_close(gattc_if, s_peer_conn);
            break;
        }
        bool found = false;
        for (uint16_t i = 0; i < count; i++) {
            if (uuid_is(&chars[i].uuid, 0xFFE1)) {
                s_peer_char_handle = chars[i].char_handle;
                found = true;
                break;
            }
        }
        if (!found) {
            ESP_LOGW(TAG, "peer char 0xFFE1 not found, close & backoff");
            s_peer_retry_after = xTaskGetTickCount() + pdMS_TO_TICKS(10000);
            esp_ble_gattc_close(gattc_if, s_peer_conn);
            break;
        }
        ESP_LOGI(TAG, "peer char 0xFFE1 handle 0x%04X", s_peer_char_handle);
        peer_subscribe();
        break;
    }

    case ESP_GATTC_WRITE_DESCR_EVT:
        if (param->write.status != ESP_GATT_OK) {
            ESP_LOGW(TAG, "peer cccd write failed %d", param->write.status);
            break;
        }
        if (param->write.handle == s_peer_cccd_handle) {
            /* CCCD 写成功 → 链路就绪 */
            esp_ble_gattc_register_for_notify(gattc_if, s_peer_bda, s_peer_char_handle);
            s_peer_ready = true;
            ESP_LOGI(TAG, "peer link ready (cccd subscribed)");
        }
        break;

    case ESP_GATTC_REG_FOR_NOTIFY_EVT:
        if (param->reg_for_notify.status != ESP_GATT_OK)
            ESP_LOGW(TAG, "register_for_notify failed %d", param->reg_for_notify.status);
        break;

    case ESP_GATTC_NOTIFY_EVT:
        /* 设备 → App 方向的完整 hex（中转抓包靠它，不靠手机 HCI） */
        {
            char hx[3 * 64 + 1];
            uint16_t n = param->notify.value_len > 64 ? 64 : param->notify.value_len;
            for (uint16_t i = 0; i < n; i++)
                snprintf(hx + 3 * (int)i, 4, "%02X ", param->notify.value[i]);
            hx[3 * (int)n] = '\0';
            ESP_LOGI(TAG, "#RAW 1 %u %s", (unsigned)param->notify.value_len, hx);
        }
        enqueue_frame(1, param->notify.value, param->notify.value_len);
        break;

    case ESP_GATTC_DISCONNECT_EVT:
        if (s_peer_conn == INVALID_CONN)
            ESP_LOGW(TAG, "open cancelled rsn=0x%x at=%u (never connected)",
                     param->disconnect.reason, (unsigned)s_peer_bda_type);
        ESP_LOGI(TAG, "peer disconnected, resume scan");
        s_peer_conn = INVALID_CONN;
        s_peer_ready = false;
        s_peer_opening = false;
        s_peer_mtu = 23;
        start_scan(); /* 断开后恢复扫描 */
        break;

    default:
        break;
    }
}

/* ---------------- 桥任务 ---------------- */

static bool side_ready(uint8_t dir)
{
    if (dir == 0) return s_peer_ready && s_peer_conn != INVALID_CONN;
    return s_notify_on && s_app_conn != INVALID_CONN;
}

static void bridge_task(void *arg)
{
    (void)arg;
    frame_msg_t *m;
    for (;;) {
        /* 3s 超时兼作广播看门狗：stop_advertising 与随后的 start 抢时序，
         * start 会被拒，之后没人补 → App 列表里彻底消失。这里补。 */
        if (xQueueReceive(s_frame_q, &m, pdMS_TO_TICKS(3000)) != pdTRUE) {
#if RELAY_ADV_GATE_PEER
            bool want_adv = s_peer_ready;
#else
            bool want_adv = true;
#endif
            if (!s_adv_on && want_adv && s_app_conn == INVALID_CONN) {
                ESP_LOGW(TAG, "adv watchdog: restarting adv");
                start_adv();
            }
            continue;
        }

        /* 改写前帧行：每帧必打 */
        log_frame("RAW", m->dir, m->len, m->data);

        /* 对侧未就绪最多等 30s，超时丢弃 */
        TickType_t t0 = xTaskGetTickCount();
        while (!side_ready(m->dir)) {
            if (xTaskGetTickCount() - t0 >= pdMS_TO_TICKS(READY_WAIT_MS)) {
                ESP_LOGW(TAG, "dir=%u 对侧 30s 未就绪，丢弃 len=%u",
                         (unsigned)m->dir, (unsigned)m->len);
                free(m);
                m = NULL;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        if (m == NULL) continue;

        /* 帧改写：PATCH_ENABLE=0 或空表 → 恒 false（纯透传）；
         * 限额满 → 不再改写（仍透传），避免“超出了还在生效”。 */
        if (PATCH_ENABLE && !(m->dir == 1 && !cfg_can_patch())) {
            bool changed = patch_apply(m->dir, m->data, m->len);
            if (changed) {
                log_frame("PKT", m->dir, m->len, m->data);   /* 仅实际改写时打 */
                if (m->dir == 1) cfg_session_tick();        /* 一场计一次（内部去抖） */
            }
        } else if (m->dir == 1 && PATCH_ENABLE) {
            ESP_LOGW(TAG, "限额已满 %lu/%lu，本帧不改写",
                     (unsigned long)cfg_count(), (unsigned long)cfg_limit());
        }

        if (m->dir == 0) {
            /* App → 设备：WRITE_TYPE_NO_RSP */
            if (m->len > (uint16_t)(s_peer_mtu - 3)) {
                ESP_LOGW(TAG, "len=%u 超对端 MTU-3=%u，丢弃",
                         (unsigned)m->len, (unsigned)(s_peer_mtu - 3));
            } else {
                esp_err_t ret = esp_ble_gattc_write_char(
                    s_gattc_if, s_peer_conn, s_peer_char_handle, m->len, m->data,
                    ESP_GATT_WRITE_TYPE_NO_RSP, ESP_GATT_AUTH_REQ_NONE);
                if (ret != ESP_OK)
                    ESP_LOGW(TAG, "write peer failed: %s", esp_err_to_name(ret));
            }
        } else {
            /* 设备 → App：notify */
            if (m->len > (uint16_t)(s_app_mtu - 3)) {
                ESP_LOGW(TAG, "len=%u 超 App MTU-3=%u，丢弃",
                         (unsigned)m->len, (unsigned)(s_app_mtu - 3));
            } else {
                esp_err_t ret = esp_ble_gatts_send_indicate(
                    s_gatts_if, s_app_conn, s_char_handle, m->len, m->data, false);
                if (ret != ESP_OK)
                    ESP_LOGW(TAG, "notify app failed: %s", esp_err_to_name(ret));
            }
        }
        free(m);
    }
}

/* ---------------- 启动 ---------------- */

void app_main(void)
{
    /* NVS（Bluedroid 需要） */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    cfg_init();            /* 读 NVS：会话计数 / 限额 / 金额 / 用量 */

    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT));

    /* 可选：编译期指定 BT 接口 MAC，必须在 esp_bt_controller_init 之前 */
#if RELAY_SET_MAC
    /* 签名：esp_iface_mac_addr_set(esp_mac_type_t iface, const uint8_t *mac) */
    ret = esp_iface_mac_addr_set(ESP_MAC_BT, s_mac_override);
    if (ret != ESP_OK)
        ESP_LOGW(TAG, "set BT MAC failed: %s (0x%X)", esp_err_to_name(ret), (unsigned)ret);
#endif

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BLE));
    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    /* 打印实际 BD_ADDR */
    const uint8_t *mac = esp_bt_dev_get_address();
    if (mac != NULL)
        ESP_LOGI(TAG, "BD_ADDR %02X:%02X:%02X:%02X:%02X:%02X",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    else
        ESP_LOGW(TAG, "esp_bt_dev_get_address returned NULL");

    ret = esp_ble_gatt_set_local_mtu(517);
    if (ret != ESP_OK)
        ESP_LOGW(TAG, "set local mtu failed: %s", esp_err_to_name(ret));

    ESP_ERROR_CHECK(esp_ble_gap_register_callback(gap_cb));
    ESP_ERROR_CHECK(esp_ble_gatts_register_callback(gatts_cb));
    ESP_ERROR_CHECK(esp_ble_gattc_register_callback(gattc_cb));
    ESP_ERROR_CHECK(esp_ble_gatts_app_register(APP_ID_GATTS));
    ESP_ERROR_CHECK(esp_ble_gattc_app_register(APP_ID_GATTC));
    cfg_start();           /* 注册独立配置服务 0xFFF0（不污染镜像的 0xFFE0 表） */

    s_frame_q = xQueueCreate(QUEUE_DEPTH, sizeof(frame_msg_t *));
    if (s_frame_q == NULL) {
        ESP_LOGW(TAG, "queue create failed");
        return;
    }
    if (xTaskCreate(bridge_task, "bridge", 4096, NULL, 5, NULL) != pdPASS) {
        ESP_LOGW(TAG, "bridge task create failed");
        return;
    }
    ESP_LOGI(TAG, "relay up (PATCH_ENABLE=%d)", (int)PATCH_ENABLE);
}