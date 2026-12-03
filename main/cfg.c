/*
 * cfg.c — 限额与运行参数实现
 *
 * 计数存 NVS（命名空间 relay / key cnt），只有擦 flash 或重刷才归零。
 * 配置服务 0xFFF0/0xFFF1 是独立的 GATTS app（id=2），不污染镜像的 0xFFE0 表。
 */
#include "cfg.h"

#include <stdio.h>
#include <string.h>
#include <strings.h>      /* strncasecmp */
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_gatts_api.h"

#include "patch.h"

#define TAG "cfg"

#define APP_ID_CFG     2
#define UUID_CFG_SVC   0xFFF0
#define UUID_CFG_CHR   0xFFF1
#define UUID_CFG_CCCD  0x2902

#define NVS_NS         "relay"
#define KEY_CNT        "cnt"
#define KEY_LIM        "lim"
#define KEY_FEE        "fee"
#define KEY_USE        "use"

#define DEF_LIMIT      30
#define DEF_FEE        1        /* 分 */
#define DEF_USAGE      18       /* 0.01L → 0.18 L */
#define DEBOUNCE_MS    CFG_DEBOUNCE_MS   /* 默认 120s，可在 cfg.h 覆盖 */
#define VAL_MAX        128

static uint32_t s_count, s_limit = DEF_LIMIT, s_fee = DEF_FEE, s_usage = DEF_USAGE;
static TickType_t s_last_tick;
static nvs_handle_t s_nvs;
static bool s_nvs_ok;
static char s_val[VAL_MAX];

static esp_gatt_if_t s_if = ESP_GATT_IF_NONE;
static uint16_t s_svc, s_chr, s_cccd;
static uint16_t s_conn = 0xFFFF;
static bool s_notify_on;
static uint8_t s_cccd_val[2] = { 0x00, 0x00 };

/* 覆盖 patch.c 里的 weak 默认值 —— 规则表的 slot 字段会读这两个 */
uint32_t patch_rt_fee   = DEF_FEE;
uint32_t patch_rt_usage = DEF_USAGE;

/* ---------------- 内部 ---------------- */

static void val_refresh(void)
{
    snprintf(s_val, sizeof(s_val), "count=%lu limit=%lu fee=%lu usage=%lu",
             (unsigned long)s_count, (unsigned long)s_limit,
             (unsigned long)s_fee, (unsigned long)s_usage);
    if (s_chr != 0)
        esp_ble_gatts_set_attr_value(s_chr, (uint16_t)strlen(s_val), (uint8_t *)s_val);
}

static void nvs_put(const char *key, uint32_t v)
{
    if (!s_nvs_ok) return;
    nvs_set_u32(s_nvs, key, v);
    nvs_commit(s_nvs);
}

static uint32_t nvs_get(const char *key, uint32_t def)
{
    uint32_t v = def;
    if (s_nvs_ok && nvs_get_u32(s_nvs, key, &v) != ESP_OK)
        return def;
    return v;
}

static void notify_state(void)
{
    if (s_conn == 0xFFFF || !s_notify_on || s_chr == 0) return;
    val_refresh();
    esp_ble_gatts_send_indicate(s_if, s_conn, s_chr,
                                (uint16_t)strlen(s_val), (uint8_t *)s_val, false);
}

/* 支持 GET / RESET / LIMIT=n / FEE=n / USAGE=n，大小写不敏感 */
static void handle_cmd(const char *cmd)
{
    if (strncasecmp(cmd, "GET", 3) == 0) {
        ESP_LOGI(TAG, "%s", s_val);
        notify_state();
        return;
    }
    if (strncasecmp(cmd, "RESET", 5) == 0) {
        s_count = 0;
        s_last_tick = 0;
        nvs_put(KEY_CNT, 0);
        ESP_LOGW(TAG, "count reset -> 0");
        notify_state();
        return;
    }
    const char *v = strchr(cmd, '=');
    if (v == NULL) {
        ESP_LOGW(TAG, "unknown cmd: %s", cmd);
        return;
    }
    uint32_t n = (uint32_t)strtoul(v + 1, NULL, 10);
    if (strncasecmp(cmd, "LIMIT", 5) == 0) {
        if (n == 0) n = 1;                        /* 0 会锁死，不接受 */
        s_limit = n; nvs_put(KEY_LIM, n);
    } else if (strncasecmp(cmd, "FEE", 3) == 0) {
        s_fee = n; patch_rt_fee = n; nvs_put(KEY_FEE, n);
    } else if (strncasecmp(cmd, "USAGE", 5) == 0) {
        s_usage = n; patch_rt_usage = n; nvs_put(KEY_USE, n);
    } else {
        ESP_LOGW(TAG, "unknown cmd: %s", cmd);
        return;
    }
    ESP_LOGW(TAG, "%s", s_val);
    notify_state();
}

/* ---------------- GATTS ---------------- */

static void cfg_gatts_cb(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if,
                         esp_ble_gatts_cb_param_t *param)
{
    switch (event) {
    case ESP_GATTS_REG_EVT:
        s_if = gatts_if;
        esp_ble_gatts_create_service(gatts_if, &(esp_gatt_srvc_id_t){
            .id = { .uuid = { .len = ESP_UUID_LEN_16, .uuid.uuid16 = UUID_CFG_SVC },
                    .inst_id = 0 },
            .is_primary = true,
        }, 4);
        break;

    case ESP_GATTS_CREATE_EVT:
        s_svc = param->create.service_handle;
        esp_ble_gatts_add_char(s_svc,
            &(esp_bt_uuid_t){ .len = ESP_UUID_LEN_16, .uuid.uuid16 = UUID_CFG_CHR },
            ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
            ESP_GATT_CHAR_PROP_BIT_READ | ESP_GATT_CHAR_PROP_BIT_WRITE |
            ESP_GATT_CHAR_PROP_BIT_NOTIFY,
            &(esp_attr_value_t){ .attr_max_len = VAL_MAX, .attr_len = (uint16_t)strlen(s_val),
                                 .attr_value = (uint8_t *)s_val },
            &(esp_attr_control_t){ .auto_rsp = ESP_GATT_AUTO_RSP });
        break;

    case ESP_GATTS_ADD_CHAR_EVT:
        s_chr = param->add_char.attr_handle;
        esp_ble_gatts_add_char_descr(s_svc,
            &(esp_bt_uuid_t){ .len = ESP_UUID_LEN_16, .uuid.uuid16 = UUID_CFG_CCCD },
            ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
            &(esp_attr_value_t){ .attr_max_len = 2, .attr_len = 2,
                                 .attr_value = s_cccd_val },
            &(esp_attr_control_t){ .auto_rsp = ESP_GATT_AUTO_RSP });
        break;

    case ESP_GATTS_ADD_CHAR_DESCR_EVT:
        s_cccd = param->add_char_descr.attr_handle;
        esp_ble_gatts_start_service(s_svc);
        val_refresh();
        break;

    case ESP_GATTS_START_EVT:
        ESP_LOGI(TAG, "config service 0xFFF0 up: chr=0x%04X cccd=0x%04X", s_chr, s_cccd);
        ESP_LOGI(TAG, "%s", s_val);
        break;

    case ESP_GATTS_CONNECT_EVT:
        s_conn = param->connect.conn_id;
        s_notify_on = false;
        val_refresh();
        break;

    case ESP_GATTS_DISCONNECT_EVT:
        s_conn = 0xFFFF;
        s_notify_on = false;
        break;

    case ESP_GATTS_WRITE_EVT:
        if (param->write.handle == s_cccd && param->write.len >= 2) {
            s_notify_on = (param->write.value[0] & 0x01) != 0;
            ESP_LOGI(TAG, "notify %s", s_notify_on ? "on" : "off");
            break;
        }
        if (param->write.handle == s_chr && param->write.len > 0 && param->write.len < VAL_MAX) {
            char cmd[VAL_MAX];
            memcpy(cmd, param->write.value, param->write.len);
            cmd[param->write.len] = '\0';
            /* 去掉尾随空白 */
            for (int i = (int)strlen(cmd) - 1; i >= 0 && (cmd[i] == '\r' || cmd[i] == '\n' || cmd[i] == ' '); i--)
                cmd[i] = '\0';
            ESP_LOGI(TAG, "cmd: %s", cmd);
            handle_cmd(cmd);
        }
        break;

    default:
        break;
    }
}

/* ---------------- 对外 ---------------- */

void cfg_init(void)
{
    if (nvs_open(NVS_NS, NVS_READWRITE, &s_nvs) == ESP_OK) {
        s_nvs_ok = true;
        s_count = nvs_get(KEY_CNT, 0);
        s_limit = nvs_get(KEY_LIM, DEF_LIMIT);
        s_fee   = nvs_get(KEY_FEE, DEF_FEE);
        s_usage = nvs_get(KEY_USE, DEF_USAGE);
    } else {
        ESP_LOGW(TAG, "nvs_open 失败，计数只在内存里（重启归零）");
    }
    patch_rt_fee   = s_fee;
    patch_rt_usage = s_usage;
    val_refresh();
    ESP_LOGI(TAG, "init: count=%lu/%lu fee=%lu usage=%lu",
             (unsigned long)s_count, (unsigned long)s_limit,
             (unsigned long)s_fee, (unsigned long)s_usage);
}

/* 注意：Bluedroid 的 GATTS 回调是全局唯一的。所以不能在这里再 register_callback，
 * 否则会覆盖 relay 的回调、把 0xFFE0 镜像表弄坏。
 * 改成：只注册 app，由 relay 的回调转发事件进来。 */
void cfg_start(void)
{
    esp_ble_gatts_app_register(APP_ID_CFG);
}

bool cfg_event(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if,
               esp_ble_gatts_cb_param_t *param)
{
    if (gatts_if != s_if) {
        /* REG_EVT 时 s_if 还没赋值，靠 app_id 认领 */
        if (!(event == ESP_GATTS_REG_EVT && param->reg.app_id == APP_ID_CFG))
            return false;
    }
    cfg_gatts_cb(event, gatts_if, param);
    return true;
}

bool cfg_can_patch(void)   { return s_count < s_limit; }
uint32_t cfg_count(void)   { return s_count; }
uint32_t cfg_limit(void)   { return s_limit; }
uint32_t cfg_fee(void)     { return s_fee; }
uint32_t cfg_usage(void)   { return s_usage; }

void cfg_session_tick(void)
{
    TickType_t now = xTaskGetTickCount();
    if (s_last_tick != 0 && (now - s_last_tick) < pdMS_TO_TICKS(DEBOUNCE_MS))
        return;                                   /* 同一场重复改写不计数 */
    s_last_tick = now;
    s_count++;
    nvs_put(KEY_CNT, s_count);
    ESP_LOGW(TAG, "session %lu/%lu", (unsigned long)s_count, (unsigned long)s_limit);
    if (s_count >= s_limit)
        ESP_LOGE(TAG, "限额已满 %lu/%lu —— 停止改写，需 RESET 或重新刷固件",
                 (unsigned long)s_count, (unsigned long)s_limit);
    notify_state();
}

void cfg_reset_count(void)
{
    s_count = 0;
    s_last_tick = 0;
    nvs_put(KEY_CNT, 0);
    ESP_LOGW(TAG, "count reset -> 0");
    notify_state();
}
