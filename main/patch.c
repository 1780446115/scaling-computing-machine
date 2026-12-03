/* patch.c —— 帧改写引擎实现（与 BLE 桥解耦，PC 可单独编译） */
#include "patch.h"
#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_log.h"
#define PLOGI(...) ESP_LOGI("patch", __VA_ARGS__)
#define PLOGW(...) ESP_LOGW("patch", __VA_ARGS__)
#else
#include <stdio.h>
#define PLOGI(...) do { printf("[I] patch: "); printf(__VA_ARGS__); putchar('\n'); } while (0)
#define PLOGW(...) do { printf("[W] patch: "); printf(__VA_ARGS__); putchar('\n'); } while (0)
#endif

#define PATCH_MAX_FRAME 512

/* 运行时参数默认值（cfg.c 定义了同名强符号覆盖；host 单测用这两行） */
__attribute__((weak)) uint32_t patch_rt_fee   = 1;
__attribute__((weak)) uint32_t patch_rt_usage = 18;

/* 默认空表：NULL 哨兵。单测时定义 PATCH_CUSTOM_TABLES 由外部提供表。 */
#ifndef PATCH_CUSTOM_TABLES
const frame_match_t g_frame_table[] = {
    { NULL, 0, NULL, 0, 0, 0, -1, 0 }
};
const field_rule_t g_field_table[] = {
    { NULL, 0, 0, 0, 0, 0, NULL, -1, 0, 0, 0, 0, 0 }
};
const cksum_rule_t g_cksum_table[] = {
    { NULL, 0, -1, 0 }
};
#endif

#if PATCH_ENABLE /* 开关关闭时不编译内部函数，避免 unused 告警 */

/* 按字节序读取 1..4 字节字段 */
static uint32_t rd_field(const uint8_t *b, uint32_t off, uint8_t w, uint8_t le)
{
    uint32_t v = 0;
    for (uint8_t i = 0; i < w; i++) {
        uint32_t byte = b[off + (le ? i : (uint32_t)(w - 1 - i))];
        v |= byte << (8u * i);
    }
    return v;
}

/* 按字节序写入 1..4 字节字段（截断到宽度） */
static void wr_field(uint8_t *b, uint32_t off, uint8_t w, uint8_t le, uint32_t v)
{
    for (uint8_t i = 0; i < w; i++) {
        b[off + (le ? i : (uint32_t)(w - 1 - i))] = (uint8_t)(v >> (8u * i));
    }
}

/* CRC8-MAXIM：poly 0x31 反射 0x8C，init 0，LSB 先行 */
static uint8_t crc8_maxim(const uint8_t *d, size_t n)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < n; i++) {
        crc ^= d[i];
        for (int k = 0; k < 8; k++)
            crc = (crc & 1) ? (uint8_t)((crc >> 1) ^ 0x8C) : (uint8_t)(crc >> 1);
    }
    return crc;
}

/* CRC16 MSB 先行（CCITT-FALSE / XMODEM） */
static uint16_t crc16_msb(const uint8_t *d, size_t n, uint16_t poly, uint16_t init)
{
    uint16_t crc = init;
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)((uint16_t)d[i] << 8);
        for (int k = 0; k < 8; k++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ poly) : (uint16_t)(crc << 1);
    }
    return crc;
}

/* CRC16 LSB 先行（MODBUS / ARC），poly 为反射形式 0xA001 */
static uint16_t crc16_lsb(const uint8_t *d, size_t n, uint16_t poly, uint16_t init)
{
    uint16_t crc = init;
    for (size_t i = 0; i < n; i++) {
        crc ^= d[i];
        for (int k = 0; k < 8; k++)
            crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ poly) : (uint16_t)(crc >> 1);
    }
    return crc;
}

/* 校验字段宽度 */
static uint8_t ck_width(uint8_t alg)
{
    switch (alg) {
    case PATCH_SUM16:
    case PATCH_CRC16_CCITT_FALSE:
    case PATCH_CRC16_XMODEM:
    case PATCH_CRC16_MODBUS:
    case PATCH_CRC16_ARC:
        return 2;
    default:
        return 1;
    }
}

/* 计算校验：覆盖除校验字段本身以外的全部字节 */
static uint32_t ck_calc(uint8_t alg, const uint8_t *buf, uint16_t len,
                        uint32_t ck_off, uint8_t ck_w)
{
    uint8_t tmp[PATCH_MAX_FRAME];
    uint16_t n = 0;
    for (uint16_t i = 0; i < len; i++) {
        if (i >= ck_off && i < ck_off + ck_w) continue; /* 跳过校验字段 */
        tmp[n++] = buf[i];
    }
    switch (alg) {
    case PATCH_SUM8: {
        uint8_t s = 0;
        for (uint16_t i = 0; i < n; i++) s = (uint8_t)(s + tmp[i]);
        return s;
    }
    case PATCH_SUM16: {
        uint16_t s = 0;
        for (uint16_t i = 0; i < n; i++) s = (uint16_t)(s + tmp[i]);
        return s;
    }
    case PATCH_XOR8: {
        uint8_t x = 0;
        for (uint16_t i = 0; i < n; i++) x ^= tmp[i];
        return x;
    }
    case PATCH_CRC8_MAXIM:        return crc8_maxim(tmp, n);
    case PATCH_CRC16_CCITT_FALSE: return crc16_msb(tmp, n, 0x1021, 0xFFFF);
    case PATCH_CRC16_XMODEM:      return crc16_msb(tmp, n, 0x1021, 0x0000);
    case PATCH_CRC16_MODBUS:      return crc16_lsb(tmp, n, 0xA001, 0xFFFF);
    case PATCH_CRC16_ARC:         return crc16_lsb(tmp, n, 0xA001, 0x0000);
    default:                      return 0;
    }
}

/* 帧匹配：方向 + 长度区间 + 帧头 + 判别字节 */
static const frame_match_t *match_frame(uint8_t dir, const uint8_t *buf, uint16_t len)
{
    for (const frame_match_t *f = g_frame_table; f->name != NULL; f++) {
        if (f->dir != PATCH_DIR_ANY && f->dir != dir) continue;
        if (len < f->min_len || len > f->max_len) continue;
        if (f->hdr != NULL && f->hdr_len > 0) {
            if ((uint16_t)f->hdr_len > len) continue;
            if (memcmp(buf, f->hdr, f->hdr_len) != 0) continue;
        }
        if (f->disc_off >= 0) {
            if ((uint32_t)f->disc_off >= len) continue;
            if (buf[f->disc_off] != f->disc_val) continue;
        }
        return f;
    }
    return NULL;
}

static const cksum_rule_t *find_cksum(const char *frame)
{
    for (const cksum_rule_t *c = g_cksum_table; c->frame != NULL; c++)
        if (strcmp(c->frame, frame) == 0) return c;
    return NULL;
}

#endif /* PATCH_ENABLE */

bool patch_apply(uint8_t dir, uint8_t *buf, uint16_t len)
{
#if !PATCH_ENABLE
    (void)dir; (void)buf; (void)len;
    return false; /* 开关关闭：纯透传 */
#else
    if (buf == NULL || len == 0 || len > PATCH_MAX_FRAME) return false;

    const frame_match_t *fm = match_frame(dir, buf, len);
    if (fm == NULL) return false;

    /* 改写前快照：供回滚与 BAL_FROM_SUM 使用 */
    uint8_t snap[PATCH_MAX_FRAME];
    memcpy(snap, buf, len);

    bool any_rule = false;
    for (const field_rule_t *r = g_field_table; r->frame != NULL; r++) {
        if (strcmp(r->frame, fm->name) != 0) continue;
        if (r->width < 1 || r->width > 4) continue;
        if ((uint32_t)r->off + r->width > len) {
            PLOGW("%s: off %u width %u 越界(len %u)，跳过",
                  fm->name, (unsigned)r->off, (unsigned)r->width, (unsigned)len);
            continue;
        }
        any_rule = true;

        uint32_t old = rd_field(buf, r->off, r->width, r->endian);
        uint64_t nv = old;
        bool ok = true;

        switch (r->mode) {
        case PATCH_SET:
            /* slot: 0=固定 operand；1=运行时金额；2=运行时用量 */
            if (r->slot == 1)      nv = patch_rt_fee;
            else if (r->slot == 2) nv = patch_rt_usage;
            else                   nv = r->operand;
            break;
        case PATCH_ADD:
            nv = (uint64_t)old + r->operand;
            break;
        case PATCH_SUB:
            nv = (old > r->operand) ? ((uint64_t)old - r->operand) : 0;
            break;
        case PATCH_SCALE_PCT:
            nv = ((uint64_t)old * r->operand + 50u) / 100u; /* 四舍五入 */
            break;
        case PATCH_FROM_FIELD:
            /* 源规则须在前：此处读当前缓冲（已被前面的规则改过） */
            if (r->src_off < 0 || r->src_width < 1 || r->src_width > 4 ||
                (uint32_t)r->src_off + r->src_width > len || r->den == 0) {
                ok = false;
            } else {
                uint64_t src = rd_field(buf, (uint32_t)r->src_off, r->src_width, r->src_endian);
                nv = (src * r->num + r->den / 2u) / r->den;
            }
            break;
        case PATCH_BAL_FROM_SUM:
            /* 目标 = 原余额 + 源金额 - operand，两源都读改写前快照 */
            if (r->src_off < 0 || r->src_width < 1 || r->src_width > 4 ||
                (uint32_t)r->src_off + r->src_width > len) {
                ok = false;
            } else {
                int64_t bal = (int64_t)rd_field(snap, r->off, r->width, r->endian);
                int64_t amt = (int64_t)rd_field(snap, (uint32_t)r->src_off,
                                                r->src_width, r->src_endian);
                int64_t v = bal + amt - (int64_t)r->operand;
                nv = (v > 0) ? (uint64_t)v : 0;
            }
            break;
        default:
            ok = false;
            break;
        }

        if (!ok) {
            PLOGW("%s: 规则 %s 参数非法，跳过", fm->name, r->label ? r->label : "?");
            continue;
        }

        /* 截断到字段宽度，只改等长字段 */
        uint32_t mask = (r->width >= 4) ? 0xFFFFFFFFu : ((1u << (8u * r->width)) - 1u);
        uint32_t val = (uint32_t)(nv & mask);
        wr_field(buf, r->off, r->width, r->endian, val);
        PLOGI("%s %s: 0x%08X -> 0x%08X", fm->name,
              r->label ? r->label : "field", (unsigned)old, (unsigned)val);
    }

    if (!any_rule) return false; /* 匹配到帧但无字段规则：不动 */

    const cksum_rule_t *ck = find_cksum(fm->name);
    if (ck == NULL) {
        /* 有字段规则但无校验规则：整帧回滚，按原帧转发 */
        PLOGW("%s: 命中字段规则但无校验规则，整帧回滚", fm->name);
        memcpy(buf, snap, len);
        return false;
    }

    uint8_t cw = ck_width(ck->alg);
    int32_t co = (ck->off < 0) ? ((int32_t)len - cw) : (int32_t)ck->off;
    if (co < 0 || (uint32_t)co + cw > len) {
        PLOGW("%s: 校验字段越界，整帧回滚", fm->name);
        memcpy(buf, snap, len);
        return false;
    }
    uint32_t sum = ck_calc(ck->alg, buf, len, (uint32_t)co, cw);
    wr_field(buf, (uint32_t)co, cw, ck->endian, sum);

    return memcmp(buf, snap, len) != 0;
#endif
}