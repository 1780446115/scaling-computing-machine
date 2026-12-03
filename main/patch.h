/* patch.h —— 帧改写引擎接口（纯 C99，可在 PC 上单独编译做单测） */
#ifndef RELAY_PATCH_H
#define RELAY_PATCH_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* 总开关：默认 0，行为与纯透传完全一致 */
#ifndef PATCH_ENABLE
#define PATCH_ENABLE 0
#endif

/* dir 通配值 */
#define PATCH_DIR_ANY 0xFFu

/* 帧匹配表项：name==NULL 为哨兵 */
typedef struct {
    const char    *name;     /* 帧名，字段/校验规则用它引用 */
    uint8_t        dir;      /* 0=App→设备 1=设备→App 0xFF=通配 */
    const uint8_t *hdr;      /* 帧头字节序列（NULL 表示不比对） */
    uint8_t        hdr_len;
    uint16_t       min_len;  /* 帧长下限（含） */
    uint16_t       max_len;  /* 帧长上限（含） */
    int16_t        disc_off; /* 判别字节偏移，-1=无 */
    uint8_t        disc_val;
} frame_match_t;

/* 字段改写模式 */
enum {
    PATCH_SET = 0,       /* 目标 = operand */
    PATCH_ADD,           /* 目标 = 原值 + operand */
    PATCH_SUB,           /* 目标 = max(原值 - operand, 0) */
    PATCH_SCALE_PCT,     /* 目标 = round(原值 * operand / 100) */
    PATCH_FROM_FIELD,    /* 目标 = 源字段 * num / den（源规则须在前，读当前值） */
    PATCH_BAL_FROM_SUM   /* 目标 = 原余额 + 源金额 - operand（两源均读改写前快照） */
};

/* 字节序 */
enum { PATCH_BE = 0, PATCH_LE = 1 };

/* 字段规则表项：frame==NULL 为哨兵 */
typedef struct {
    const char *frame;      /* 所属帧名 */
    uint16_t    off;        /* 目标字段偏移 */
    uint8_t     width;      /* 1..4 字节 */
    uint8_t     endian;     /* PATCH_BE / PATCH_LE */
    uint8_t     mode;       /* PATCH_SET..PATCH_BAL_FROM_SUM */
    uint32_t    operand;    /* SET/ADD/SUB 的操作数；SCALE_PCT 的百分比；BAL 的减数 */
    const char *label;      /* 日志标签 */
    int16_t     src_off;    /* FROM_FIELD / BAL_FROM_SUM 的源字段偏移，-1=无 */
    uint8_t     src_width;  /* 源字段宽度 1..4 */
    uint8_t     src_endian;
    uint32_t    num;        /* FROM_FIELD 分子 */
    uint32_t    den;        /* FROM_FIELD 分母（0 视为非法，跳过该规则） */
    uint8_t     slot;       /* 运行时改值：0=operand，1=patch_rt_fee，2=patch_rt_usage */
} field_rule_t;

/* 校验算法 */
enum {
    PATCH_SUM8 = 0,
    PATCH_SUM16,
    PATCH_XOR8,
    PATCH_CRC8_MAXIM,
    PATCH_CRC16_CCITT_FALSE,
    PATCH_CRC16_XMODEM,
    PATCH_CRC16_MODBUS,
    PATCH_CRC16_ARC
};

/* 校验规则表项：frame==NULL 为哨兵 */
typedef struct {
    const char *frame;
    uint8_t     alg;     /* PATCH_SUM8.. */
    int16_t     off;     /* 校验字段偏移，-1=帧尾（占算法宽度的最后几字节） */
    uint8_t     endian;  /* 多字节校验的写入字节序 */
} cksum_rule_t;

/* 三张常量表，NULL 哨兵结尾；默认空表（在 patch.c 中定义）。
 * 单元测试可定义 PATCH_CUSTOM_TABLES 后自行给出表。 */
extern const frame_match_t g_frame_table[];
extern const field_rule_t  g_field_table[];
extern const cksum_rule_t  g_cksum_table[];

/* 运行时可改参数（定义在 cfg.c；patch.c 有 weak 默认值，host 单测不受影响） */
extern uint32_t patch_rt_fee;      /* 分 */
extern uint32_t patch_rt_usage;    /* 0.01L */

/* 对 buf 原地改写。返回 true 表示帧内容确实发生了变化。
 * 命中字段规则但无校验规则时整帧回滚并打 WARN，返回 false。 */
bool patch_apply(uint8_t dir, uint8_t *buf, uint16_t len);

#endif /* RELAY_PATCH_H */