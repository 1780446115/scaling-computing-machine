/* PC 单元测试：自定义规则表覆盖全部模式/校验/回滚路径 */
#include "patch.h"
#include <stdio.h>
#include <string.h>
#include <assert.h>

static const uint8_t hdr_bal[] = { 0xA5, 0x01 };
static const uint8_t hdr_cpy[] = { 0xB5 };
static const uint8_t hdr_noc[] = { 0xC5 };
static const uint8_t hdr_ck[]  = { '1','2','3','4','5','6','7','8','9' };

const frame_match_t g_frame_table[] = {
    { "bal", 0, hdr_bal, 2, 10, 10, 2, 0x07 },
    { "cpy", PATCH_DIR_ANY, hdr_cpy, 1, 9, 9, -1, 0 },
    { "noc", 1, hdr_noc, 1, 4, 4, -1, 0 },
    { "ck_cf",  PATCH_DIR_ANY, hdr_ck, 9, 11, 11, 9, 0x01 },
    { "ck_xm",  PATCH_DIR_ANY, hdr_ck, 9, 11, 11, 9, 0x02 },
    { "ck_mb",  PATCH_DIR_ANY, hdr_ck, 9, 11, 11, 9, 0x03 },
    { "ck_arc", PATCH_DIR_ANY, hdr_ck, 9, 11, 11, 9, 0x04 },
    { "ck_mx",  PATCH_DIR_ANY, hdr_ck, 9, 10, 10, 9, 0x05 },
    { "ck_s8",  PATCH_DIR_ANY, hdr_ck, 9, 10, 10, 9, 0x06 },
    { "ck_s16", PATCH_DIR_ANY, hdr_ck, 9, 11, 11, 9, 0x07 },
    { "ck_x8",  PATCH_DIR_ANY, hdr_ck, 9, 10, 10, 9, 0x08 },
    { NULL, 0, NULL, 0, 0, 0, -1, 0 }
};

const field_rule_t g_field_table[] = {
    /* bal: 金额减半(四舍五入)，余额 = 原余额 + 原金额 - 10（快照） */
    { "bal", 3, 2, PATCH_BE, PATCH_SCALE_PCT, 50, "amount", -1, 0, 0, 0, 0 },
    { "bal", 5, 4, PATCH_BE, PATCH_BAL_FROM_SUM, 10, "balance", 3, 2, PATCH_BE, 0, 0 },
    /* cpy: src+=100; dst=src(已改)*1/2; SET; SUB 下限 0 */
    { "cpy", 1, 2, PATCH_BE, PATCH_ADD, 100, "src", -1, 0, 0, 0, 0 },
    { "cpy", 3, 2, PATCH_BE, PATCH_FROM_FIELD, 0, "dst", 1, 2, PATCH_BE, 1, 2 },
    { "cpy", 5, 1, PATCH_BE, PATCH_SET, 0x42, "flag", -1, 0, 0, 0, 0 },
    { "cpy", 6, 1, PATCH_BE, PATCH_SUB, 200, "cnt", -1, 0, 0, 0, 0 },
    /* noc: 有字段规则但无校验规则 → 回滚 */
    { "noc", 1, 1, PATCH_BE, PATCH_SET, 0x99, "x", -1, 0, 0, 0, 0 },
    /* 校验向量帧：SET 写回原值，只为触发校验重算 */
    { "ck_cf",  0, 1, PATCH_BE, PATCH_SET, '1', "noop", -1, 0, 0, 0, 0 },
    { "ck_xm",  0, 1, PATCH_BE, PATCH_SET, '1', "noop", -1, 0, 0, 0, 0 },
    { "ck_mb",  0, 1, PATCH_BE, PATCH_SET, '1', "noop", -1, 0, 0, 0, 0 },
    { "ck_arc", 0, 1, PATCH_BE, PATCH_SET, '1', "noop", -1, 0, 0, 0, 0 },
    { "ck_mx",  0, 1, PATCH_BE, PATCH_SET, '1', "noop", -1, 0, 0, 0, 0 },
    { "ck_s8",  0, 1, PATCH_BE, PATCH_SET, '1', "noop", -1, 0, 0, 0, 0 },
    { "ck_s16", 0, 1, PATCH_BE, PATCH_SET, '1', "noop", -1, 0, 0, 0, 0 },
    { "ck_x8",  0, 1, PATCH_BE, PATCH_SET, '1', "noop", -1, 0, 0, 0, 0 },
    { NULL, 0, 0, 0, 0, 0, NULL, -1, 0, 0, 0, 0 }
};

const cksum_rule_t g_cksum_table[] = {
    { "bal", PATCH_SUM8, -1, PATCH_BE },
    { "cpy", PATCH_CRC16_CCITT_FALSE, -1, PATCH_BE },
    { "ck_cf",  PATCH_CRC16_CCITT_FALSE, -1, PATCH_BE },
    { "ck_xm",  PATCH_CRC16_XMODEM, -1, PATCH_BE },
    { "ck_mb",  PATCH_CRC16_MODBUS, -1, PATCH_BE },
    { "ck_arc", PATCH_CRC16_ARC, -1, PATCH_LE },
    { "ck_mx",  PATCH_CRC8_MAXIM, -1, PATCH_BE },
    { "ck_s8",  PATCH_SUM8, -1, PATCH_BE },
    { "ck_s16", PATCH_SUM16, -1, PATCH_BE },
    { "ck_x8",  PATCH_XOR8, -1, PATCH_BE },
    { NULL, 0, -1, 0 }
};

static uint8_t sum8(const uint8_t *b, int n)
{
    uint8_t s = 0;
    for (int i = 0; i < n; i++) s = (uint8_t)(s + b[i]);
    return s;
}

/* 独立参考 CRC16-CCITT-FALSE */
static uint16_t ref_ccitt(const uint8_t *b, int n)
{
    uint16_t c = 0xFFFF;
    for (int i = 0; i < n; i++) {
        c ^= (uint16_t)(b[i] << 8);
        for (int k = 0; k < 8; k++)
            c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
    }
    return c;
}

static void test_bal(void)
{
    uint8_t f[10] = { 0xA5, 0x01, 0x07, 0x00, 0xC9, 0x00, 0x00, 0x03, 0xE8, 0x00 };
    /* 金额 201 → round(201*50/100)=101；余额 1000+201-10=1191 */
    assert(patch_apply(0, f, 10));
    assert(f[3] == 0x00 && f[4] == 0x65);
    assert(f[5] == 0 && f[6] == 0 && f[7] == 0x04 && f[8] == 0xA7);
    assert(f[9] == sum8(f, 9));
    /* 方向不符：不动 */
    uint8_t g[10];
    memcpy(g, f, 10);
    assert(!patch_apply(1, g, 10));
    assert(memcmp(g, f, 10) == 0);
    /* 判别字节不符：不动 */
    g[2] = 0x08;
    uint8_t h[10];
    memcpy(h, g, 10);
    assert(!patch_apply(0, g, 10));
    assert(memcmp(g, h, 10) == 0);
    printf("bal OK\n");
}

static void test_cpy(void)
{
    uint8_t f[9] = { 0xB5, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00 };
    /* dir 通配：dir=1 也命中。src 10+100=110; dst=round(110/2)=55; SET 0x42; SUB 5-200→0 */
    assert(patch_apply(1, f, 9));
    assert(f[1] == 0x00 && f[2] == 0x6E);
    assert(f[3] == 0x00 && f[4] == 0x37);
    assert(f[5] == 0x42 && f[6] == 0x00);
    uint16_t crc = ref_ccitt(f, 7);
    assert(f[7] == (uint8_t)(crc >> 8) && f[8] == (uint8_t)crc);
    printf("cpy OK\n");
}

static void test_rollback(void)
{
    uint8_t f[4] = { 0xC5, 0x01, 0x02, 0x03 };
    uint8_t orig[4];
    memcpy(orig, f, 4);
    assert(!patch_apply(1, f, 4));      /* 无校验规则 → 回滚 */
    assert(memcmp(f, orig, 4) == 0);
    printf("rollback OK\n");
}

static void check_ck(uint8_t disc, uint16_t len, uint16_t expect, int w, int le)
{
    uint8_t f[11] = { '1','2','3','4','5','6','7','8','9', 0, 0 };
    f[9] = disc; /* 判别字节位于校验字段内，不影响向量 */
    assert(patch_apply(0, f, len));
    if (w == 1) {
        assert(f[len - 1] == (uint8_t)expect);
    } else if (le) {
        assert(f[len - 2] == (uint8_t)expect && f[len - 1] == (uint8_t)(expect >> 8));
    } else {
        assert(f[len - 2] == (uint8_t)(expect >> 8) && f[len - 1] == (uint8_t)expect);
    }
}

static void test_cksum_vectors(void)
{
    /* 标准向量 "123456789" */
    check_ck(1, 11, 0x29B1, 2, 0);
    check_ck(2, 11, 0x31C3, 2, 0);
    check_ck(3, 11, 0x4B37, 2, 0);
    check_ck(4, 11, 0xBB3D, 2, 1);
    check_ck(5, 10, 0xA1, 1, 0);
    check_ck(6, 10, 0xDD, 1, 0);
    check_ck(7, 11, 0x01DD, 2, 0);
    check_ck(8, 10, 0x31, 1, 0);
    printf("cksum vectors OK\n");
}

int main(void)
{
    test_bal();
    test_cpy();
    test_rollback();
    test_cksum_vectors();
    printf("ALL PASS\n");
    return 0;
}