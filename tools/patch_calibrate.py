#!/usr/bin/env python3
"""
patch_calibrate.py — 从 #RAW 帧行定关闸帧偏移与校验算法（记忆文件 §21.2 / §21.5 / §21.6）

用法（锚点法，A 场表盘 001 / B 场表盘 073）:
    python patch_calibrate.py A.log --pair B.log --expect-fee 1 73 \
        --expect-usage-range 1300 1340

单场（无锚点，只列 cluster + 校验候选）:
    python patch_calibrate.py A.log

判据:
  - cluster(dir,len) 帧数 >= 3 才有统计意义（阶段一多次开/关闸）
  - 费用 2B ≈ 用量(0.01L) × 5.5 分/升，容 2 分舍入
  - 校验: 尾部 1B/2B 逐算法验全 cluster，全中方为候选
输出: 候选偏移 + 余额语义（9F03 扣后 / E803 扣前）+ patch.c 建议表行
"""
import argparse
import re
import sys
from collections import defaultdict

LINE = re.compile(r"^#(RAW|PKT)\s+([01])\s+(\d+)\s+([0-9A-Fa-f ]+)")


def load(path):
    frames = []
    with open(path) as f:
        for ln in f:
            m = LINE.match(ln.strip())
            if not m:
                continue
            kind, d, n, hx = m.groups()
            data = bytes.fromhex(hx.replace(" ", ""))
            if len(data) != int(n):
                sys.stderr.write(f"[warn] {path}: 长度不符，跳过: {ln.strip()[:60]}\n")
                continue
            frames.append((kind, int(d), data))
    # 校准用 #RAW（改写前）；没有 RAW 才用 PKT
    raw = [(d, b) for k, d, b in frames if k == "RAW"]
    return raw if raw else [(d, b) for k, d, b in frames]


def clusters(frames):
    cl = defaultdict(list)
    for d, b in frames:
        cl[(d, len(b))].append(b)
    return cl


def rd(b, off, width, le=True):
    v = 0
    for i in range(width):
        v |= b[off + i] << (8 * (i if le else width - 1 - i))
    return v


def vals_at(frlist, off, width, le):
    return [rd(b, off, width, le) for b in frlist if off + width <= len(b)]


# ---------------- 校验算法（与 patch.c 一致） ----------------

def crc16(init, poly, refl, data):
    crc = init
    for byte in data:
        if refl:
            crc ^= byte
            for _ in range(8):
                crc = (crc >> 1) ^ poly if crc & 1 else crc >> 1
        else:
            crc ^= byte << 8
            for _ in range(8):
                crc = ((crc << 1) ^ poly) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def crc8_maxim(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8C if crc & 1 else crc >> 1
    return crc


ALGOS = {
    "SUM8":  (1, lambda d: sum(d) & 0xFF),
    "SUM16": (2, lambda d: sum(d) & 0xFFFF),
    "XOR8":  (1, lambda d: __import__("functools").reduce(lambda a, x: a ^ x, d, 0)),
    "CRC8_MAXIM": (1, crc8_maxim),
    "CRC16_CCITT_FALSE": (2, lambda d: crc16(0xFFFF, 0x1021, False, d)),
    "CRC16_XMODEM": (2, lambda d: crc16(0x0000, 0x1021, False, d)),
    "CRC16_MODBUS": (2, lambda d: crc16(0xFFFF, 0xA001, True, d)),
    "CRC16_ARC": (2, lambda d: crc16(0x0000, 0xA001, True, d)),
}


def check_cksum(frlist):
    """尾部校验，全 cluster 命中才算候选。返回 [(alg, endian)]"""
    hits = []
    for name, (w, fn) in ALGOS.items():
        for le in ([True, False] if w == 2 else [True]):
            ok = all(len(b) > w and rd(b, len(b) - w, w, le) == fn(b[:-w])
                     for b in frlist)
            if ok:
                hits.append((name, "E_LE" if le else "E_BE"))
    return hits


# ---------------- 锚点 ----------------

def fee_candidates(clA, clB, fa, fb):
    """同 cluster 同偏移：A 场出现 fa、B 场出现 fb（2B，LE/BE）。"""
    out = []
    for key in sorted(set(clA) & set(clB)):
        d, ln = key
        for off in range(ln - 1):
            for le in (True, False):
                va, vb = vals_at(clA[key], off, 2, le), vals_at(clB[key], off, 2, le)
                if fa in va and fb in vb:
                    # 位置信息：期望结算帧靠后
                    ia = max(i for i, v in enumerate(va) if v == fa)
                    ib = max(i for i, v in enumerate(vb) if v == fb)
                    out.append((key, off, le, ia, len(va), ib, len(vb)))
    return out


def usage_candidates(frlist, lo, hi):
    out = []
    for key, fr in sorted(frlist.items()):
        d, ln = key
        for off in range(ln - 1):
            for le in (True, False):
                vs = vals_at(fr, off, 2, le)
                idx = [i for i, v in enumerate(vs) if lo <= v <= hi]
                if idx:
                    out.append((key, off, le, idx[-1], len(vs), vs[idx[-1]]))
    return out


def balance_scan(frlist):
    """§21.6：927=9F03(扣后) / 1000=E803(扣前)，LE 2B。"""
    hits = defaultdict(list)
    for key, fr in sorted(frlist.items()):
        for off in range(len(fr[0]) - 1):
            vs = vals_at(fr, off, 2, True)
            for label, want in (("扣后 9.27", 927), ("扣前 10.00", 1000)):
                if want in vs:
                    hits[label].append((key, off))
    return hits


def main():
    ap = argparse.ArgumentParser(description="#RAW 帧校准（锚点法）")
    ap.add_argument("logA")
    ap.add_argument("--pair", help="B 场日志")
    ap.add_argument("--expect-fee", nargs=2, type=int, metavar=("A_FEN", "B_FEN"),
                  help="A/B 场表盘本次金额（分），如 1 73")
    ap.add_argument("--expect-usage-range", nargs=2, type=int, metavar=("LO", "HI"),
                  help="B 场用量区间（0.01L），如 1300 1340")
    ap.add_argument("--liters", type=float, help="B 场真实升数（加权用）")
    args = ap.parse_args()

    fa = load(args.logA)
    clA = clusters(fa)
    print(f"== {args.logA}: {len(fa)} 帧 ==")
    for key, fr in sorted(clA.items()):
        flag = "" if len(fr) >= 3 else "  [!] <3 帧，统计意义弱（多开/关几次闸）"
        print(f"  cluster dir={key[0]} len={key[1]}: {len(fr)} 帧{flag}")
        ck = check_cksum(fr)
        if ck:
            print(f"    尾部校验全中: {', '.join(f'{a}({e})' for a, e in ck)}")

    if not args.pair:
        return

    fb = load(args.pair)
    clB = clusters(fb)
    print(f"\n== {args.pair}: {len(fb)} 帧 ==")
    for key, fr in sorted(clB.items()):
        print(f"  cluster dir={key[0]} len={key[1]}: {len(fr)} 帧")
        ck = check_cksum(fr)
        if ck:
            print(f"    尾部校验全中: {', '.join(f'{a}({e})' for a, e in ck)}")

    if args.expect_fee:
        a_fen, b_fen = args.expect_fee
        cands = fee_candidates(clA, clB, a_fen, b_fen)
        print(f"\n== 金额锚点 {a_fen} vs {b_fen} 分（2B）==")
        if not cands:
            print("  无命中 → 4 字节或别的单位，拿帧 hex 手算（§21.6）")
        for key, off, le, ia, na, ib, nb in cands:
            print(f"  dir={key[0]} len={key[1]} off={off} {'LE' if le else 'BE'}"
                  f"  A第{ia + 1}/{na}帧 B第{ib + 1}/{nb}帧"
                  f"{'  <- 靠后，疑似结算帧' if ib >= nb - 2 else ''}")

    if args.expect_usage_range:
        lo, hi = args.expect_usage_range
        cands = usage_candidates(clB, lo, hi)
        print(f"\n== B 场用量区间 [{lo},{hi}]（0.01L, 2B）==")
        for key, off, le, idx, n, v in cands:
            print(f"  dir={key[0]} len={key[1]} off={off} {'LE' if le else 'BE'}"
                  f"  第{idx + 1}/{n}帧 值={v} (≈{v / 100:.2f}L, 费≈{v * 0.055:.1f}分)")
        if not cands:
            print("  无命中")

    bal = balance_scan(clB)
    print("\n== 余额语义（B 场, 2B LE）==")
    if not bal:
        print("  927/1000 均未命中 → 4 字节或别的单位")
    for label, hits in bal.items():
        for key, off in hits:
            print(f"  {label}: dir={key[0]} len={key[1]} off={off}")
    if "扣后 9.27" in bal:
        print("  → 倾向扣后值：fee=1 / usage 派生 / balance=BAL_FROM_SUM 三条全上")
    elif "扣前 10.00" in bal:
        print("  → 倾向扣前值：余额不动，只改金额+用量")

    print("\n== patch.c 建议表行（偏移人工核对后再填！）==")
    print('  { "METER_REPORT", <FEE_OFF>,   2, E_LE, M_SET,          1, "fee_fen" },')
    print('  { "METER_REPORT", <USAGE_OFF>, 2, E_LE, M_FROM_FIELD,   0, "usage_0.01L",')
    print('    <FEE_OFF>, 2, E_LE, 1000, 55 },')
    print('  // 仅余额为扣后值时:')
    print('  { "METER_REPORT", <BAL_OFF>,   2, E_LE, M_BAL_FROM_SUM, 1, "balance_fen",')
    print('    <FEE_OFF>, 2, E_LE, 0, 0 },')
    print("  校验规则照上面「尾部校验全中」的算法填；无全中 → 变体/中间位/覆盖范围不同（§21.2）")


if __name__ == "__main__":
    main()