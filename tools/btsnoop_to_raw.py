#!/usr/bin/env python3
"""
btsnoop_to_raw.py — btsnoop(H4) → #RAW 帧行（记忆文件 §10 A 路线第 8 步）

用法:
    python btsnoop_to_raw.py btsnoop_hci.log --out A.log
    python btsnoop_to_raw.py btsnoop_hci.log --handle 0x000b --out A.log

只取 ATT 数据帧:
    dir 0 (APP->METER): Write Command 0x52 / Write Request 0x12
    dir 1 (METER->APP): Handle Value Notification 0x1B
    Read Response 0x0A 仅在 --all 时输出（无句柄，无法过滤）

含 L2CAP 重组（PB=0x00/0x02 起始，PB=0x01 续帧）。
判据（§10 第 7 步）：输出里 WRITE(0x52) 与 NOTIFY(0x1B) 同时出现。
"""
import argparse
import struct
import sys


def parse_btsnoop(data: bytes):
    if data[:8] != b"btsnoop\x00":
        raise ValueError("不是 btsnoop 文件（魔数不符）")
    ver, linktype = struct.unpack(">II", data[8:16])
    if linktype != 1002:
        raise ValueError(f"链路类型 {linktype} 不是 H4(1002)，无法解析")
    off = 16
    while off + 24 <= len(data):
        orig_len, incl_len, flags, drops, ts = struct.unpack(">IIIIq", data[off:off + 24])
        off += 24
        pkt = data[off:off + incl_len]
        off += incl_len
        if len(pkt) < incl_len:
            break
        yield flags, pkt


def att_frames(pkts, handle_filter=None, want_all=False):
    """H4 → ACL 重组 → L2CAP(CID 4) → ATT，yield (dir, payload)。"""
    frag = {}  # conn_handle -> [expected_l2len, bytearray]
    stats = {"write": 0, "notify": 0, "other": 0}
    for flags, pkt in pkts:
        if not pkt or pkt[0] != 0x02 or len(pkt) < 5:
            continue
        h = struct.unpack("<H", pkt[1:3])[0]
        conn = h & 0x0FFF
        pb = (h >> 12) & 0x3
        acl_len = struct.unpack("<H", pkt[3:5])[0]
        body = pkt[5:5 + acl_len]
        if pb in (0x0, 0x2):  # 起始帧
            if len(body) < 4:
                continue
            l2len, cid = struct.unpack("<HH", body[:4])
            if cid != 0x0004:
                frag.pop(conn, None)
                continue
            frag[conn] = [l2len, bytearray(body[4:])]
        elif pb == 0x1:  # 续帧
            if conn not in frag:
                continue
            frag[conn][1].extend(body)
        else:
            continue
        if conn in frag:
            need, buf = frag[conn]
            if len(buf) >= need:
                att = bytes(buf[:need])
                del frag[conn]
                if not att:
                    continue
                op = att[0]
                if op in (0x52, 0x12) and len(att) >= 3:
                    ah = struct.unpack("<H", att[1:3])[0]
                    if handle_filter is not None and ah != handle_filter:
                        continue
                    stats["write"] += 1
                    yield 0, att[3:]
                elif op == 0x1B and len(att) >= 3:
                    ah = struct.unpack("<H", att[1:3])[0]
                    if handle_filter is not None and ah != handle_filter:
                        continue
                    stats["notify"] += 1
                    yield 1, att[3:]
                elif op == 0x0A and want_all:
                    stats["other"] += 1
                    yield 1, att[1:]
                else:
                    stats["other"] += 1
    sys.stderr.write(f"[stats] write={stats['write']} notify={stats['notify']} "
                     f"other={stats['other']}\n")
    if stats["write"] == 0 or stats["notify"] == 0:
        sys.stderr.write("[warn] WRITE 与 NOTIFY 未同时出现 —— "
                         "检查 HCI 日志是否【完整】模式、日志是否先于操作开启（§10）\n")


def main():
    ap = argparse.ArgumentParser(description="btsnoop(H4) -> #RAW 行")
    ap.add_argument("input")
    ap.add_argument("--out", help="输出文件（默认 stdout）")
    ap.add_argument("--handle", help="FFE1 值句柄，如 0x000b（强烈建议带上）")
    ap.add_argument("--all", action="store_true", help="同时输出 Read Response")
    args = ap.parse_args()

    hf = int(args.handle, 16) if args.handle else None
    with open(args.input, "rb") as f:
        data = f.read()

    lines = []
    for d, payload in att_frames(parse_btsnoop(data), hf, args.all):
        if not payload:
            continue
        lines.append(f"#RAW {d} {len(payload)} " +
                     " ".join(f"{b:02X}" for b in payload))

    text = "\n".join(lines) + ("\n" if lines else "")
    if args.out:
        with open(args.out, "w") as f:
            f.write(text)
        sys.stderr.write(f"[ok] {len(lines)} 帧 -> {args.out}\n")
    else:
        sys.stdout.write(text)


if __name__ == "__main__":
    main()