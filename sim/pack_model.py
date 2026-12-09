#!/usr/bin/env python3
"""pixel_packager 的软件参考模型与核对工具。

包含三部分:
  1. 功能参考: rle_encode / rle_payload / decode_rle / decode_raw,
     与 RTL 的 "长度减一 + 灰度" 两字节游程格式完全一致;
  2. 周期精确模型 simulate(): 逐拍翻译 rtl/pixel_packager.v 的 FSM 时序,
     输出每拍的 out_valid/out_data/out_sop/out_eop/out_enc/out_pkt_no/ovf,
     用于和 Icarus trace 做逐拍比对;
  3. trace 解析/分组: group_packets() 把逐拍输出按 SOP..EOP 切成包并解码。

时序约定(与 sim/tb_packager.v 一致):
  trace 第 k 行对应激励 cycles[k] 在第 k 个上升沿被 DUT 采样、沿后 #1 采样输出;
  TB 在激励前另有 6 个不计数的复位/等待拍, 激励首拍为 idle(rst_n=1),
  故模型从复位态起步直接处理 cycles 即可对齐。
"""
from __future__ import annotations

from typing import Dict, List, Optional, Tuple

PIX_PER_LINE = 256
ENC_LIMIT = 256          # RLE 字节数严格 < 256 才用游程
MAX_RUNS = 128           # 每库游程对容量
TAIL_CYC = 16            # tb_packager 激励结束后追加的观察拍数

ENC_RAW = 0
ENC_RLE = 1
ENC_NAMES = {0: "RAW", 1: "RLE"}


# ---------------------------------------------------------------------------
# 功能编解码
# ---------------------------------------------------------------------------
def rle_encode(pixels: List[int]) -> List[Tuple[int, int]]:
    """返回游程列表 [(len_minus_1, gray), ...], 与 RTL 线格式一致。"""
    assert len(pixels) == PIX_PER_LINE
    runs: List[Tuple[int, int]] = []
    i = 0
    while i < len(pixels):
        g = pixels[i]
        j = i + 1
        while j < len(pixels) and pixels[j] == g:
            j += 1
        length = j - i
        assert 1 <= length <= 256
        runs.append((length - 1, g & 0xFF))
        i = j
    return runs


def rle_payload(pixels: List[int]) -> bytes:
    out = bytearray()
    for lenm1, gray in rle_encode(pixels):
        out.append(lenm1 & 0xFF)
        out.append(gray)
    return bytes(out)


def rle_candidate_bytes(pixels: List[int]) -> int:
    return 2 * len(rle_encode(pixels))


def decode_rle(payload: bytes) -> List[int]:
    """解码 [len-1, gray] 序列, 还原 256 个灰度。"""
    pixels: List[int] = []
    for k in range(0, len(payload), 2):
        lenm1 = payload[k]
        gray = payload[k + 1]
        pixels.extend([gray] * (lenm1 + 1))
    assert len(pixels) == PIX_PER_LINE, f"RLE 还原 {len(pixels)} != 256"
    return pixels


def decode_raw(payload: bytes) -> List[int]:
    assert len(payload) == PIX_PER_LINE
    return list(payload)


def decode_packet(enc: int, payload: bytes) -> List[int]:
    if enc == ENC_RLE:
        return decode_rle(payload)
    return decode_raw(payload)


def packet_mode_for_row(pixels: List[int]) -> Tuple[int, int, List[Tuple[int, int]]]:
    """返回 (enc, payload_len, runs); 严格 <256 字节才 RLE, 含等于 256 走 RAW。"""
    runs = rle_encode(pixels)
    rle_bytes = 2 * len(runs)
    if rle_bytes < ENC_LIMIT:
        return ENC_RLE, rle_bytes, runs
    return ENC_RAW, PIX_PER_LINE, runs


# ---------------------------------------------------------------------------
# trace 分组
# ---------------------------------------------------------------------------
def group_packets(beats: List[Dict]) -> Tuple[List[Dict], List[Dict]]:
    """把逐拍 trace 切成完整包与残包(复位截断等)。

    完整包: 从 out_sop=1 的有效字节开始, 到 out_eop=1 的有效字节结束。
    残包:   见到 SOP 后一直没有 EOP(例如发包途中复位)。
    返回 (完整包列表, 残包列表), 包内 bytes 为按拍顺序的负载字节。
    """
    packets: List[Dict] = []
    unfinished: List[Dict] = []
    cur: Optional[Dict] = None
    for b in beats:
        if not b["out_valid"]:
            continue
        if b["out_sop"]:
            if cur is not None:          # 协议异常: 上一包未见 EOP 又来 SOP
                unfinished.append(cur)
            cur = {
                "pkt_no": b["out_pkt_no"],
                "enc": b["out_enc"],
                "sop_cycle": b["cycle"],
                "eop_cycle": None,
                "bytes": [],
            }
        if cur is None:
            continue                     # 没有 SOP 先导的字节(不应出现)
        cur["bytes"].append(b["out_data"])
        if b["out_eop"]:
            cur["eop_cycle"] = b["cycle"]
            packets.append(cur)
            cur = None
    if cur is not None:
        unfinished.append(cur)

    for p in packets + unfinished:
        p["n_bytes"] = len(p["bytes"])
        p["enc_name"] = ENC_NAMES.get(p["enc"], f"?{p['enc']}")
        if p["enc"] == ENC_RLE and p["eop_cycle"] is not None:
            runs = [(p["bytes"][k], p["bytes"][k + 1])
                    for k in range(0, len(p["bytes"]), 2)]
            p["runs"] = [{"len_minus_1": a, "gray": g, "run_len": a + 1}
                         for a, g in runs]
            p["decoded"] = decode_rle(bytes(p["bytes"]))
        elif p["enc"] == ENC_RAW and p["eop_cycle"] is not None:
            p["runs"] = []
            p["decoded"] = decode_raw(bytes(p["bytes"]))
        else:
            p["runs"] = []
            p["decoded"] = None
    return packets, unfinished


# ---------------------------------------------------------------------------
# 周期精确模型 (pixel_packager.v 的同节拍翻译)
# ---------------------------------------------------------------------------
def _reset_state() -> Dict:
    return {
        "acq": 0, "row_bank": 0, "bank_ptr": 0,
        "pix_idx": 0, "run_gray": 0, "run_len": 0, "run_cnt": 0,
        "rle_bytes": 0, "pkt_cnt": 0,
        "bank_mode": [0, 0], "bank_len": [0, 0], "bank_pktno": [0, 0],
        "q_bank": [0, 0], "q_count": 0, "q_head": 0, "q_tail": 0,
        "tx": 0, "tx_bank": 0, "tx_idx": 0, "tx_len": 0, "tx_enc": 0,
        "tx_pktno": 0, "ovf": 0,
        "out_valid": 0, "out_data": 0, "out_sop": 0, "out_eop": 0,
        "out_enc": 0, "out_pkt_no": 0,
    }


def simulate(cycles: List[Dict], tail: int = TAIL_CYC) -> List[Dict]:
    """对激励 cycles(每拍 dict: valid/start/pixel/rst_n)做周期精确仿真。

    返回与 trace 同列的行列表(cycle 从 0 开始, 含 tail 个空闲观察拍)。
    """
    s = _reset_state()
    pix_mem = [[0] * PIX_PER_LINE for _ in range(2)]
    run_mem = [[0] * MAX_RUNS for _ in range(2)]

    stim = list(cycles)
    stim += [{"valid": 0, "start": 0, "pixel": 0, "rst_n": 1} for _ in range(tail)]

    rows: List[Dict] = []
    for k, c in enumerate(stim):
        rst_n = int(c.get("rst_n", 1))
        valid = int(c.get("valid", 0))
        start = int(c.get("start", 0))
        pixel = int(c.get("pixel", 0)) & 0xFF

        if rst_n == 0:
            s = _reset_state()
            rows.append({
                "cycle": k, "rst_n": 0, "valid": valid, "line_start": start,
                "pixel": pixel,
                "out_valid": 0, "out_data": 0, "out_sop": 0, "out_eop": 0,
                "out_enc": 0, "out_pkt_no": 0, "ovf": 0,
            })
            continue

        u: Dict[str, object] = {}          # 寄存器 NBA 更新覆盖
        desc_writes: List[Tuple[int, str, int]] = []
        mem_writes: List[Tuple[str, int, int, int]] = []

        def g(name):
            return u[name] if name in u else s[name]

        out_valid, out_sop, out_eop = 0, 0, 0
        out_data = s["out_data"]
        out_enc = s["out_enc"]
        out_pkt_no = s["out_pkt_no"]
        ovf = s["ovf"]

        # ---------- 采集通道 ----------
        if valid and start:
            if g("acq") == 2:  # A_FIN: 先收尾上一行
                rb = g("row_bank")
                rc = g("run_cnt")
                rl = g("run_len")
                rg = g("run_gray")
                if rc <= MAX_RUNS:
                    lenm1 = (rl & 0xFF) - 1 & 0xFF
                    mem_writes.append(("run", rb, rc - 1, (lenm1 << 8) | rg))
                total_rle = g("rle_bytes") + 2
                use_rle = 1 if total_rle < ENC_LIMIT else 0
                desc_writes.append((rb, "mode", use_rle))
                desc_writes.append((rb, "len", total_rle if use_rle else PIX_PER_LINE))
                desc_writes.append((rb, "pktno", g("pkt_cnt")))
                u["pkt_cnt"] = g("pkt_cnt") + 1
                if g("q_count") == 2:
                    ovf = 1
                else:
                    qt = g("q_tail")
                    u.setdefault("q_bank", list(s["q_bank"]))[qt] = rb
                    u["q_tail"] = (qt + 1) & 1
                    u["q_count"] = g("q_count") + 1

            bp = g("bank_ptr")
            u["row_bank"] = bp
            u["bank_ptr"] = (bp + 1) & 1
            mem_writes.append(("pix", bp, 0, pixel))
            u["run_gray"] = pixel
            u["run_len"] = 1
            u["run_cnt"] = 1
            u["rle_bytes"] = 0
            u["pix_idx"] = 1
            u["acq"] = 1
        else:
            acq = g("acq")
            if acq == 1:  # A_RECV
                if valid:
                    rb = g("row_bank")
                    pi = g("pix_idx")
                    mem_writes.append(("pix", rb, pi & 0xFF, pixel))
                    if pixel == g("run_gray"):
                        u["run_len"] = g("run_len") + 1
                    else:
                        rc = g("run_cnt")
                        if rc <= MAX_RUNS:
                            rl = g("run_len")
                            lenm1 = (rl & 0xFF) - 1 & 0xFF
                            mem_writes.append(("run", rb, rc - 1,
                                               (lenm1 << 8) | g("run_gray")))
                        u["rle_bytes"] = g("rle_bytes") + 2
                        u["run_gray"] = pixel
                        u["run_len"] = 1
                        u["run_cnt"] = rc + 1
                    if pi == PIX_PER_LINE - 1:
                        u["acq"] = 2
                    else:
                        u["pix_idx"] = pi + 1
            elif acq == 2:  # A_FIN (本拍无新行首)
                rb = g("row_bank")
                rc = g("run_cnt")
                rl = g("run_len")
                rg = g("run_gray")
                if rc <= MAX_RUNS:
                    lenm1 = (rl & 0xFF) - 1 & 0xFF
                    mem_writes.append(("run", rb, rc - 1, (lenm1 << 8) | rg))
                total_rle = g("rle_bytes") + 2
                use_rle = 1 if total_rle < ENC_LIMIT else 0
                desc_writes.append((rb, "mode", use_rle))
                desc_writes.append((rb, "len", total_rle if use_rle else PIX_PER_LINE))
                desc_writes.append((rb, "pktno", g("pkt_cnt")))
                u["pkt_cnt"] = g("pkt_cnt") + 1
                if g("q_count") == 2:
                    ovf = 1
                else:
                    qt = g("q_tail")
                    u.setdefault("q_bank", list(s["q_bank"]))[qt] = rb
                    u["q_tail"] = (qt + 1) & 1
                    u["q_count"] = g("q_count") + 1
                u["acq"] = 0

        # ---------- 发送通道(用旧快照 s, 与 RTL 同拍 NBA 语义) ----------
        if s["tx"] == 0:  # T_IDLE
            if s["q_count"] != 0:
                qh = s["q_head"]
                tb = s["q_bank"][qh]
                u["tx_bank"] = tb
                u["q_head"] = (qh + 1) & 1
                u["q_count"] = s["q_count"] - 1
                mode = s["bank_mode"][tb]
                ln = s["bank_len"][tb]
                pn = s["bank_pktno"][tb]
                u["tx_len"] = ln
                u["tx_enc"] = mode
                u["tx_pktno"] = pn
                out_enc = mode
                out_pkt_no = pn
                if mode == ENC_RLE:
                    out_data = (run_mem[tb][0] >> 8) & 0xFF
                else:
                    out_data = pix_mem[tb][0]
                out_valid = 1
                out_sop = 1
                out_eop = 1 if ln == 1 else 0
                u["tx_idx"] = 1
                u["tx"] = 1
        else:  # T_SEND
            tb = s["tx_bank"]
            ti = s["tx_idx"]
            te = s["tx_enc"]
            tlen = s["tx_len"]
            if te == ENC_RLE:
                pair = run_mem[tb][(ti >> 1) & 0x7F]
                out_data = ((pair >> 8) & 0xFF) if (ti & 1) == 0 else (pair & 0xFF)
            else:
                out_data = pix_mem[tb][ti & 0xFF]
            out_valid = 1
            out_sop = 0
            out_eop = 1 if ti == tlen - 1 else 0
            u["tx_idx"] = ti + 1
            if ti == tlen - 1:
                u["tx"] = 0

        # ---------- 提交更新(NBA 区域) ----------
        for name, val in u.items():
            s[name] = val
        for bank, key, val in desc_writes:
            if key == "mode":
                s["bank_mode"][bank] = val
            elif key == "len":
                s["bank_len"][bank] = val
            else:
                s["bank_pktno"][bank] = val
        for kind, bank, idx, val in mem_writes:
            if kind == "pix":
                pix_mem[bank][idx] = val & 0xFF
            else:
                run_mem[bank][idx] = val & 0xFFFF
        s["ovf"] = ovf
        # 输出寄存器更新
        s["out_valid"] = out_valid
        s["out_data"] = out_data
        s["out_sop"] = out_sop
        s["out_eop"] = out_eop
        s["out_enc"] = out_enc
        s["out_pkt_no"] = out_pkt_no

        rows.append({
            "cycle": k, "rst_n": rst_n, "valid": valid, "line_start": start,
            "pixel": pixel,
            "out_valid": out_valid, "out_data": out_data,
            "out_sop": out_sop, "out_eop": out_eop,
            "out_enc": out_enc, "out_pkt_no": out_pkt_no, "ovf": ovf,
        })
    return rows


def compare_cycles(trace: List[Dict], predicted: List[Dict]) -> List[str]:
    """逐拍比对 trace 与模型, 返回差异描述列表(空=完全一致)。"""
    errs: List[str] = []
    if len(trace) != len(predicted):
        errs.append(f"trace 行数 {len(trace)} != 模型 {len(predicted)}")
    keys = ["rst_n", "valid", "line_start", "pixel", "out_valid", "out_data",
            "out_sop", "out_eop", "out_enc", "out_pkt_no", "ovf"]
    for i, (t, p) in enumerate(zip(trace, predicted)):
        for key in keys:
            tv = t.get(key)
            pv = p.get(key)
            if tv is None or pv is None:
                continue
            if int(tv) != int(pv):
                errs.append(f"cycle {i} 字段 {key}: RTL={tv} 模型={pv} "
                            f"(trace行cycle={t.get('cycle')})")
                if len(errs) >= 20:
                    return errs
    return errs


def check_latency(beats: List[Dict], packets: List[Dict],
                   row_end_cycles: List[int]) -> List[str]:
    """每个完整包的 SOP 周期必须距对应行末 1..8 拍。"""
    errs: List[str] = []
    for p, e in zip(packets, row_end_cycles):
        f = p["sop_cycle"]
        d = f - e
        if not (1 <= d <= 8):
            errs.append(f"包 pkt_no={p['pkt_no']} 首字节 cycle={f} "
                         f"距行末 cycle={e} 为 {d} 拍, 超出 1..8")
    return errs
