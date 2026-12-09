#!/usr/bin/env python3
"""像素打包器的样例激励生成。

题目要求网页可连续输入:
  - 两条渐变行(一条平滑渐变 -> RAW; 一条阶梯渐变 -> RLE)
  - 一条平整行(单游程 -> RLE, 负载仅 2 字节)
  - 一条游程恰占 256 字节的行(128 个长度 2 的游程; 判定为严格 <256, 故发 RAW)
另提供 "发包途中复位" 样例与随机回归样例。

激励节拍 schema 与测光模块一致:
  {"valid":0/1, "start":0/1, "pixel":0..255, "rst_n":0/1}
"""
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from scenarios import beat, full_line, idle, RUNS_DIR  # noqa: E402
from pack_model import (PIX_PER_LINE, rle_candidate_bytes,  # noqa: E402
                        packet_mode_for_row)


def _row_meta(rid, name, pixels, note=""):
    enc, nbytes, runs = packet_mode_for_row(pixels)
    return {
        "id": rid,
        "name": name,
        "note": note,
        "pixels": list(pixels),
        "enc": enc,                 # 0 RAW / 1 RLE
        "enc_name": "RLE" if enc else "RAW",
        "payload_bytes": nbytes,    # 实际发包负载字节数
        "n_runs": len(runs),
        "rle_candidate_bytes": rle_candidate_bytes(pixels),
    }


# ---------------------------------------------------------------------------
# 样例 1: 题目指定的四行连续输入(行间无空拍)
# ---------------------------------------------------------------------------
def scenario_pack_demo():
    rows = [
        _row_meta("g1", "渐变行 A：0→255 平滑渐变",
                  list(range(PIX_PER_LINE)),
                  "每拍灰度 +1、256 个单像素游程，RLE 候选 512B ≥256 → 原始"),
        _row_meta("g2", "渐变行 B：32 级阶梯渐变",
                  [(i // 8) * 8 for i in range(PIX_PER_LINE)],
                  "每 8 个同灰度像素一级，共 32 个游程，RLE 仅 64B <256 → 游程"),
        _row_meta("flat", "平整行：整行 0xAA",
                  [0xAA] * PIX_PER_LINE,
                  "钢板平整区域重复灰度占满整行：1 个游程，负载 [255,0xAA] 共 2B"),
        _row_meta("edge256", "边界行：游程恰占 256 字节",
                  [k // 2 for k in range(PIX_PER_LINE)],
                  "灰度 0..127 各重复 2 次 = 128 游程 ×2B = 256B；"
                  "规则为严格少于 256B，恰等号 → 改发原始像素"),
    ]

    cycles = []
    cycles += idle(3)
    for r in rows:
        cycles += full_line(r["pixels"])     # 紧接下一行, 无空拍
    cycles += idle(300)                      # 留出最长 RAW 包(256B)排空窗口

    return {
        "name": "pack_demo",
        "title": "打包器四行连续样例（两条渐变 + 平整行 + 游程恰 256B 边界行）",
        "kind": "continuous",
        "cycles": cycles,
        "rows": rows,
        "reset_cycles": [],
    }


# ---------------------------------------------------------------------------
# 样例 2: 发包途中同步复位 —— 截断一个 256B RAW 长包, 复位后重新等行首
# ---------------------------------------------------------------------------
def scenario_pack_reset():
    row_a = [0x55] * PIX_PER_LINE                       # 复位前完整平整行 -> RLE 2B
    row_b = list(range(PIX_PER_LINE))                    # 平滑渐变 -> RAW 256B 长包
    row_c = [0x33] * PIX_PER_LINE                       # 复位后平整行 -> RLE 2B (序号归 0)
    row_d = [(i // 16) * 16 for i in range(PIX_PER_LINE)]  # 16 游程×16 -> RLE 32B

    cycles = []
    cycles += idle(2)
    cycles += full_line(row_a)            # 下标 2..257, 行末 eA=257
    cycles += idle(20)                    # 258..277, 小包头尾在 ~259/260 发完
    b_start = len(cycles)                 # 278
    cycles += full_line(row_b)            # 278..533, 行末 eB=533; 预测 SOP=535
    cycles += idle(300)                   # 534..833 的观察/复位窗口

    # 在长包发送途中(预测第 ~65 字节处, cycle 600/601)拉低同步复位两拍
    reset_at = 600
    cycles[reset_at] = beat(0, valid=0, start=0, rst_n=0)
    cycles[reset_at + 1] = beat(0, valid=0, start=0, rst_n=0)

    cycles += idle(4)                     # 834..837
    cycles += full_line(row_c)            # 838..1093
    cycles += idle(4)                     # 1094..1097
    cycles += full_line(row_d)            # 1098..1353
    cycles += idle(300)                   # 1354..1653

    rows = [
        _row_meta("A", "复位前平整行 0x55（完整发出）", row_a,
                  "RLE 小包, 包序号 0"),
        _row_meta("B", "渐变行（发包途中被复位截断）", row_b,
                  "RAW 长包发到约第 65 字节时 rst_n=0, 未发完包作废、无 EOP"),
        _row_meta("C", "复位后平整行 0x33（序号重新从 0）", row_c,
                  "复位释放后等新行首才接收"),
        _row_meta("D", "复位后阶梯渐变（16 级×16）", row_d,
                  "RLE 32B, 包序号 1"),
    ]
    return {
        "name": "pack_reset_midpkt",
        "title": "发包途中复位样例（未发完的包作废，下一行首重新接收）",
        "kind": "reset_mid_packet",
        "cycles": cycles,
        "rows": rows,
        "reset_cycles": [reset_at, reset_at + 1],
    }


# ---------------------------------------------------------------------------
# 样例 3: 随机混合行(命令行多种子回归使用; 网页固定种子可重播)
# ---------------------------------------------------------------------------
def build_pack_random(seed: int = 20261209, allow_reset: bool = True):
    rng = random.Random(seed)
    cycles = idle(2)
    rows = []
    reset_cycles = []
    n_lines = rng.randint(6, 10)

    for ln in range(n_lines):
        kind = rng.choice(["gradient", "step", "flat", "edge256", "uniform", "two_level"])
        if kind == "gradient":
            pix = [i & 0xFF for i in range(PIX_PER_LINE)]
            name = f"随机渐变行#{ln}"
        elif kind == "step":
            step = rng.choice([2, 4, 8, 16, 32])
            pix = [min(255, (i // step) * min(255, 256 // (PIX_PER_LINE // step)))
                   for i in range(PIX_PER_LINE)]
            name = f"随机阶梯行#{ln}(步长{step})"
        elif kind == "flat":
            g = rng.randrange(256)
            pix = [g] * PIX_PER_LINE
            name = f"随机平整行#{ln}(0x{g:02X})"
        elif kind == "edge256":
            pix = [k // 2 for k in range(PIX_PER_LINE)]
            name = f"边界256字节行#{ln}"
        elif kind == "uniform":
            pix = [rng.randrange(256) for _ in range(PIX_PER_LINE)]
            name = f"随机灰度行#{ln}"
        else:
            pix = [rng.choice([0, 255, rng.randrange(256)]) for _ in range(PIX_PER_LINE)]
            name = f"两电平/混合行#{ln}"

        cycles += full_line(pix)
        rows.append(_row_meta(f"r{ln}", name, pix))

        # 行间随机间隔; 少数情况在"下一包发送途中"插入复位
        gap = rng.randint(0, 6)
        cycles += idle(gap)
        if allow_reset and rng.random() < 0.3:
            # 在刚结束的行的输出窗口内(行末后 10..200 拍)复位两拍
            # 行末近似为当前 cycles 长度 - gap - 1 (full_line 末尾)
            end_idx = len(cycles) - gap - 1
            rc = end_idx + rng.randint(10, 180)
            # 若超出当前列表, 用 idle 补齐到复位点
            if rc + 1 >= len(cycles):
                cycles += idle(rc + 2 - len(cycles))
            cycles[rc] = beat(0, valid=0, start=0, rst_n=0)
            cycles[rc + 1] = beat(0, valid=0, start=0, rst_n=0)
            reset_cycles += [rc, rc + 1]
            cycles += idle(rng.randint(2, 6))

    cycles += idle(300)
    return {
        "name": f"pack_random_{seed}",
        "title": f"打包器随机回归(seed={seed})",
        "kind": "random",
        "seed": seed,
        "cycles": cycles,
        "rows": rows,
        "reset_cycles": reset_cycles,
    }


PACK_SCENARIO_BUILDERS = {
    "pack_demo": scenario_pack_demo,
    "pack_reset_midpkt": scenario_pack_reset,
    "pack_random": lambda: build_pack_random(20261209),
}


def main():
    os.makedirs(RUNS_DIR, exist_ok=True)
    for name, fn in PACK_SCENARIO_BUILDERS.items():
        sc = fn()
        out = os.path.join(RUNS_DIR, f"{name}.stim.json")
        with open(out, "w", encoding="utf-8") as f:
            json_dump(sc, f)
        print(f"wrote {out}: {len(sc['cycles'])} cycles, {len(sc['rows'])} rows")
        for r in sc["rows"]:
            print(f"  {r['id']:>4} {r['enc_name']:<3} payload={r['payload_bytes']:3d}B "
                  f"runs={r['n_runs']:3d} rle候选={r['rle_candidate_bytes']:3d}B  {r['name']}")
        if sc.get("reset_cycles"):
            print(f"  reset cycles: {sc['reset_cycles']}")


def json_dump(sc, f):
    import json
    json.dump(sc, f, ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
