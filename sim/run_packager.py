#!/usr/bin/env python3
"""pixel_packager 的 Icarus 仿真编译/运行/核对。

用法:
  python3 sim/pack_scenarios.py           # 生成 pack_demo / pack_reset_midpkt / pack_random
  python3 sim/run_packager.py pack_demo
  python3 sim/run_packager.py pack_reset_midpkt

也可被 web/app.py 与 pack_random_regression.py 导入 run_scenario()。

输出: runs/<tag>.trace.csv, runs/<tag>.vvp, runs/<tag>.result.json
核对内容:
  A. RTL 逐拍 trace 与周期精确模型 pack_model.simulate 完全一致;
  B. 包结构合法(SOP/EOp 对齐、编码恒定、包序、ovf=0);
  C. 每个完整包解码灰度与对应行像素一致, 编码方式/字节数符合 <256 严格判定;
  D. 每个包首字节距最近的前序行末 1..8 拍;
  E. 复位样例: 截断包无前导 EOP, 复位后包序号重新从 0。
"""
import csv
import json
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RUNS = os.path.join(ROOT, "runs")
SIM = os.path.join(ROOT, "sim")
RTL = os.path.join(ROOT, "rtl")

IVERILOG = os.environ.get("IVERILOG", "iverilog")
VVP = os.environ.get("VVP", "vvp")

sys.path.insert(0, SIM)
from run_sim import write_include  # noqa: E402
import pack_model as pm  # noqa: E402


def _read_trace(trace_path):
    with open(trace_path, newline="", encoding="utf-8") as f:
        return [{k: int(v) for k, v in row.items()} for row in csv.DictReader(f)]


def row_end_cycles(cycles):
    """从激励中找每行第 256 个有效像素所在拍(行末拍)。"""
    ends = []
    cnt = 0
    for k, c in enumerate(cycles):
        if c.get("valid") and c.get("start"):
            cnt = 1
        elif c.get("valid") and cnt:
            cnt += 1
            if cnt == pm.PIX_PER_LINE:
                ends.append(k)
                cnt = 0
    return ends


def verify(scenario, beats):
    errors = []
    cycles = scenario["cycles"]

    # ---- A. 周期精确模型逐拍比对 ----
    predicted = pm.simulate(cycles)
    cycle_errors = pm.compare_cycles(beats, predicted)
    if cycle_errors:
        errors.append("RTL 与周期模型不一致:")
        errors.extend("  " + e for e in cycle_errors[:12])

    # ---- B. 分组 ----
    packets, unfinished = pm.group_packets(beats)
    model_packets, model_unfin = pm.group_packets(predicted)

    if len(packets) != len(model_packets):
        errors.append(f"完整包数 RTL={len(packets)} 模型={len(model_packets)}")
    for i, (p, mp) in enumerate(zip(packets, model_packets)):
        if (p["pkt_no"], p["enc"], p["sop_cycle"], p["eop_cycle"],
                p["n_bytes"]) != (mp["pkt_no"], mp["enc"], mp["sop_cycle"],
                                  mp["eop_cycle"], mp["n_bytes"]):
            errors.append(f"第{i}包结构 RTL="
                          f"(no={p['pkt_no']},enc={p['enc']},"
                          f"sop={p['sop_cycle']},eop={p['eop_cycle']},"
                          f"len={p['n_bytes']}) 模型="
                          f"(no={mp['pkt_no']},enc={mp['enc']},"
                          f"sop={mp['sop_cycle']},eop={mp['eop_cycle']},"
                          f"len={mp['n_bytes']})")
        if p["bytes"] != mp["bytes"]:
            errors.append(f"第{i}包负载字节与模型不一致")

    # 包内编码侧带必须整包恒定(从 trace 逐拍复核)
    for p in packets:
        seg = [b for b in beats
               if p["sop_cycle"] <= b["cycle"] <= p["eop_cycle"] and b["out_valid"]]
        encs = {b["out_enc"] for b in seg}
        if encs != {p["enc"]}:
            errors.append(f"包 no={p['pkt_no']} 编码侧带不恒定: {encs}")
        if seg and (seg[0]["out_sop"] != 1 or seg[-1]["out_eop"] != 1
                    or seg[0]["cycle"] != p["sop_cycle"]
                    or seg[-1]["cycle"] != p["eop_cycle"]):
            errors.append(f"包 no={p['pkt_no']} SOP/EOP 对齐错误")
        if any(not b["out_valid"] for b in seg):
            errors.append(f"包 no={p['pkt_no']} 包内存在无效字节拍")

    # ---- C. 解码功能核对: 每个完整包还原的灰度必须命中某个样例行 ----
    row_pixels = [r["pixels"] for r in scenario.get("rows", [])]
    row_meta = {r["id"]: r for r in scenario.get("rows", [])}
    matched_rows = []
    for p in packets:
        dec = p["decoded"]
        hit = None
        for idx, rp in enumerate(row_pixels):
            if dec == rp:
                hit = idx
                break
        if hit is None:
            errors.append(f"包 no={p['pkt_no']}({p['enc_name']},{p['n_bytes']}B) "
                          f"还原灰度不匹配任何样例行")
            continue
        matched_rows.append(hit)
        meta = scenario["rows"][hit]
        if p["enc"] != meta["enc"]:
            errors.append(f"包 no={p['pkt_no']} 编码 {p['enc_name']} 与行 "
                          f"{meta['id']} 期望 {meta['enc_name']} 不符(边界判定?)")
        if p["n_bytes"] != meta["payload_bytes"]:
            errors.append(f"包 no={p['pkt_no']} 字节数 {p['n_bytes']} 与行 "
                          f"{meta['id']} 期望 {meta['payload_bytes']} 不符")

    # ---- D. 8 拍首字节窗口(对所有 SOP, 含残包) ----
    ends = row_end_cycles(cycles)
    sop_events = [(p["sop_cycle"], p["pkt_no"]) for p in packets]
    sop_events += [(u["sop_cycle"], u["pkt_no"]) for u in unfinished]
    for f, no in sop_events:
        prior = [e for e in ends if e < f]
        if not prior:
            errors.append(f"包 no={no} SOP@{f} 找不到前置行末")
            continue
        d = f - max(prior)
        if not (1 <= d <= 8):
            errors.append(f"包 no={no} 首字节距行末 {d} 拍, 超出 1..8")

    # ---- 其他协议属性 ----
    if any(b["ovf"] == 1 for b in beats):
        ovf_cycles = [b["cycle"] for b in beats if b["ovf"]]
        errors.append(f"ovf 溢出标志在 cycle {ovf_cycles[:5]} 置位")

    # SOP 事件必须沿 trace 时间线严格递增(直接从逐拍流提取)
    trace_sops = [b["cycle"] for b in beats if b["out_valid"] and b["out_sop"]]
    if trace_sops != sorted(trace_sops) or len(set(trace_sops)) != len(trace_sops):
        errors.append(f"trace 中 SOP 周期乱序/重复: {trace_sops}")

    # ---- E. 复位核对(支持多段复位; 专用样例要求必有截断残包) ----
    reset_cycles = scenario.get("reset_cycles", [])
    dedicated_reset = scenario.get("kind") == "reset_mid_packet"
    if reset_cycles:
        rc_sorted = sorted(reset_cycles)
        # 把连续(或相邻)复位拍归为复位段, 取每段最后一拍
        episodes = []
        for rc in rc_sorted:
            if episodes and rc <= episodes[-1][1] + 1:
                episodes[-1][1] = rc
            else:
                episodes.append([rc, rc])

        if dedicated_reset and not unfinished:
            errors.append("发包途中复位样例应存在一个无 EOP 的残包")

        # 每个残包的最后一个字节必须早于某个复位段(被该段复位截断)
        for u in unfinished:
            last_byte_cycle = u["sop_cycle"] + u["n_bytes"] - 1
            killed_by = [ep for ep in episodes if last_byte_cycle < ep[0]]
            if not killed_by:
                errors.append(f"残包 SOP@{u['sop_cycle']} 末字节@{last_byte_cycle} "
                              f"之后找不到复位段")

        # 每个复位段之后的第一个完整包, 序号必须重新从 0 开始
        for ep_start, ep_end in episodes:
            post = [p for p in packets if p["sop_cycle"] > ep_end]
            if post and post[0]["pkt_no"] != 0:
                errors.append(f"复位段 {ep_start}..{ep_end} 后首个包序号 "
                              f"{post[0]['pkt_no']} != 0")
            # 复位拍当拍输出必须被同步复位清掉
            for rc in range(ep_start, ep_end + 1):
                if rc < len(beats) and beats[rc]["out_valid"] != 0:
                    errors.append(f"复位拍 cycle={rc} 仍有 out_valid=1")

    result = {
        "scenario": scenario.get("name", "custom"),
        "title": scenario.get("title", ""),
        "kind": scenario.get("kind", ""),
        "n_cycles": len(beats),
        "n_stim_cycles": len(cycles),
        "packets": [{
            "pkt_no": p["pkt_no"],
            "enc": p["enc"],
            "enc_name": p["enc_name"],
            "sop_cycle": p["sop_cycle"],
            "eop_cycle": p["eop_cycle"],
            "n_bytes": p["n_bytes"],
            "latency": (p["sop_cycle"] - max([e for e in ends if e < p["sop_cycle"]],
                                             default=-999)),
            "bytes": p["bytes"],
            "runs": p["runs"],
            "decoded": p["decoded"],
        } for p in packets],
        "unfinished": [{
            "pkt_no": u["pkt_no"], "enc": u["enc"], "enc_name": u["enc_name"],
            "sop_cycle": u["sop_cycle"], "n_bytes": u["n_bytes"],
            "bytes": u["bytes"],
        } for u in unfinished],
        "row_ends": ends,
        "reset_cycles": reset_cycles,
        "model_match": not cycle_errors,
        "matched_row_order": matched_rows,
        "pass": not errors,
        "errors": errors,
    }
    return result


def run_scenario(scenario, tag=None, keep_vvp=True):
    """生成 include -> 编译 -> 仿真 -> 核对, 返回 result dict。"""
    name = scenario.get("name", "custom")
    tag = tag or name
    inc_path = os.path.join(RUNS, "pack_stim_current.vh")
    macros_path = os.path.join(RUNS, "pack_stim_current_macros.vh")
    trace_path = os.path.join(RUNS, f"{tag}.trace.csv")
    vvp_path = os.path.join(RUNS, f"{tag}.vvp")
    result_path = os.path.join(RUNS, f"{tag}.result.json")

    os.makedirs(RUNS, exist_ok=True)
    write_include(scenario, inc_path, macros_path, trace_path)

    cmd_compile = [
        IVERILOG, "-g2012", "-Wall", "-o", vvp_path,
        "-I", RUNS,
        os.path.join(SIM, "tb_packager.v"),
        os.path.join(RTL, "pixel_packager.v"),
    ]
    cp = subprocess.run(cmd_compile, check=False, capture_output=True, text=True)
    if cp.returncode != 0:
        raise RuntimeError(f"iverilog 编译失败:\n{cp.stderr}\n{cp.stdout}")
    cp_sim = subprocess.run([VVP, vvp_path], check=False,
                            capture_output=True, text=True)
    if cp_sim.returncode != 0:
        raise RuntimeError(f"vvp 仿真失败:\n{cp_sim.stderr}\n{cp_sim.stdout}")

    beats = _read_trace(trace_path)
    result = verify(scenario, beats)
    result["beats"] = beats
    with open(result_path, "w", encoding="utf-8") as f:
        json.dump(result, f, ensure_ascii=False, indent=1)
    return result


def run_named(name):
    stim_path = os.path.join(RUNS, f"{name}.stim.json")
    with open(stim_path, encoding="utf-8") as f:
        scenario = json.load(f)
    result = run_scenario(scenario, tag=name)
    print(f"[{name}] cycles={result['n_cycles']} packets={len(result['packets'])} "
          f"unfinished={len(result['unfinished'])} model_match={result['model_match']} "
          f"-> {'PASS' if result['pass'] else 'FAIL'}")
    for p in result["packets"]:
        print(f"  pkt#{p['pkt_no']} {p['enc_name']:<3} {p['n_bytes']:3d}B "
              f"sop@{p['sop_cycle']:4d} eop@{p['eop_cycle']:4d} "
              f"latency={p['latency']}")
    for u in result["unfinished"]:
        print(f"  UNFINISHED pkt#{u['pkt_no']} {u['enc_name']} "
              f"{u['n_bytes']}B sop@{u['sop_cycle']} (复位截断)")
    for e in result["errors"]:
        print("  ERROR:", e)
    return result["pass"]


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(2)
    sys.exit(0 if run_named(sys.argv[1]) else 1)
