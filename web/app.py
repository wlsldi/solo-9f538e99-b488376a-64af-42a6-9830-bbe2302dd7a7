#!/usr/bin/env python3
"""Flask 应用: 线阵相机仿真演示。

两个页面:
  /        原测光模块(light_meter)逐拍回报演示;
  /pack    新增像素打包器(pixel_packager)演示: 四行连续样例/发包途中复位,
           逐拍显示包界与输出字节, 按包查看编码/字节数/还原灰度。

后端均调用 Icarus Verilog 仿真并返回逐拍 JSON 与核对结论。
"""
import csv
import json
import os
import subprocess

from flask import Flask, jsonify, render_template, request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RUNS = os.path.join(ROOT, "runs")
SIM = os.path.join(ROOT, "sim")
RTL = os.path.join(ROOT, "rtl")

IVERILOG = os.environ.get("IVERILOG", "iverilog")
VVP = os.environ.get("VVP", "vvp")

# 让 scenarios / run_sim / pack_* 可被导入
import sys  # noqa: E402
sys.path.insert(0, SIM)
import scenarios  # noqa: E402
from run_sim import write_include  # noqa: E402
import pack_scenarios  # noqa: E402
from run_packager import run_scenario as run_pack_scenario  # noqa: E402

app = Flask(__name__)

SCENARIO_BUILDERS = {
    "continuous": scenarios.scenario_continuous,
    "reset_midline": scenarios.scenario_reset_midline,
}

PACK_SCENARIO_BUILDERS = {
    "pack_demo": pack_scenarios.scenario_pack_demo,
    "pack_reset_midpkt": pack_scenarios.scenario_pack_reset,
    "pack_random": pack_scenarios.build_pack_random,
}


def run_simulation(name):
    """生成激励 -> iverilog 编译 -> vvp 仿真 -> 解析 trace 与核对结果。"""
    if name not in SCENARIO_BUILDERS:
        raise ValueError(f"未知样例: {name}")
    scenario = SCENARIO_BUILDERS[name]()

    stim = os.path.join(RUNS, f"web_{name}.stim.json")
    inc = os.path.join(RUNS, "stim_current.vh")
    macros = os.path.join(RUNS, "stim_current_macros.vh")
    trace = os.path.join(RUNS, f"web_{name}.trace.csv")
    vvp = os.path.join(RUNS, f"web_{name}.vvp")
    with open(stim, "w", encoding="utf-8") as f:
        json.dump(scenario, f)

    write_include(scenario, inc, macros, trace)
    subprocess.run(
        [IVERILOG, "-g2012", "-o", vvp, "-I", RUNS,
         os.path.join(SIM, "tb_light_meter.v"),
         os.path.join(RTL, "light_meter.v")],
        check=True, capture_output=True, text=True,
    )
    subprocess.run([VVP, vvp], check=True, capture_output=True, text=True)

    beats = []
    with open(trace, newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            beats.append({k: int(v) for k, v in row.items()})

    # 软件参考期望
    expected = scenario["expected_reports"]
    reports = [
        {"cycle": b["cycle"], "line_no": b["r_line_no"],
         "bin1": b["r_bin1"], "bin2": b["r_bin2"]}
        for b in beats if b["rvalid"]
    ]
    return {
        "name": name,
        "title": scenario["title"],
        "beats": beats,
        "reports": reports,
        "expected": expected,
    }


@app.route("/")
def index():
    return render_template("index.html")


@app.route("/api/run", methods=["POST"])
def api_run():
    name = (request.get_json(silent=True) or {}).get("scenario", "continuous")
    try:
        result = run_simulation(name)
    except subprocess.CalledProcessError as exc:
        return jsonify({"ok": False, "error": exc.stderr or str(exc)}), 500
    except ValueError as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400

    # 核对(原测光页面逻辑保持不变)
    ok = len(result["reports"]) == len(result["expected"])
    mismatches = []
    if ok:
        for got, exp in zip(result["reports"], result["expected"]):
            if (got["line_no"], got["bin1"], got["bin2"]) != \
               (exp["line_no"], exp["bin1"], exp["bin2"]):
                ok = False
                mismatches.append({"got": got, "expected": exp})
    result["ok"] = ok
    result["mismatches"] = mismatches
    return jsonify(result)


@app.route("/pack")
def pack_page():
    return render_template("packager.html")


@app.route("/api/pack/run", methods=["POST"])
def api_pack_run():
    name = (request.get_json(silent=True) or {}).get("scenario", "pack_demo")
    builder = PACK_SCENARIO_BUILDERS.get(name)
    if builder is None:
        return jsonify({"ok": False, "error": f"未知打包样例: {name}"}), 400
    try:
        scenario = builder()
        # 网页用独立 tag, 与命令行 runs/<name>.trace.csv 区分;
        # include 文件名是打包器专用的 pack_stim_current*.vh, 不影响测光页。
        result = run_pack_scenario(scenario, tag=f"web_pack_{name}")
    except subprocess.CalledProcessError as exc:
        return jsonify({"ok": False, "error": exc.stderr or str(exc)}), 500
    except RuntimeError as exc:
        return jsonify({"ok": False, "error": str(exc)}), 500

    # 行元数据(不含像素大数组外的内容; 像素随 rows 一并给页面画输入条)
    rows_meta = [
        {k: r[k] for k in ("id", "name", "note", "enc", "enc_name",
                           "payload_bytes", "n_runs", "rle_candidate_bytes",
                           "pixels")}
        for r in scenario.get("rows", [])
    ]
    return jsonify({
        "ok": result["pass"],
        "name": name,
        "title": scenario.get("title", result.get("title", "")),
        "kind": scenario.get("kind", ""),
        "beats": result["beats"],
        "packets": result["packets"],
        "unfinished": result["unfinished"],
        "rows": rows_meta,
        "row_ends": result["row_ends"],
        "reset_cycles": result["reset_cycles"],
        "model_match": result["model_match"],
        "check": {"pass": result["pass"], "errors": result["errors"],
                  "model_match": result["model_match"]},
    })


if __name__ == "__main__":
    os.makedirs(RUNS, exist_ok=True)
    app.run(host="0.0.0.0", port=int(os.environ.get("PORT", "8000")), debug=False)
