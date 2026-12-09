#!/usr/bin/env bash
# 一键验证:
#   测光模块: 两组固定样例 + 13 种子随机回归 + Yosys 综合(LUT4/无锁存器/深度<=24)
#   打包器:   四行连续/发包途中复位/固定随机样例 + 14 种子随机回归
#             + 集成顶层 elaborate + Yosys 综合(无锁存器/深度<=24)
set -euo pipefail
cd "$(dirname "$0")"

# 兼容无 root 的用户态工具链: 若本机把 iverilog/yosys 的 .deb 解包在
# ~/tools 下(CI/沙箱常见), 自动加入 PATH 与库路径; 标准安装/Docker 中
# 这些目录不存在, 此段为空操作。
if [ -d "$HOME/tools/iv/usr/bin" ]; then
  export PATH="$HOME/tools/iv/usr/bin:$HOME/tools/ys/usr/bin:$HOME/tools/ysroot/usr/bin:$PATH"
  export LD_LIBRARY_PATH="$HOME/tools/ysroot/usr/lib/x86_64-linux-gnu:$HOME/tools/ysroot/usr/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  [ -e "$HOME/tools/ysroot/usr/bin/abc" ] || ln -sfn berkeley-abc "$HOME/tools/ysroot/usr/bin/abc"
fi

echo "================ 1. 生成样例(测光 + 打包器) ================"
python3 sim/scenarios.py
python3 sim/pack_scenarios.py

echo "================ 2. Icarus 仿真: 测光连续行 ================"
python3 sim/run_sim.py continuous

echo "================ 3. Icarus 仿真: 测光行中复位 ================"
python3 sim/run_sim.py reset_midline

echo "================ 4. 测光随机化回归 (多种子) ================"
fail=0
for seed in 1 2 3 4 5 6 7 8 9 10 42 100 20261208; do
  python3 sim/random_regression.py "$seed" || fail=1
done
[ "$fail" -eq 0 ]

echo "================ 5. Icarus 仿真: 打包器四行连续样例 ================"
python3 sim/run_packager.py pack_demo

echo "================ 6. Icarus 仿真: 打包器发包途中复位 ================"
python3 sim/run_packager.py pack_reset_midpkt

echo "================ 7. Icarus 仿真: 打包器固定随机样例 ================"
python3 sim/run_packager.py pack_random

echo "================ 8. 打包器随机化回归 (14 种子, 含多段复位) ================"
python3 sim/pack_random_regression.py

echo "================ 9. 集成顶层 (测光 + 打包器共用像素时钟) 编译 elaborate ================"
iverilog -g2012 -o runs/steel_top.vvp \
  rtl/steel_scan_top.v rtl/light_meter.v rtl/pixel_packager.v

echo "================ 10. Yosys 综合: 测光模块到 4 输入 LUT ================"
yosys -s synth/synth_lut4.ys

echo "================ 11. 测光网表锁存器 / 组合深度核查 ================"
python3 synth/check_depth.py

echo "================ 12. Yosys 综合: 打包器到 4 输入 LUT ================"
yosys -s synth/synth_packager.ys

echo "================ 13. 打包器网表锁存器 / 组合深度核查 ================"
python3 synth/check_depth.py synth/pixel_packager_lut4.json pixel_packager 24

echo
echo "全部检查通过(测光 + 打包器, 仿真 + 随机回归 + 综合)。"
