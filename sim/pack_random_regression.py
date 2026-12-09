#!/usr/bin/env python3
"""pixel_packager 随机化回归: 多种分布行 + 背靠背 + 随机间隔 + 发包途中复位。

用法: python3 sim/pack_random_regression.py [seed ...]
默认跑一组固定种子。每个种子都要求:
  - RTL trace 与周期精确模型逐拍一致;
  - 所有完整包解码灰度与源行一致, 编码/字节数符合严格 <256 判定;
  - 首字节距行末 1..8 拍; ovf 恒 0;
  - 复位段后包序号重新从 0, 被截断包均为无 EOP 残包。
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pack_scenarios import build_pack_random  # noqa: E402
from run_packager import run_scenario  # noqa: E402

DEFAULT_SEEDS = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 42, 100, 20261208, 20261209]


def main():
    seeds = [int(x) for x in sys.argv[1:]] or DEFAULT_SEEDS
    fail = 0
    for seed in seeds:
        sc = build_pack_random(seed)
        try:
            res = run_scenario(sc, tag="pack_random_regression")
        except Exception as exc:  # 编译/仿真异常也算失败
            print(f"seed={seed} ERROR: {exc}")
            fail += 1
            continue
        n_pkt = len(res["packets"])
        n_part = len(res["unfinished"])
        status = "PASS" if res["pass"] else "FAIL"
        print(f"seed={seed:>10} cycles={res['n_cycles']:5d} complete={n_pkt:2d} "
              f"partial={n_part} model_match={res['model_match']} -> {status}")
        if not res["pass"]:
            fail += 1
            for e in res["errors"][:15]:
                print("   ERROR:", e)
    if fail:
        print(f"\n{fail} 个种子失败")
        sys.exit(1)
    print(f"\n全部 {len(seeds)} 个种子通过。")


if __name__ == "__main__":
    main()
