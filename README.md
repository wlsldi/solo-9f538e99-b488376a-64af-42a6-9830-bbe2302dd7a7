# 钢板扫描质检板 · 线阵相机测光 + 像素打包仿真演示

模拟线阵相机扫过金属板时逐像素输入，仓库内包含两个共用同一像素时钟、
互不阻塞的可综合 Verilog 模块，并用 **Icarus Verilog** 逐拍仿真、
**Flask** 页面逐拍观察、**Yosys** 综合到 4 输入 LUT 核查无锁存器与组合深度：

1. **`rtl/light_meter.v` 测光模块（原有功能，接口与回报时限照旧）**：
   每行 256 个 8 位像素，高 5 位分 32 档统计直方图，回报第 128/244 名所在档，
   末像素后 8 拍内单拍上报。页面 `/`。
2. **`rtl/pixel_packager.v` 像素打包器（本次新增）**：
   每 256 个像素出一包，标明包首/包尾/编码方式；相同灰度按
   `[长度−1, 灰度]` 两字节游程编码，整行游程字节数 **严格少于 256** 才用游程，
   否则发 256 个原始像素；背靠背行间无空拍、包按序送出、首字节行末后 2 拍送达；
   像素+编码负载缓存双库合计 **恰好 1 KiB**，同步复位作废未发完的包。
   页面 `/pack`。
3. **`rtl/steel_scan_top.v` 集成顶层**：同一相机接口同时挂测光模块与打包器，
   演示质检板上"测光控光 + 扫描图打包留档复查"并存。

## 目录结构

```
rtl/light_meter.v          测光模块（单时钟、同步复位、可综合；本次未改动其接口/时序）
rtl/pixel_packager.v       【新增】像素打包器（RAW/RLE 自适应、双库 1KiB、包队列）
rtl/steel_scan_top.v       【新增】测光 + 打包器集成顶层（共用相机像素时钟）
sim/scenarios.py           测光软件参考模型 + 两组测光样例激励
sim/tb_light_meter.v       测光 Icarus testbench，逐拍写 trace.csv
sim/run_sim.py             测光编译/仿真/核对（连续行、行中复位）
sim/random_regression.py   测光随机回归（多种子）
sim/pack_model.py          【新增】打包器编解码 + 周期精确参考模型 + trace 分组/核对
sim/pack_scenarios.py      【新增】打包器样例：四行连续 / 发包途中复位 / 随机
sim/tb_packager.v          【新增】打包器 Icarus testbench（包界/字节/标记逐拍 trace）
sim/run_packager.py        【新增】打包器编译/仿真/逐拍核对（可被 Web 导入）
sim/pack_random_regression.py 【新增】打包器 14 种子随机回归（含多段复位）
synth/synth_lut4.ys        测光 Yosys 综合脚本（synth + abc -lut 4 + latch 断言）
synth/synth_packager.ys    【新增】打包器 Yosys 综合脚本（同样 latch 断言）
synth/check_depth.py       LUT 网表无锁存器 / 最长组合级数核查（已参数化，默认测光）
web/app.py                 Flask 后端：/ 测光 API，/pack 打包器 API
web/templates/index.html   测光逐拍页面（头部有 /pack 入口）
web/templates/packager.html 【新增】打包器页面：时间线/包卡片/灰度还原/逐拍波形
Dockerfile, docker-compose.yml   一键容器化（iverilog + yosys + flask，两个页面）
run_all_checks.sh          一键跑全部测光 + 打包器仿真/随机回归/综合检查
```

---

## 一、像素打包器 `pixel_packager` 规格

### 接口（与相机共用 `clk` 像素时钟，同步低有效复位 `rst_n`）

| 方向 | 信号 | 含义 |
|---|---|---|
| 输入 | `pix_valid` / `pix_data[7:0]` / `line_start` | 相机每拍一个像素；`line_start` 与每行首像素同拍；行间可无空拍 |
| 输出 | `out_valid` / `out_data[7:0]` | 打包字节流；接收端始终就绪，**无 ready/反压**，包内每拍 1 字节 |
| 输出 | `out_sop` | 包首标记，与该包首字节同拍 |
| 输出 | `out_eop` | 包尾标记，与该包尾字节同拍 |
| 输出 | `out_enc[1:0]` | 编码方式，整包恒定：`2'b00`=RAW，`2'b01`=RLE |
| 输出 | `out_pkt_no[15:0]` | 包序号，按输入顺序从 0 递增，同步复位清零 |
| 输出 | `ovf` | 包队列/双库耗尽粘性诊断（合法 256 像素背靠背流恒为 0），复位清除 |

### 包负载格式（包首/包尾/编码为随字节的侧带标记）

- **RAW（`out_enc=0`）**：256 字节，依次为该行 256 个灰度。
- **RLE（`out_enc=1`）**：若干个两字节游程 `[长度−1][灰度]`；
  `长度−1` 为 8 位，游程长度 1..256（整行 256 像素，合法）。
- **编码判定（整行级，严格边界）**：先统计整行游程，RLE 候选字节数
  `rle_bytes = 2 × 游程数`；仅当 `rle_bytes < 256` 时发 RLE，
  否则（**包括 `rle_bytes == 256` 的边界行**）发 RAW 256 字节。
  判定比较器为 `total_rle < ENC_LIMIT`，不是 `<=`。

题目指定的四行连续样例 `pack_demo`（`sim/pack_scenarios.py`）：

| # | 行 | 像素构成 | 游程数 | RLE 候选 | 实际编码 | 负载 |
|---|---|---|---|---|---|---|
| 1 | 渐变行 A | `0,1,…,255` 平滑渐变 | 256 | 512 B | **RAW** | 256 B |
| 2 | 渐变行 B | `(i//8)*8`，32 级×8 像素阶梯 | 32 | 64 B | **RLE** | 64 B（32 对） |
| 3 | 平整行 | 整行 `0xAA`（重复灰度占满整行） | 1 | 2 B | **RLE** | `[255,0xAA]` 2 B |
| 4 | 边界行 | `k//2`：灰度 0..127 各重复 2 次 | 128 | **256 B** | **RAW**（等号不满足 `<256`） | 256 B |

`pack_reset_midpkt` 样例：复位前先完整发出一个平整 RLE 小包（包 #0），
随后一个 `0..255` 渐变 RAW 长包在送出 65 字节（cycle 535..599）后，
于 cycle 600/601 被同步复位拉低截断（残包无 EOP）；复位释放后等新行首，
再连续收平整行 `0x33` 与 16 级阶梯行，包序号重新从 0（#0、#1）。

### 时序

末像素位于 `E` 拍（trace 中该行第 256 个有效像素）：

- `E` 拍：收第 256 像素，采集 FSM 转 `A_FIN`；
- `E+1` 拍（`A_FIN`）：写最后一个游程对、按严格边界判定编码、把 bank 号压入 2 深包队列；
  若下一行背靠背行首恰在该拍（`E+1`），则同拍在**另一库**启动新行；
- `E+2` 拍：发送 FSM 弹出队首，输出包首字节并置 `out_sop/out_enc/out_pkt_no`。

实测每个包首字节距行末均为 **2 拍**（规格上限 8 拍）。包内连续每拍一字节，
RAW 256B 包占用 `E+2 .. E+257`；背靠背下一行末恰在 `E+256`、其收尾在 `E+257`，
与上一包最后字节同拍但访问**不同 bank / 不同地址**，ping-pong 流水平衡。

### 微结构与 1 KiB 缓存账

- **双 bank ping-pong**：第 `r` 行写入库 `r%2`，每行开始逐行交替；
  发送侧从 2 深包队列按提交顺序取 bank，保证包按输入顺序送出。
- 每 bank 两份负载存储：
  - `pix_mem[0:255]`：256×8 bit = **256 B** 原始像素（RAW 负载）；
  - `run_mem[0:127]`：128×16 bit = **256 B** 游程对 `{长度−1, 灰度}`
    （只存前 128 个游程；被选中的 RLE 至多 127 游程/254 B，边界 128 游程行走 RAW）。
- 两库合计 `2 × (256 + 256) = 1024 B = 1 KiB`，满足"像素和编码的负载缓存合计最多 1 KiB"。
- 采集 FSM（`A_IDLE/A_RECV/A_FIN`）与发送 FSM（`T_IDLE/T_SEND`）在同一
  `always @(posedge clk)` 内；所有输出为寄存器且每拍有默认赋值，
  存储全部为寄存器数组，**综合无锁存器**。复位清空 FSM/队列/描述符/输出/序号，
  负载存储器内容不必清零（描述符与队列已空，旧数据不会被发送）。

### 仿真核对（机器可验）

- `sim/pack_model.py` 含独立功能编解码器与一个**逐拍翻译 RTL FSM 时序**的周期模型；
  `sim/run_packager.py` 编译 `tb_packager.v + pixel_packager.v` 后：
  1. RTL trace 与周期模型**逐拍 12 列完全一致**；
  2. 按 SOP..EOP 分组，校验标记对齐、编码整包恒定、字节数/包序/`pkt_no`；
  3. 每个完整包用 `[len−1,gray]` 或 RAW 解码出 256 灰度，与源行逐像素一致，
     编码/字节数符合严格 `<256` 判定；
  4. 每个 SOP 距最近前序行末 1..8 拍（实测 2）；`ovf` 恒 0；
  5. 复位段感知核对：残包末字节早于复位段、复位拍 `out_valid=0`、
     每个复位段后首个完整包序号归 0。
- `sim/pack_random_regression.py` 14 个种子（均匀/两电平/聚簇/阶梯/平整/边界行，
  背靠背 + 随机间隔 + 单/多段发包途中复位）全部 **PASS**。

### 综合实测（本机 Debian 12，Icarus 11.0 / Yosys 0.23，`abc -lut 4`）

`yosys -s synth/synth_packager.ys` + `python3 synth/check_depth.py synth/pixel_packager_lut4.json pixel_packager 24`：

- 锁存器 **0 个**（综合脚本 `select -assert-count 0 t:$_DLATCH_*` 通过，网表无 `DLATCH`）；
- LUT4 单元 **7953**，时序单元 **8363**（其中 8192 个 DFF 即 1 KiB 负载缓存，其余为控制）；
- 最长纯组合路径 **10 级 LUT**（限制 ≤ 24），`RESULT: PASS`。

> 说明：通用 Yosys 流程把小容量异步读存储映射为触发器数组；上 FPGA 时同一数组
> 可由厂商工具推断为分布式 RAM/Block RAM，容量账仍为 1 KiB。

---

## 二、原测光模块（保持不变）

- 每行 `256` 个 8 位像素，每拍收一个，行首像素 `line_start=1`。
- 取像素高 **5 位**（`pixel[7:3]`）分成 `0..31` 共 32 个亮度档，逐像素累计直方图。
- 求从暗到亮第 **128**、第 **244** 个像素所在档（`r_bin1/r_bin2`）。
- 末像素收完后 **8 拍内**以单拍 `rvalid` 脉冲上报 `{行号, 第128档, 第244档}`，每行一次；
  实测末像素后第 **6 拍**上报。下一行可紧接前一行：双直方图库 ping-pong + 自包含作业 FIFO。
- 同步复位（`rst_n=0`）：丢弃残行与 FIFO 中待发回报，行号归零，等新行首再收。
- 实测：两组固定样例 PASS；13 个随机种子全部 PASS；
  Yosys `abc -lut 4` 后锁存器 0、LUT4 **3177**、时序单元 2241、最长路径 **16 级**（≤24）。

## 三、运行

### Docker Compose（推荐，网页含两个页面）

```bash
docker compose up --build
# 测光页面:   http://localhost:8000/
# 打包器页面: http://localhost:8000/pack   (打开即自动仿真题目四行连续样例)
```

镜像内装齐 `iverilog / yosys / python3-flask`；Flask 后端在每次点"交给 Icarus 仿真"
时现场编译运行 Verilog，返回逐拍 JSON 与核对结论。打包器页面可：

- 选择 **四行连续** / **发包途中复位** / **随机混合** 样例；
- 播放/单步/拖动节拍/跳到下一包首/跳到复位拍；
- 在"当前节拍"看输入像素灰度与输出字节（十进制+十六进制+灰度色块）及 SOP/EOP/enc/pkt_no；
- 时间线显示输入行跨度、RAW/RLE 包跨度、复位段与播放头，点击任意段跳转；
- "本样例输入行"画出每条源行灰度条与编码判定；
- "按包查看"给出编码徽章、字节数、SOP/EOP 周期、首字节延迟、RLE 游程表
  （长度−1/游程长度/灰度）与 **256 像素还原灰度条**；复位残包以斜纹卡片展示截断字节。

### 本机直接运行（需 iverilog、yosys、flask）

```bash
pip install -r requirements.txt          # 或系统 python3-flask
python3 web/app.py                       # http://localhost:8000/  与  /pack

# 命令行全部验证
./run_all_checks.sh
```

单独跑打包器：

```bash
python3 sim/pack_scenarios.py            # 生成 runs/pack_*.stim.json
python3 sim/run_packager.py pack_demo
python3 sim/run_packager.py pack_reset_midpkt
python3 sim/pack_random_regression.py    # 14 种子
yosys -s synth/synth_packager.ys
python3 synth/check_depth.py synth/pixel_packager_lut4.json pixel_packager 24
```

## 四、本次验证总览（本机 Debian 12，Icarus 11.0 / Yosys 0.23 / Flask 3.1.3）

`./run_all_checks.sh` 13 个阶段全部退出码 0：

- 测光：`continuous` / `reset_midline` PASS；13 种子随机回归全 PASS；
  综合 0 latch、最深 16 LUT 级 PASS。
- 打包器：`pack_demo`（4 包：RAW256/RLE64/RLE2/RAW256，延迟均 2）、
  `pack_reset_midpkt`（3 完整包 + 1 个 65 字节复位残包，复位后序号归 0）、
  `pack_random` PASS；14 种子随机回归全 PASS（最多单样例 10 完整包 + 4 残包）；
  集成顶层 `steel_scan_top` 编译 elaborate 通过；
  打包器综合 0 latch、最深 10 LUT 级 PASS。
- Flask 两个页面与四个 API（测光 2 样例 + 打包器 3 样例）均经 HTTP 端到端验证 200 且核对通过。

## 五、局限 / 可后续加强

- 组合深度按"LUT 级数"单位延迟估算，未代具体 FPGA/标准单元库做真实 STA；
  上板前应以目标器件时序模型复跑 `sta`。
- 打包器队列深度固定 2（与双库对应）；合法 256 像素/拍流在 E+2 启动、
  1 字节/拍的节奏下不会溢出，`ovf` 仅作诊断；若未来允许更慢的输出或更长行，
  需加深队列/缓存并重新核算 1 KiB 预算。
- RLE 仅按"相邻同灰度"压缩，未做跨行预测/字对齐/校验和；包首包尾与编码目前为
  随字节侧带标记（符合本仿真接口），若要上实际链路可再加带内协议头/CRC。
- 未做形式化证明；关键属性（严格边界选择、保序、8 拍窗口、复位作废）目前由
  周期模型逐拍比对 + 27 个随机种子（测光 13 + 打包 14）覆盖，可用 SymbiYosys 补断言。
