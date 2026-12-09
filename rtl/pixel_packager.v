//==============================================================================
// pixel_packager.v
// 钢板扫描线阵相机 · 像素打包器 (与相机共用同一像素时钟 clk)
//
// 需求对应:
//   1. 每行固定 256 个 8 位像素, 相机每拍送 1 个, 行首像素 line_start=1;
//      行间允许无空拍(背靠背)。每 256 个像素出一个包(= 每行一包)。
//   2. 整行先做游程统计: 连续相同灰度记为一个游程, 负载为两个字节
//          [长度-1] [灰度]          (长度 1..256 -> 长度减一 0..255)
//      若整行游程负载字节数 rle_bytes < 256  -> 编码方式 = RLE, 发游程字节;
//      否则(含 rle_bytes == 256 的边界行)      -> 编码方式 = RAW, 发 256 个原始像素。
//      注意判定是严格小于: 恰占 256 字节的游程行改发原始像素。
//   3. 输出为同拍字节流, 接收端始终就绪(无反压): 包内每拍 1 字节;
//      out_sop 与包首字节同拍, out_eop 与包尾字节同拍, out_enc 整包恒定
//      (2'b00=RAW, 2'b01=RLE), out_pkt_no 为按输入顺序的包序号(复位清零)。
//   4. 首字节时序: 末像素位于 E 拍, 采集在 E+1 拍收尾提交, 发送 FSM 在
//      E+2 拍送出包首字节 -> 距行末 2 拍, 满足 "原行末后 8 拍内"。
//   5. 双库 ping-pong: 行 r 写入库 r%2; 发送与下一行采集分属不同库,
//      背靠背 RAW 长包(256B) 与下一行接收恰好流水平衡。
//      每库: pix_mem 256B(原始像素) + run_mem 128×16bit=256B(游程对,
//      只存前 128 个游程; 被选中的 RLE 至多 127 个游程/254B)。
//      两库负载缓存合计 2*(256+256) = 1024B = 1 KiB。
//   6. 同步复位(rst_n=0): 清空采集/发送 FSM、包队列、输出标记与包序号,
//      未发完的包一律作废; 复位释放后必须等下一个 line_start 才重新接收。
//   7. 单一时钟 always @(posedge clk) 时序逻辑, 所有输出均为寄存器,
//      无组合锁存器; 存储全部为寄存器数组(可综合为 RAM/触发器)。
//
// 包格式(负载; 包首/包尾/编码为随字节的侧带标记):
//   RAW : 256 字节, 依次为该行 256 个灰度;
//   RLE : 2*runs 字节(<256), 依次为每游程的 (len-1, gray)。
//==============================================================================

module pixel_packager #(
    parameter integer DATA_W       = 8,
    parameter integer PIX_PER_LINE = 256,   // 每行像素数(= 每包像素数)
    parameter integer ENC_LIMIT    = 256,   // RLE 字节数严格小于此值才用游程
    parameter integer MAX_RUNS     = 128,   // run_mem 每库游程对容量(128*2=256B)
    parameter integer PKT_NO_W    = 16
) (
    input  wire                  clk,
    input  wire                  rst_n,       // 同步复位, 低有效

    // 相机像素输入(与相机共用像素时钟)
    input  wire                  pix_valid,
    input  wire [DATA_W-1:0]     pix_data,
    input  wire                  line_start,  // 行首: 与该行第一个像素同拍

    // 打包字节输出(接收端始终就绪, 无 ready/反压)
    output reg                   out_valid,   // 本拍 out_data 有效
    output reg  [DATA_W-1:0]     out_data,    // 输出字节
    output reg                   out_sop,     // 包首标记(与首字节同拍)
    output reg                   out_eop,     // 包尾标记(与末字节同拍)
    output reg  [1:0]            out_enc,     // 00=RAW 原始像素, 01=RLE 游程
    output reg  [PKT_NO_W-1:0]   out_pkt_no,  // 包序号(按输入顺序, 复位归 0)

    // 诊断: 包队列耗尽(合法 256 像素背靠背流不会发生), 粘性, 复位清除
    output reg                   ovf
);

    localparam [1:0] A_IDLE = 2'd0,   // 等待行首
                     A_RECV = 2'd1,   // 正在接收第 1..255 个后续像素
                     A_FIN  = 2'd2;   // 末像素后一拍: 写最后一个游程并提交包

    localparam [1:0] T_IDLE = 2'd0,
                     T_SEND = 2'd1;

    localparam [9:0]  PIX_PER_LINE_W = PIX_PER_LINE;   // 256
    localparam [8:0]  PIX_LAST_IDX   = PIX_PER_LINE - 1; // 255
    localparam [9:0]  ENC_LIM_W      = ENC_LIMIT;       // 256
    localparam [8:0]  MAX_RUNS_W     = MAX_RUNS;        // 128

    //--------------------------------------------------------------------------
    // 负载缓存: 两个 bank, 每 bank 一份像素区 + 一份游程对区
    //   pix_mem[b][i]  : 该行第 i 个像素 (RAW 负载)
    //   run_mem[b][r]  : 第 r 个游程 {长度-1[15:8], 灰度[7:0]} (RLE 负载)
    // 容量合计 = 2 bank * (256*8 + 128*16) bit = 8192 bit = 1 KiB
    //--------------------------------------------------------------------------
    reg [DATA_W-1:0] pix_mem [0:1][0:PIX_PER_LINE-1];
    reg [15:0]       run_mem [0:1][0:MAX_RUNS-1];

    //--------------------------------------------------------------------------
    // 采集侧寄存器
    //--------------------------------------------------------------------------
    reg [1:0]        acq_state;
    reg              row_bank;          // 当前正在采集/收尾的库
    reg              bank_ptr;          // 下一个行首分配的库(逐行交替)
    reg [8:0]        pix_idx;           // 当前像素下标(行首拍写 0, 其后 1..255)
    reg [DATA_W-1:0] run_gray;          // 当前开放游程的灰度
    reg [8:0]        run_len;           // 当前开放游程已含像素数(1..256)
    reg [8:0]        run_cnt;           // 本行已启动的游程数(1..256)
    reg [9:0]        rle_bytes;         // 已闭合游程贡献的 RLE 字节数(每游程 2B)
    reg [PKT_NO_W-1:0] pkt_cnt;         // 已提交包数(即下一个包序号)

    // 每库的包描述符(提交时写入, 发送时读取)
    reg              bank_mode [0:1];   // 0=RAW 1=RLE
    reg [9:0]        bank_len  [0:1];   // 负载字节数 RAW=256 / RLE=2*runs(<256)
    reg [PKT_NO_W-1:0] bank_pktno [0:1];

    //--------------------------------------------------------------------------
    // 2 深包队列: 按提交顺序存放 bank 号, 保证包按输入顺序送出
    //--------------------------------------------------------------------------
    reg              q_bank [0:1];
    reg [1:0]        q_count;
    reg              q_head;
    reg              q_tail;

    //--------------------------------------------------------------------------
    // 发送侧寄存器
    //--------------------------------------------------------------------------
    reg [1:0]        tx_state;
    reg              tx_bank;
    reg [9:0]        tx_idx;            // 当前发送字节下标
    reg [9:0]        tx_len;            // 本包负载字节数
    reg [1:0]        tx_enc;
    reg [PKT_NO_W-1:0] tx_pktno;

    // 闭合/收尾游程的 "长度-1" 字节: run_len 为游程最终长度(>=1),
    // 取低 8 位减 1; run_len=256 时低字节为 0, 回绕得 8'hFF 正是 255。
    wire [7:0]       run_lenm1 = run_len[7:0] - 8'd1;
    // 收尾时整行 RLE 候选字节数 = 已闭合字节 + 最后一个游程的 2 字节
    wire [9:0]       fin_total_rle = rle_bytes + 10'd2;
    wire             fin_use_rle   = (fin_total_rle < ENC_LIM_W);

    //--------------------------------------------------------------------------
    // 主时序逻辑: 采集 + 队列 + 发送全部在同一时钟块, 仅时序赋值
    //--------------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            acq_state    <= A_IDLE;
            row_bank     <= 1'b0;
            bank_ptr     <= 1'b0;
            pix_idx      <= 9'd0;
            run_gray     <= {DATA_W{1'b0}};
            run_len      <= 9'd0;
            run_cnt      <= 9'd0;
            rle_bytes    <= 10'd0;
            pkt_cnt      <= {PKT_NO_W{1'b0}};

            bank_mode[0] <= 1'b0; bank_mode[1] <= 1'b0;
            bank_len[0]  <= 10'd0; bank_len[1]  <= 10'd0;
            bank_pktno[0] <= {PKT_NO_W{1'b0}};
            bank_pktno[1] <= {PKT_NO_W{1'b0}};

            q_bank[0]    <= 1'b0; q_bank[1] <= 1'b0;
            q_count      <= 2'd0; q_head <= 1'b0; q_tail <= 1'b0;

            tx_state     <= T_IDLE;
            tx_bank      <= 1'b0;
            tx_idx       <= 10'd0;
            tx_len       <= 10'd0;
            tx_enc       <= 2'd0;
            tx_pktno     <= {PKT_NO_W{1'b0}};

            out_valid    <= 1'b0;
            out_data     <= {DATA_W{1'b0}};
            out_sop      <= 1'b0;
            out_eop      <= 1'b0;
            out_enc      <= 2'd0;
            out_pkt_no   <= {PKT_NO_W{1'b0}};

            ovf          <= 1'b0;
            // 负载存储器内容不在复位中清零: 描述符/队列已清空, 旧数据不会被发送
        end else begin
            // 输出标记默认拉低(仅发送拍置高), 避免多拍/锁存
            out_valid <= 1'b0;
            out_sop   <= 1'b0;
            out_eop   <= 1'b0;

            //==================================================================
            // 采集通道
            //==================================================================
            if (pix_valid && line_start) begin
                //--------------------------------------------------------------
                // 新行首(可能在 A_IDLE, 或背靠背时与上一行 A_FIN 同拍):
                // 若上一行还在 A_FIN, 先写其最后游程并提交队列, 再在另一库
                // 启动新行 —— 两步访问的是不同 bank 的存储器。
                //--------------------------------------------------------------
                if (acq_state == A_FIN) begin
                    if (run_cnt <= MAX_RUNS_W)
                        run_mem[row_bank][run_cnt - 1] <= {run_lenm1, run_gray};

                    bank_mode[row_bank]  <= fin_use_rle;
                    bank_len[row_bank]   <= fin_use_rle ? fin_total_rle
                                                        : PIX_PER_LINE_W;
                    bank_pktno[row_bank] <= pkt_cnt;
                    pkt_cnt              <= pkt_cnt + 1'b1;
                    if (q_count == 2'd2)
                        ovf <= 1'b1;
                    else begin
                        q_bank[q_tail] <= row_bank;
                        q_tail         <= q_tail + 1'b1;
                        q_count        <= q_count + 1'b1;
                    end
                end

                // 在 bank_ptr 指向的库启动新行(与上一行库必然不同)
                row_bank  <= bank_ptr;
                bank_ptr  <= ~bank_ptr;
                pix_mem[bank_ptr][0] <= pix_data;        // 首像素入像素缓存
                run_gray  <= pix_data;                   // 第一个游程开放
                run_len   <= 9'd1;
                run_cnt   <= 9'd1;
                rle_bytes <= 10'd0;
                pix_idx   <= 9'd1;                       // 下一个像素下标为 1
                acq_state <= A_RECV;
            end else begin
                case (acq_state)
                A_IDLE: begin
                    // 复位后/行间隙: 没有行首就忽略像素, 等下一个 line_start
                end

                A_RECV: begin
                    if (pix_valid) begin
                        // 本拍像素下标 = pix_idx (1..255)
                        pix_mem[row_bank][pix_idx] <= pix_data;

                        if (pix_data == run_gray) begin
                            // 与当前游程同灰度: 延长游程
                            run_len <= run_len + 9'd1;
                        end else begin
                            // 灰度变化: 闭合当前游程, 写游程对 {len-1, gray}
                            if (run_cnt <= MAX_RUNS_W)
                                run_mem[row_bank][run_cnt - 1]
                                    <= {run_lenm1, run_gray};
                            rle_bytes <= rle_bytes + 10'd2;
                            // 启动新游程
                            run_gray <= pix_data;
                            run_len  <= 9'd1;
                            run_cnt  <= run_cnt + 9'd1;
                        end

                        if (pix_idx == PIX_LAST_IDX) begin
                            // 第 256 个像素(下标 255)已收: 下一拍 A_FIN 收尾
                            acq_state <= A_FIN;
                        end else begin
                            pix_idx <= pix_idx + 9'd1;
                        end
                    end
                end

                A_FIN: begin
                    // 末像素后一拍(本拍无新行首): 写最后游程并提交包
                    if (run_cnt <= MAX_RUNS_W)
                        run_mem[row_bank][run_cnt - 1] <= {run_lenm1, run_gray};

                    bank_mode[row_bank]  <= fin_use_rle;
                    bank_len[row_bank]   <= fin_use_rle ? fin_total_rle
                                                        : PIX_PER_LINE_W;
                    bank_pktno[row_bank] <= pkt_cnt;
                    pkt_cnt              <= pkt_cnt + 1'b1;
                    if (q_count == 2'd2)
                        ovf <= 1'b1;
                    else begin
                        q_bank[q_tail] <= row_bank;
                        q_tail         <= q_tail + 1'b1;
                        q_count        <= q_count + 1'b1;
                    end
                    acq_state <= A_IDLE;
                end

                default: acq_state <= A_IDLE;
                endcase
            end

            //==================================================================
            // 发送通道: 从包队列取队首, 每拍一字节, 先送包首再连续送完
            //==================================================================
            case (tx_state)
            T_IDLE: begin
                if (q_count != 2'd0) begin
                    // 弹出队首 bank(用旧 q_head 索引描述符)
                    tx_bank <= q_bank[q_head];
                    q_head  <= q_head + 1'b1;
                    q_count <= q_count - 1'b1;

                    tx_len     <= bank_len[q_bank[q_head]];
                    tx_enc     <= bank_mode[q_bank[q_head]] ? 2'd1 : 2'd0;
                    tx_pktno   <= bank_pktno[q_bank[q_head]];
                    out_enc    <= bank_mode[q_bank[q_head]] ? 2'd1 : 2'd0;
                    out_pkt_no <= bank_pktno[q_bank[q_head]];

                    // 包首字节(下标 0): RLE 取第 0 游程对高字节(len-1),
                    // RAW 取 pix_mem[0]
                    if (bank_mode[q_bank[q_head]])
                        out_data <= run_mem[q_bank[q_head]][0][15:8];
                    else
                        out_data <= pix_mem[q_bank[q_head]][0];

                    out_valid <= 1'b1;
                    out_sop   <= 1'b1;
                    out_eop   <= (bank_len[q_bank[q_head]] == 10'd1);
                    tx_idx    <= 10'd1;
                    tx_state  <= T_SEND;
                end
            end

            T_SEND: begin
                // 送 tx_idx 指向的下一字节
                if (tx_enc == 2'd1) begin
                    // RLE 字节流 = 每游程 {lenm1, gray}:
                    // 偶数字节下标取 run_mem[tx_idx/2] 高字节, 奇数取低字节
                    if (tx_idx[0] == 1'b0)
                        out_data <= run_mem[tx_bank][tx_idx[9:1]][15:8];
                    else
                        out_data <= run_mem[tx_bank][tx_idx[9:1]][7:0];
                end else begin
                    out_data <= pix_mem[tx_bank][tx_idx[7:0]];
                end

                out_valid <= 1'b1;
                out_sop   <= 1'b0;
                out_eop   <= (tx_idx == tx_len - 10'd1);
                tx_idx    <= tx_idx + 10'd1;

                if (tx_idx == tx_len - 10'd1)
                    tx_state <= T_IDLE;
            end

            default: tx_state <= T_IDLE;
            endcase
        end
    end

endmodule
