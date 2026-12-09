//==============================================================================
// steel_scan_top.v
// 钢板扫描质检板集成顶层(演示用): 同一相机像素时钟/像素接口同时供给
//   - light_meter   : 原线阵相机测光模块(高 5 位 32 档直方图, 第128/244 名
//                     分位回报), 接口与回报时限(行末后 8 拍内)完全照旧;
//   - pixel_packager: 新增像素打包器, 每 256 像素一包, RAW/RLE 自适应,
//                     字节流送质检板复查(包首/包尾/编码侧带标记)。
// 两个模块互不阻塞: 测光走直方图+作业 FIFO, 打包走双库缓存+发送队列,
// 共享 clk/rst_n 与相机输入, 无任何相互依赖。
//==============================================================================

module steel_scan_top #(
    parameter integer LINE_W    = 16,
    parameter integer PKT_NO_W  = 16
) (
    input  wire                  clk,         // 与相机共用的像素时钟
    input  wire                  rst_n,        // 同步复位, 低有效

    // 相机逐像素接口(每拍一个像素, 行首同拍 line_start)
    input  wire                  cam_valid,
    input  wire [7:0]            cam_pixel,
    input  wire                  cam_line_start,

    // ---- 原测光回报接口(照旧) ----
    output wire                  meter_rvalid,
    output wire [LINE_W-1:0]     meter_line_no,
    output wire [4:0]            meter_bin128,
    output wire [4:0]            meter_bin244,

    // ---- 新增打包字节流(去质检板) ----
    output wire                  pack_valid,
    output wire [7:0]            pack_data,
    output wire                  pack_sop,
    output wire                  pack_eop,
    output wire [1:0]            pack_enc,     // 00=RAW 01=RLE
    output wire [PKT_NO_W-1:0]   pack_pkt_no,
    output wire                  pack_ovf
);

    light_meter #(
        .LINE_W(LINE_W)
    ) u_light_meter (
        .clk(clk),
        .rst_n(rst_n),
        .valid(cam_valid),
        .pixel(cam_pixel),
        .line_start(cam_line_start),
        .rvalid(meter_rvalid),
        .r_line_no(meter_line_no),
        .r_bin1(meter_bin128),
        .r_bin2(meter_bin244)
    );

    pixel_packager #(
        .PKT_NO_W(PKT_NO_W)
    ) u_pixel_packager (
        .clk(clk),
        .rst_n(rst_n),
        .pix_valid(cam_valid),
        .pix_data(cam_pixel),
        .line_start(cam_line_start),
        .out_valid(pack_valid),
        .out_data(pack_data),
        .out_sop(pack_sop),
        .out_eop(pack_eop),
        .out_enc(pack_enc),
        .out_pkt_no(pack_pkt_no),
        .ovf(pack_ovf)
    );

endmodule
