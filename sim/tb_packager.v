//==============================================================================
// tb_packager.v
// pixel_packager 的 Icarus Verilog 仿真 testbench
// 激励由 run_packager.py 生成的 pack_stim_current.vh 提供
// (数组 cyc_pixel/cyc_valid/cyc_start/cyc_rst_n, 与测光 TB 同 schema)。
// 每个激励拍在上升沿被 DUT 采样, 沿后 #1 逐拍写 trace CSV。
//==============================================================================
`timescale 1ns/1ps

`include "pack_stim_current_macros.vh"

module tb_packager;
    reg         clk = 0;
    reg         rst_n;
    reg         valid;
    reg [7:0]   pixel;
    reg         line_start;

    wire        out_valid;
    wire [7:0]  out_data;
    wire        out_sop;
    wire        out_eop;
    wire [1:0]  out_enc;
    wire [15:0] out_pkt_no;
    wire        ovf;

    pixel_packager dut (
        .clk(clk), .rst_n(rst_n),
        .pix_valid(valid), .pix_data(pixel), .line_start(line_start),
        .out_valid(out_valid), .out_data(out_data),
        .out_sop(out_sop), .out_eop(out_eop),
        .out_enc(out_enc), .out_pkt_no(out_pkt_no),
        .ovf(ovf)
    );

    always #5 clk = ~clk;   // 100 MHz, 与相机像素时钟同源同频

    `include "pack_stim_current.vh"

    integer fd, k, tc;
    initial begin
        fd = $fopen(`TRACE_FILE, "w");
        if (fd == 0) begin
            $display("ERROR: cannot open trace file");
            $finish;
        end
        $fdisplay(fd, "cycle,rst_n,valid,line_start,pixel,out_valid,out_data,out_sop,out_eop,out_enc,out_pkt_no,ovf");

        // 初始同步复位 + 等待(不计入 trace cycle)
        rst_n = 1'b0; valid = 1'b0; line_start = 1'b0; pixel = 8'd0;
        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        tc = 0;
        for (k = 0; k < `N_CYC; k = k + 1) begin
            @(negedge clk);
            valid      = cyc_valid[k];
            line_start = cyc_start[k];
            pixel      = cyc_pixel[k];
            rst_n      = cyc_rst_n[k];
            @(posedge clk);
            #1;
            $fdisplay(fd, "%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d",
                      tc, rst_n, valid, line_start, pixel,
                      out_valid, out_data, out_sop, out_eop,
                      out_enc, out_pkt_no, ovf);
            tc = tc + 1;
        end

        // 收尾观察拍(与 pack_model.TAIL_CYC 一致)
        repeat (16) begin
            @(negedge clk);
            valid = 1'b0; line_start = 1'b0; rst_n = 1'b1;
            @(posedge clk); #1;
            $fdisplay(fd, "%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d",
                      tc, rst_n, valid, line_start, pixel,
                      out_valid, out_data, out_sop, out_eop,
                      out_enc, out_pkt_no, ovf);
            tc = tc + 1;
        end

        $fclose(fd);
        $finish;
    end
endmodule
