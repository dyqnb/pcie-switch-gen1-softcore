`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// tb_cfg_type1.v -- switch_cfg_type1 模块级单元测试
//
// 覆盖:
//   * 复位默认值 (含 E54 sec/sub=0, E55 0x20/0x24 禁用态 0x0000FFF0,
//     PMCSR No_Soft_Reset=1, LinkCap2=0x2)
//   * 全字段读 + pri_bus 实时只读
//   * 写白名单/掩码 (0x04 Command 0x0547, 0x1C/0x20/0x24, 0x3C, 0x44, 0x58,
//     0x60, 0xE0/0xE4 4KB 对齐)
//   * 字节使能 (0x18 partial BE, 0x04 byte0/byte1, 0xE0 byte/word)
//   * 只读寄存器写忽略 (0x00/0x08/0x34/0x40/0x50/0x54/0x5C/0x7C/0x80)
//   * 越界 DW>=64 读 0 写忽略
//   * 路由输出 o_pri/o_sec/o_sub/o_mb/o_ml/o_w0/o_w1
//   * rst_n 复位后所有可写字段恢复默认 (冷重启独立复位)
//-----------------------------------------------------------------------------
module tb_cfg_type1;
    reg clk = 1'b0;
    always #4 clk = ~clk;

    reg        rst_n = 1'b0;
    reg [7:0]  pri_bus = 8'h00;
    reg        acc_vld = 1'b0;
    reg        acc_wr = 1'b0;
    reg [9:0]  acc_off = 10'd0;
    reg [31:0] acc_wdata = 32'd0;
    reg [3:0]  acc_be = 4'hF;
    wire [31:0] acc_rdata;
    wire [7:0] o_pri, o_sec, o_sub;
    wire [11:0] o_mb, o_ml;
    wire [31:0] o_w0, o_w1;

    switch_cfg_type1 #(
        .DEVICE_ID(16'h8011), .REV_ID(8'h01),
        .DEV_NUM(3'd0), .PORT_TYPE(4'h5),
        .WIN0_DEF(32'hDFB0_0000), .WIN1_DEF(32'hDFB0_1000)
    ) dut (
        .clk(clk), .rst_n(rst_n), .pri_bus(pri_bus),
        .acc_vld(acc_vld), .acc_wr(acc_wr), .acc_off(acc_off),
        .acc_wdata(acc_wdata), .acc_be(acc_be), .acc_rdata(acc_rdata),
        .o_pri(o_pri), .o_sec(o_sec), .o_sub(o_sub),
        .o_mb(o_mb), .o_ml(o_ml), .o_w0(o_w0), .o_w1(o_w1)
    );

    integer errors = 0;
    task fail(input [511:0] msg);
        begin
            errors = errors + 1;
            $display("[%0t] FAIL: %0s", $time, msg);
        end
    endtask

    task chk32(input [31:0] g, input [31:0] e, input [511:0] nm);
        begin
            if (g !== e) begin
                errors = errors + 1;
                $display("[%0t] FAIL %0s: got %08x exp %08x", $time, nm, g, e);
            end
        end
    endtask

    task rd(input [9:0] off, output [31:0] val);
        begin
            @(negedge clk); acc_off = off; acc_vld = 1'b0;
            @(posedge clk);
            @(negedge clk); val = acc_rdata;
        end
    endtask

    task wr(input [9:0] off, input [31:0] wd, input [3:0] be);
        begin
            @(negedge clk);
            acc_vld = 1'b1; acc_wr = 1'b1; acc_off = off; acc_wdata = wd; acc_be = be;
            @(posedge clk);
            @(negedge clk);
            acc_vld = 1'b0; acc_wr = 1'b0;
        end
    endtask

    task rdchk(input [9:0] off, input [31:0] exp, input [511:0] nm);
        reg [31:0] v;
        begin
            rd(off, v);
            chk32(v, exp, nm);
        end
    endtask

    reg [31:0] v;

    initial begin
        $display("==== tb_cfg_type1 ====");
        repeat (6) @(negedge clk);
        rst_n = 1'b1;
        repeat (4) @(negedge clk);

        // ---- 1) 复位默认值 ----
        $display("[1] 复位默认值");
        rdchk(10'd0,  32'h8011_10EE, "0x00");
        rdchk(10'd1,  32'h0010_0000, "0x04");
        rdchk(10'd2,  32'h0604_0001, "0x08");
        rdchk(10'd3,  32'h0001_0000, "0x0C");
        rdchk(10'd6,  32'h0000_0000, "0x18");
        rdchk(10'd7,  32'h0000_00F0, "0x1C");
        rdchk(10'd8,  32'h0000_FFF0, "0x20");
        rdchk(10'd9,  32'h0000_FFF0, "0x24");
        rdchk(10'd13, 32'h0000_0040, "0x34");
        rdchk(10'd15, 32'h0000_0100, "0x3C");
        rdchk(10'd16, 32'h0003_5001, "0x40");
        rdchk(10'd17, 32'h0000_0008, "0x44");
        rdchk(10'd20, 32'h0052_0010, "0x50");
        rdchk(10'd21, 32'h0000_8000, "0x54");
        rdchk(10'd22, 32'h0000_2810, "0x58");
        rdchk(10'd23, 32'h0000_0011, "0x5C");
        rdchk(10'd24, 32'h0011_0000, "0x60");
        rdchk(10'd31, 32'h0000_0002, "0x7C");
        rdchk(10'd32, 32'h0000_0001, "0x80");
        rdchk(10'd56, 32'hDFB0_0000, "0xE0");
        rdchk(10'd57, 32'hDFB0_1000, "0xE4");

        // pri_bus 实时只读
        pri_bus = 8'h07;
        rdchk(10'd6, 32'h0000_0007, "0x18 pri live");
        pri_bus = 8'h00;

        // ---- 2) 越界读 0 / 写忽略 ----
        $display("[2] 越界 DW>=64 读 0 写忽略");
        wr(10'd64, 32'hFFFF_FFFF, 4'hF);
        wr(10'd200, 32'h1234_5678, 4'hF);
        rdchk(10'd64, 32'h0, "0x100 read 0");
        rdchk(10'd200, 32'h0, "0x320 read 0");
        rdchk(10'd0, 32'h8011_10EE, "0x00 unaffected");

        // ---- 3) Command 掩码与字节使能 ----
        $display("[3] Command 0x0547 掩码 + 字节写");
        wr(10'd1, 32'hFFFF_FFFF, 4'hF);
        rdchk(10'd1, 32'h0010_0547, "0x04 mask 0547");
        wr(10'd1, 32'h0000_0000, 4'h1);
        rdchk(10'd1, 32'h0010_0500, "0x04 byte0 clr");
        wr(10'd1, 32'h0000_0047, 4'h1);
        rdchk(10'd1, 32'h0010_0547, "0x04 byte0 set");
        wr(10'd1, 32'h0000_0000, 4'h2);
        rdchk(10'd1, 32'h0010_0047, "0x04 byte1 clr");

        // ---- 4) 0x18 byte/word + 0x0C/0x3C/0x44 ----
        $display("[4] 0x18/0x0C/0x3C/0x44 字节写");
        wr(10'd6, 32'h0003_0100, 4'hF);
        rdchk(10'd6, 32'h0003_0100, "0x18 full");
        wr(10'd6, 32'h0000_AA00, 4'h2);
        rdchk(10'd6, 32'h0003_AA00, "0x18 BE2 sec");
        wr(10'd6, 32'h0055_0000, 4'h4);
        rdchk(10'd6, 32'h0055_AA00, "0x18 BE4 sub");
        wr(10'd6, 32'hFFFF_FFFF, 4'h1);   // pri 只读
        rdchk(10'd6, 32'h0055_AA00, "0x18 pri RO");
        wr(10'd6, 32'h0003_0100, 4'hF);

        wr(10'd3, 32'hFFFF_FF40, 4'h1);
        rdchk(10'd3, 32'h0001_0040, "0x0C cl");
        wr(10'd15, 32'hFFFF_FF0B, 4'hF);
        rdchk(10'd15, 32'h0000_010B, "0x3C intline");
        wr(10'd17, 32'hFFFF_FF01, 4'h1);
        rdchk(10'd17, 32'h0000_0009, "0x44 D1");
        wr(10'd17, 32'hFFFF_FF02, 4'h1);
        rdchk(10'd17, 32'h0000_000A, "0x44 D2");
        wr(10'd17, 32'hFFFF_FF00, 4'h1);
        rdchk(10'd17, 32'h0000_0008, "0x44 D0");

        // ---- 5) 0x1C/0x20/0x24 掩码 + 输出 ----
        $display("[5] 0x1C/0x20/0x24 掩码");
        wr(10'd7, 32'hFFFF_FFFF, 4'hF);
        rdchk(10'd7, 32'h0000_F0F0, "0x1C mask F0F0");
        wr(10'd8, 32'h0000_FFF0, 4'hF);
        rdchk(10'd8, 32'h0000_FFF0, "0x20 restore");
        wr(10'd8, 32'hFFFF_FFFF, 4'hF);
        rdchk(10'd8, 32'hFFF0_FFF0, "0x20 mask");
        wr(10'd8, 32'h0000_FFF0, 4'hF);
        wr(10'd9, 32'hFFFF_FFFF, 4'hF);
        rdchk(10'd9, 32'hFFF0_FFF0, "0x24 mask");
        wr(10'd9, 32'h0000_FFF0, 4'hF);

        // ---- 6) DevCtl/LinkCtl ----
        $display("[6] DevCtl 0x58 / LinkCtl 0x60 掩码");
        wr(10'd22, 32'hFFFF_FFFF, 4'hF);
        rdchk(10'd22, 32'h0000_7CFF, "0x58 mask 7CFF");
        wr(10'd24, 32'hFFFF_FFFF, 4'hF);
        rdchk(10'd24, 32'h0011_00C8, "0x60 mask C8");

        // ---- 7) 只读寄存器 ----
        $display("[7] 只读寄存器写忽略");
        wr(10'd0,  32'hFFFF_FFFF, 4'hF); rdchk(10'd0,  32'h8011_10EE, "0x00 RO");
        wr(10'd2,  32'hFFFF_FFFF, 4'hF); rdchk(10'd2,  32'h0604_0001, "0x08 RO");
        wr(10'd13, 32'hFFFF_FFFF, 4'hF); rdchk(10'd13, 32'h0000_0040, "0x34 RO");
        wr(10'd16, 32'hFFFF_FFFF, 4'hF); rdchk(10'd16, 32'h0003_5001, "0x40 RO");
        wr(10'd20, 32'hFFFF_FFFF, 4'hF); rdchk(10'd20, 32'h0052_0010, "0x50 RO");
        wr(10'd21, 32'hFFFF_FFFF, 4'hF); rdchk(10'd21, 32'h0000_8000, "0x54 RO");
        wr(10'd23, 32'hFFFF_FFFF, 4'hF); rdchk(10'd23, 32'h0000_0011, "0x5C RO");
        wr(10'd31, 32'hFFFF_FFFF, 4'hF); rdchk(10'd31, 32'h0000_0002, "0x7C RO");
        wr(10'd32, 32'hFFFF_FFFF, 4'hF); rdchk(10'd32, 32'h0000_0001, "0x80 RO");

        // ---- 8) WIN0/WIN1 4KB 对齐 + 字节写 ----
        $display("[8] WIN0/WIN1 4KB 对齐 + 字节使能");
        wr(10'd56, 32'h1234_5678, 4'hF);
        rdchk(10'd56, 32'h1234_5000, "0xE0 align");
        wr(10'd56, 32'h0000_00FF, 4'h1);
        rdchk(10'd56, 32'h1234_5000, "0xE0 byte0 forced 0");
        wr(10'd56, 32'h0000_AB00, 4'h2);
        rdchk(10'd56, 32'h1234_A000, "0xE0 byte1 mask F0");
        wr(10'd56, 32'h3000_0000, 4'hF);
        rdchk(10'd56, 32'h3000_0000, "0xE0 base");
        rdchk(10'd58, 0, "0xE8 distinct");
        wr(10'd57, 32'h3000_0FFF, 4'hF);
        rdchk(10'd58, 1, "0xE8 conflict after alignment");
        wr(10'd58, 0, 4'hF);
        rdchk(10'd58, 1, "0xE8 read only");
        wr(10'd57, 32'h8765_4321, 4'hF);
        rdchk(10'd58, 0, "0xE8 conflict resolved");
        rdchk(10'd57, 32'h8765_4000, "0xE4 align");

        // ---- 9) 路由输出 ----
        $display("[9] 路由输出");
        pri_bus = 8'h05;
        @(posedge clk); @(negedge clk);
        if (o_pri !== 8'h05) fail("o_pri live mismatch");
        if (o_sec !== 8'h01) fail("o_sec mismatch");
        if (o_sub !== 8'h03) fail("o_sub mismatch");
        if (o_mb !== 12'hFFF || o_ml !== 12'h000) fail("o_mb/o_ml mismatch");
        if (o_w0 !== 32'h3000_0000 || o_w1 !== 32'h8765_4000) fail("o_w0/o_w1 mismatch");

        // ---- 10) 复位 ----
        $display("[10] rst_n 复位可写字段");
        @(negedge clk); rst_n = 1'b0;
        repeat (4) @(negedge clk);
        rst_n = 1'b1;
        pri_bus = 8'h00;
        repeat (4) @(negedge clk);
        rdchk(10'd1,  32'h0010_0000, "rst 0x04");
        rdchk(10'd3,  32'h0001_0000, "rst 0x0C");
        rdchk(10'd6,  32'h0000_0000, "rst 0x18");
        rdchk(10'd7,  32'h0000_00F0, "rst 0x1C");
        rdchk(10'd8,  32'h0000_FFF0, "rst 0x20");
        rdchk(10'd9,  32'h0000_FFF0, "rst 0x24");
        rdchk(10'd15, 32'h0000_0100, "rst 0x3C");
        rdchk(10'd17, 32'h0000_0008, "rst 0x44");
        rdchk(10'd22, 32'h0000_2810, "rst 0x58");
        rdchk(10'd24, 32'h0011_0000, "rst 0x60");
        rdchk(10'd56, 32'hDFB0_0000, "rst 0xE0");
        rdchk(10'd57, 32'hDFB0_1000, "rst 0xE4");
        if (o_w0 !== 32'hDFB0_0000 || o_w1 !== 32'hDFB0_1000)
            fail("rst o_w0/o_w1 mismatch");

        repeat (4) @(negedge clk);
        if (errors == 0)
            $display("SIM_RESULT: PASS cfg_type1 (reset/wl/be/ro/range/route/rst)");
        else
            $display("SIM_RESULT: FAIL cfg_type1 (%0d errors)", errors);
        $finish;
    end
endmodule
