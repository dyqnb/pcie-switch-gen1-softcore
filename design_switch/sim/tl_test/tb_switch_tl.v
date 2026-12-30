`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// tb_switch_tl.v -- switch 端口/矩阵 TL 级单元测试 (3 端口 + 矩阵, 无链路层)
//
//   up 端口链路侧  <-> TB 主机模型 (CfgRd0/CfgRd1/MemRd/MemWr)
//   d0/d1 端口链路侧 <-> TB EP 模型 (应答 Type0 配置/内存读, 可主动发 MSI)
//
// 覆盖:
//   T0  E54: 复位后三个桥 0x18 读回 sec/sub=0; 主机写 0x18 分配总线号
//             (up: pri0 sec1 sub3; down0: pri1 sec2 sub2; down1: pri1 sec3 sub3)
//   T1  CfgRd0 bus0 dev0            -> up 端口本地 Type1 CplD
//   T2  CfgRd1 bus1 dev0            -> down0 自身 Type1 CplD
//   T3  CfgRd1 bus2 dev0            -> down0 改写 Type0 下发 + EP CplD 回 up
//   T4  MemRd 0xDFB00000            -> down0 转发 (NP) + CplD 回 up
//   T5  MemRd 0xDFB01000            -> down1 转发
//   T6  MemRd 0xDEAD0000            -> UR Cpl 回主机
//   T7  MemWr 0xDEAD0000            -> 丢弃 (无任何输出)
//   T8  down1 EP 发 MSI (MemWr)     -> 上行到主机 (Posted)
//   T9  CfgWr1 bus1 dev1 / 0x20     -> down1 本地写 + 读回 (写白名单)
//   T10 CfgWr0 0xE0 (WIN0)          -> 路由窗口可编程
//   T11 E55: 复位默认值 (含 0x20 MemBase/Limit 禁用态 0x0000FFF0)
//   T12 E55: PMCSR 0x44 写 D0/D1/D2/D3 读回 (No_Soft_Reset=1, PowerState=wdata[1:0])
//   T13 E55: 写白名单/掩码与只读寄存器 (0x04/0x0C/0x3C/0x3E/0x58/0x5C/0x60/0x1C/0x24)
//   T14 E55: 字节/字配置写 (0x18 partial BE) 与 0x20/0xE0 字节使能
//   T15 E55: rst_n 复位后再读默认值, down 端口可写字段同样被复位
//   T16 E55: 下行 Secondary 总线非 0 devfn 配置请求返回 UR, 不转发到 EP
//   T17-T23: rc_rel 分类 / CplD 头字段 / 背靠背配置 / 反压 / 4DW 边界 / MsgD
//   T24 A1/A2: up 端口 1DW MemRd UR 全 16 种 FirstBE (3DW/4DW) 的 BC/LA/byte11
//             + Length>1DW 固定 BC=4/LA=0 边界
//   T25 B 通路 link_down: b_local 本地 Type1 配置仍可读; Cfg/MemRd 回 UR
//             (3DW 全 16 BE BC/LA); posted MemWr/Msg/Cpl/IO 丢弃无上行反馈,
//             stat_ur 只对 cfg/MemRd 增加; 恢复 link_up 后正常转发
//-----------------------------------------------------------------------------
module tb_switch_tl;
    reg         clk;
    reg         rst_n;

    // ---------------- up 端口链路侧 ----------------
    reg         u_rx_vld;
    reg  [95:0] u_rx_hdr;
    reg  [127:0]u_rx_dw;
    wire        u_ld_vld;
    wire [95:0] u_ld_hdr;
    wire [127:0]u_ld_data;
    wire [2:0]  u_ld_ndw;
    wire [1:0]  u_ld_type;
    // ---------------- down0 ----------------
    reg         a_rx_vld;
    reg  [95:0] a_rx_hdr;
    reg  [127:0]a_rx_dw;
    wire        a_ld_vld;
    wire [95:0] a_ld_hdr;
    wire [127:0]a_ld_data;
    wire [2:0]  a_ld_ndw;
    wire [1:0]  a_ld_type;
    // ---------------- down1 ----------------
    reg         b_rx_vld;
    reg  [95:0] b_rx_hdr;
    reg  [127:0]b_rx_dw;
    wire        b_ld_vld;
    wire [95:0] b_ld_hdr;
    wire [127:0]b_ld_data;
    wire [2:0]  b_ld_ndw;
    wire [1:0]  b_ld_type;
    // 链路 TX 反压控制 (仅 up 端口用于反压/FIFO 满测试)
    reg         u_ld_rdy, a_ld_rdy;
    // 各端口 link_up 可控 (down0 用于 B 通路 link_down 测试)
    reg         u_link_up, d0_link_up, d1_link_up;

    // ---------------- 端口 <-> 矩阵 ----------------
    wire        u2f_vld, u2f_rdy;
    wire [95:0] u2f_hdr;
    wire [127:0]u2f_dw;
    wire [2:0]  u2f_ndw;
    wire [1:0]  u2f_dst;
    wire        f2u_vld, f2u_rdy;
    wire [95:0] f2u_hdr;
    wire [127:0]f2u_dw;
    wire [2:0]  f2u_ndw;
    wire [1:0]  f2u_dst;

    wire        a2f_vld, a2f_rdy;
    reg         block_return;
    wire        fab_a2f_rdy;
    assign a2f_rdy = fab_a2f_rdy && !block_return;
    wire [95:0] a2f_hdr;
    wire [127:0]a2f_dw;
    wire [2:0]  a2f_ndw;
    wire [1:0]  a2f_dst;
    wire        f2a_vld, f2a_rdy;
    wire [95:0] f2a_hdr;
    wire [127:0]f2a_dw;
    wire [2:0]  f2a_ndw;
    wire [1:0]  f2a_dst;
    // down0 B 通路直注 mux (link_down 下 Msg/Cpl/IO/Posted 丢弃测试)
    reg         inj_sel, inj_vld;
    reg  [95:0] inj_hdr;
    reg  [127:0]inj_dw;
    reg  [2:0]  inj_ndw;
    wire        fab_f2a_vld, fab_f2a_rdy;
    wire [95:0] fab_f2a_hdr;
    wire [127:0]fab_f2a_dw;
    wire [2:0]  fab_f2a_ndw;
    assign f2a_vld = inj_sel ? inj_vld : fab_f2a_vld;
    assign f2a_hdr = inj_sel ? inj_hdr : fab_f2a_hdr;
    assign f2a_dw  = inj_sel ? inj_dw  : fab_f2a_dw;
    assign f2a_ndw = inj_sel ? inj_ndw : fab_f2a_ndw;
    assign fab_f2a_rdy = f2a_rdy && !inj_sel;

    wire        b2f_vld, b2f_rdy;
    wire [95:0] b2f_hdr;
    wire [127:0]b2f_dw;
    wire [2:0]  b2f_ndw;
    wire [1:0]  b2f_dst;
    wire        f2b_vld, f2b_rdy;
    wire [95:0] f2b_hdr;
    wire [127:0]f2b_dw;
    wire [2:0]  f2b_ndw;
    wire [1:0]  f2b_dst;

    // 端口 Type1 路由输出
    wire [7:0]  u_pri, u_sec, u_sub;
    wire [31:0] u_w0, u_w1;
    wire [7:0]  a_pri, a_sec, a_sub;
    wire [31:0] a_w0, a_w1;
    wire [7:0]  b_pri, b_sec, b_sub;
    wire [31:0] b_w0, b_w1;

    wire [15:0] u_ur, u_fw, a_ur, a_fw, b_ur, b_fw;

    // 信用释放元数据 (TL 消费入站 TLP 时单拍)
    wire        u_rel_vld, a_rel_vld, b_rel_vld;
    wire [1:0]  u_rel_ch,  a_rel_ch,  b_rel_ch;
    wire        u_rel_hd,  a_rel_hd,  b_rel_hd;
    wire [5:0]  u_rel_ndw, a_rel_ndw, b_rel_ndw;

    // ---------------- 采集 ----------------
    reg  [95:0]  c0_h [0:255];
    reg  [127:0] c0_d [0:255];
    reg  [2:0]   c0_n [0:255];
    reg  [1:0]   c0_t [0:255];
    reg  [95:0]  c1_h [0:31];
    reg  [127:0] c1_d [0:31];
    reg  [2:0]   c1_n [0:31];
    reg  [1:0]   c1_t [0:31];
    reg  [95:0]  c2_h [0:31];
    reg  [127:0] c2_d [0:31];
    reg  [2:0]   c2_n [0:31];
    reg  [1:0]   c2_t [0:31];
    integer      cnt0, cnt1, cnt2;
    integer      errors;
    integer      wr44_commit_cnt, wr04_commit_cnt;   // T26: down0 实际配置写提交计数

    // 测试用寄存
    reg  [95:0]  h;
    reg  [127:0] d;
    reg  [95:0]  cpl;
    reg  [3:0]   fb;
    integer      i, t, j;
    integer      b0, b1, b2, bur, bfw;

    // =====================================================================
    // 时钟 / 复位
    // =====================================================================
    initial begin clk = 1'b0; forever #2 clk = ~clk; end

    initial begin
        rst_n = 1'b0;
        u_rx_vld = 0; u_rx_hdr = 0; u_rx_dw = 0;
        a_rx_vld = 0; a_rx_hdr = 0; a_rx_dw = 0;
        b_rx_vld = 0; b_rx_hdr = 0; b_rx_dw = 0;
        cnt0 = 0; cnt1 = 0; cnt2 = 0; errors = 0;
        wr44_commit_cnt = 0; wr04_commit_cnt = 0;
        block_return = 1'b0;
        a_ld_rdy = 1'b1;
        u_ld_rdy = 1'b1;
        u_link_up = 1'b1; d0_link_up = 1'b1; d1_link_up = 1'b1;
        inj_sel = 1'b0; inj_vld = 1'b0; inj_hdr = 96'd0;
        inj_dw = 128'd0; inj_ndw = 3'd0;
        repeat (10) @(posedge clk);
        rst_n = 1'b1;
        repeat (5) @(posedge clk);
        run_tests;
        run_fault_tests;
        $display("---------------------------------------------");
        if (errors == 0) $display("SW_TL_RESULT: PASS");
        else             $display("SW_TL_RESULT: FAIL (%0d)", errors);
        $finish;
    end

    // =====================================================================
    // DUT: 3 端口 + 矩阵
    // =====================================================================
    switch_port_tl #(
        .IS_UP(1), .DEVICE_ID(16'h8011), .PORT_TYPE(4'h5),
        .PRI_BUS_DEF(8'd0),
        .WIN0_DEF(32'hDFB0_0000), .WIN1_DEF(32'hDFB0_1000)
    ) u_up (
        .clk(clk), .rst_n(rst_n), .link_up(u_link_up),
        .rx_tlp_vld(u_rx_vld), .rx_tlp_seq(12'd0), .rx_tlp_hdr(u_rx_hdr), .rx_tlp_dw(u_rx_dw),
        .ld_vld(u_ld_vld), .ld_hdr(u_ld_hdr), .ld_data(u_ld_data),
        .ld_ndw(u_ld_ndw), .ld_type(u_ld_type), .ld_rdy(u_ld_rdy),
        .rc_rel_vld(u_rel_vld), .rc_rel_ch(u_rel_ch),
        .rc_rel_has_data(u_rel_hd), .rc_rel_ndw(u_rel_ndw),
        .p2f_vld(u2f_vld), .p2f_hdr(u2f_hdr), .p2f_dw(u2f_dw), .p2f_ndw(u2f_ndw),
        .p2f_dst(u2f_dst), .p2f_rdy(u2f_rdy),
        .f2p_vld(f2u_vld), .f2p_hdr(f2u_hdr), .f2p_dw(f2u_dw), .f2p_ndw(f2u_ndw),
        .f2p_dst(f2u_dst), .f2p_rdy(f2u_rdy),
        .d0_pri(a_pri), .d0_sec(a_sec), .d0_sub(a_sub),
        .d1_pri(b_pri), .d1_sec(b_sec), .d1_sub(b_sub),
        .pri_bus(8'd0),
        .o_pri(u_pri), .o_sec(u_sec), .o_sub(u_sub), .o_w0(u_w0), .o_w1(u_w1),
        .stat_ur(u_ur), .stat_fwd(u_fw)
    );

    switch_port_tl #(
        .IS_UP(0), .DEVICE_ID(16'h8012), .PORT_TYPE(4'h6), .DEV_NUM(3'd0),
        .WIN0_DEF(32'hDFB0_0000), .WIN1_DEF(32'hDFB0_1000)
    ) u_d0 (
        .clk(clk), .rst_n(rst_n), .link_up(d0_link_up),
        .rx_tlp_vld(a_rx_vld), .rx_tlp_seq(12'd0), .rx_tlp_hdr(a_rx_hdr), .rx_tlp_dw(a_rx_dw),
        .ld_vld(a_ld_vld), .ld_hdr(a_ld_hdr), .ld_data(a_ld_data),
        .ld_ndw(a_ld_ndw), .ld_type(a_ld_type), .ld_rdy(a_ld_rdy),
        .rc_rel_vld(a_rel_vld), .rc_rel_ch(a_rel_ch),
        .rc_rel_has_data(a_rel_hd), .rc_rel_ndw(a_rel_ndw),
        .p2f_vld(a2f_vld), .p2f_hdr(a2f_hdr), .p2f_dw(a2f_dw), .p2f_ndw(a2f_ndw),
        .p2f_dst(a2f_dst), .p2f_rdy(a2f_rdy),
        .f2p_vld(f2a_vld), .f2p_hdr(f2a_hdr), .f2p_dw(f2a_dw), .f2p_ndw(f2a_ndw),
        .f2p_dst(f2a_dst), .f2p_rdy(f2a_rdy),
        .d0_pri(8'd0), .d0_sec(8'd0), .d0_sub(8'd0),
        .d1_pri(8'd0), .d1_sec(8'd0), .d1_sub(8'd0),
        .pri_bus(u_sec),
        .o_pri(a_pri), .o_sec(a_sec), .o_sub(a_sub), .o_w0(a_w0), .o_w1(a_w1),
        .stat_ur(a_ur), .stat_fwd(a_fw)
    );

    switch_port_tl #(
        .IS_UP(0), .DEVICE_ID(16'h8013), .PORT_TYPE(4'h6), .DEV_NUM(3'd1),
        .WIN0_DEF(32'hDFB0_0000), .WIN1_DEF(32'hDFB0_1000)
    ) u_d1 (
        .clk(clk), .rst_n(rst_n), .link_up(d1_link_up),
        .rx_tlp_vld(b_rx_vld), .rx_tlp_seq(12'd0), .rx_tlp_hdr(b_rx_hdr), .rx_tlp_dw(b_rx_dw),
        .ld_vld(b_ld_vld), .ld_hdr(b_ld_hdr), .ld_data(b_ld_data),
        .ld_ndw(b_ld_ndw), .ld_type(b_ld_type), .ld_rdy(1'b1),
        .rc_rel_vld(b_rel_vld), .rc_rel_ch(b_rel_ch),
        .rc_rel_has_data(b_rel_hd), .rc_rel_ndw(b_rel_ndw),
        .p2f_vld(b2f_vld), .p2f_hdr(b2f_hdr), .p2f_dw(b2f_dw), .p2f_ndw(b2f_ndw),
        .p2f_dst(b2f_dst), .p2f_rdy(b2f_rdy),
        .f2p_vld(f2b_vld), .f2p_hdr(f2b_hdr), .f2p_dw(f2b_dw), .f2p_ndw(f2b_ndw),
        .f2p_dst(f2b_dst), .f2p_rdy(f2b_rdy),
        .d0_pri(8'd0), .d0_sec(8'd0), .d0_sub(8'd0),
        .d1_pri(8'd0), .d1_sec(8'd0), .d1_sub(8'd0),
        .pri_bus(u_sec),
        .o_pri(b_pri), .o_sec(b_sec), .o_sub(b_sub), .o_w0(b_w0), .o_w1(b_w1),
        .stat_ur(b_ur), .stat_fwd(b_fw)
    );

    switch_fabric u_fab (
        .clk(clk), .rst_n(rst_n),
        .i0_vld(u2f_vld), .i0_hdr(u2f_hdr), .i0_dw(u2f_dw), .i0_ndw(u2f_ndw),
        .i0_dst(u2f_dst), .i0_rdy(u2f_rdy),
        .i1_vld(a2f_vld && !block_return), .i1_hdr(a2f_hdr), .i1_dw(a2f_dw), .i1_ndw(a2f_ndw),
        .i1_dst(a2f_dst), .i1_rdy(fab_a2f_rdy),
        .i2_vld(b2f_vld), .i2_hdr(b2f_hdr), .i2_dw(b2f_dw), .i2_ndw(b2f_ndw),
        .i2_dst(b2f_dst), .i2_rdy(b2f_rdy),
        .o0_vld(f2u_vld), .o0_hdr(f2u_hdr), .o0_dw(f2u_dw), .o0_ndw(f2u_ndw), .o0_rdy(f2u_rdy),
        .o1_vld(fab_f2a_vld), .o1_hdr(fab_f2a_hdr), .o1_dw(fab_f2a_dw), .o1_ndw(fab_f2a_ndw), .o1_rdy(fab_f2a_rdy),
        .o2_vld(f2b_vld), .o2_hdr(f2b_hdr), .o2_dw(f2b_dw), .o2_ndw(f2b_ndw), .o2_rdy(f2b_rdy)
    );

    // =====================================================================
    // 链路 TX 采集 (ld_vld && ld_rdy 握手拍) + 信用释放元数据采集
    // =====================================================================
    reg [1:0] rel_ch_log [0:255];
    reg       rel_hd_log [0:255];
    reg [5:0] rel_ndw_log[0:255];
    integer   rel_cnt = 0;
    reg [1:0] a_rel_ch_l, b_rel_ch_l;
    reg       a_rel_hd_l, b_rel_hd_l;
    reg [5:0] a_rel_ndw_l, b_rel_ndw_l;
    integer   a_rel_cnt = 0, b_rel_cnt = 0;

    always @(posedge clk) if (rst_n) begin
        if (u_ld_vld && u_ld_rdy) begin
            c0_h[cnt0] <= u_ld_hdr; c0_d[cnt0] <= u_ld_data;
            c0_n[cnt0] <= u_ld_ndw; c0_t[cnt0] <= u_ld_type;
            cnt0 <= cnt0 + 1;
        end
        if (a_ld_vld && a_ld_rdy) begin
            c1_h[cnt1] <= a_ld_hdr; c1_d[cnt1] <= a_ld_data;
            c1_n[cnt1] <= a_ld_ndw; c1_t[cnt1] <= a_ld_type;
            cnt1 <= cnt1 + 1;
        end
        if (b_ld_vld) begin
            c2_h[cnt2] <= b_ld_hdr; c2_d[cnt2] <= b_ld_data;
            c2_n[cnt2] <= b_ld_ndw; c2_t[cnt2] <= b_ld_type;
            cnt2 <= cnt2 + 1;
        end
        if (u_rel_vld) begin
            rel_ch_log[rel_cnt] <= u_rel_ch;
            rel_hd_log[rel_cnt] <= u_rel_hd;
            rel_ndw_log[rel_cnt] <= u_rel_ndw;
            rel_cnt <= rel_cnt + 1;
        end
        if (a_rel_vld) begin
            a_rel_ch_l <= a_rel_ch; a_rel_hd_l <= a_rel_hd;
            a_rel_ndw_l <= a_rel_ndw; a_rel_cnt <= a_rel_cnt + 1;
        end
        if (b_rel_vld) begin
            b_rel_ch_l <= b_rel_ch; b_rel_hd_l <= b_rel_hd;
            b_rel_ndw_l <= b_rel_ndw; b_rel_cnt <= b_rel_cnt + 1;
        end
    end

    // T26: 统计 down0 实际提交到 switch_cfg_type1 的 0x44/0x04 写次数
    always @(posedge clk) if (rst_n) begin
        if (u_d0.acc_v && u_d0.acc_wr && (u_d0.acc_off == 10'd17) && u_d0.acc_be[0])
            wr44_commit_cnt <= wr44_commit_cnt + 1;
        if (u_d0.acc_v && u_d0.acc_wr && (u_d0.acc_off == 10'd1) && (u_d0.acc_be != 4'h0))
            wr04_commit_cnt <= wr04_commit_cnt + 1;
    end

    // =====================================================================
    // 激励任务
    // =====================================================================
    task send_u; input [95:0] hh; input [127:0] dd;
        begin
            @(negedge clk); u_rx_vld = 1'b1; u_rx_hdr = hh; u_rx_dw = dd;
            @(negedge clk); u_rx_vld = 1'b0;
        end
    endtask
    task send_a; input [95:0] hh; input [127:0] dd;
        begin
            @(negedge clk); a_rx_vld = 1'b1; a_rx_hdr = hh; a_rx_dw = dd;
            @(negedge clk); a_rx_vld = 1'b0;
        end
    endtask
    task send_b; input [95:0] hh; input [127:0] dd;
        begin
            @(negedge clk); b_rx_vld = 1'b1; b_rx_hdr = hh; b_rx_dw = dd;
            @(negedge clk); b_rx_vld = 1'b0;
        end
    endtask

    // 3DW 内存请求 (含 4DW 的 ftype 也可构造, 但 M1 只测 3DW)
    task mk_mem3; input [7:0] ft; input [7:0] rb, rd, tg, fbe;
                  input [31:0] a; input [7:0] len;
        begin
            h = { a[7:0], a[15:8], a[23:16], a[31:24],
                  {4'h0, fbe[3:0]}, tg, rd, rb,
                  len, 8'h00, 8'h00, ft };
        end
    endtask

    // 4DW 内存请求: 低 32 位地址放在数据区低 DW (a_dw3/b_dw3)
    task mk_mem4; input [7:0] ft; input [7:0] rb, rd, tg, fbe;
                  input [31:0] a, hi; input [7:0] len;
        begin
            h = { hi[7:0], hi[15:8], hi[23:16], hi[31:24],
                  {4'h0, fbe[3:0]}, tg, rd, rb,
                  len, 8'h00, 8'h00, ft };
            d = {96'd0, a[7:0], a[15:8], a[23:16], a[31:24]};
        end
    endtask

    function [7:0] calc_bc_1dw;
        input [3:0] fbe;
        begin
            casez (fbe)
                4'b1??1: calc_bc_1dw = 8'd4;
                4'b01?1: calc_bc_1dw = 8'd3;
                4'b1?10: calc_bc_1dw = 8'd3;
                4'b0011: calc_bc_1dw = 8'd2;
                4'b0110: calc_bc_1dw = 8'd2;
                4'b1100: calc_bc_1dw = 8'd2;
                default: calc_bc_1dw = 8'd1;
            endcase
        end
    endfunction

    function [1:0] calc_la_lo;
        input [3:0] fbe;
        begin
            casez (fbe)
                4'b???1: calc_la_lo = 2'd0;
                4'b??10: calc_la_lo = 2'd1;
                4'b?100: calc_la_lo = 2'd2;
                4'b1000: calc_la_lo = 2'd3;
                default: calc_la_lo = 2'd0;
            endcase
        end
    endfunction

    // down0 B 通路直注 (绕过矩阵, 仅用于 link_down 下 posted 丢弃测试)
    task inj_d0; input [95:0] hh; input [127:0] dd; input [2:0] nn;
        begin
            @(negedge clk);
            while (!f2a_rdy) @(negedge clk);
            inj_sel = 1'b1; inj_vld = 1'b1; inj_hdr = hh; inj_dw = dd; inj_ndw = nn;
            @(negedge clk);
            inj_sel = 1'b0; inj_vld = 1'b0; inj_hdr = 96'd0;
            inj_dw = 128'd0; inj_ndw = 3'd0;
            if (u_d0.bst !== 3'd1) begin
                errors = errors + 1;
                $display("FAIL inj_d0 not accepted: bst=%0d", u_d0.bst);
            end
        end
    endtask

    // 3DW 配置请求 (ft: 04/44=CfgRd0/CfgWr0, 05/45=CfgRd1/CfgWr1)
    task mk_cfg; input [7:0] ft; input [7:0] rb, rd, tg, fbe;
                 input [7:0] bus, dev; input [9:0] dw; input [7:0] len;
        begin
            h = { {dw[5:0], 2'b00}, 4'h0, dw[9:6], dev, bus,
                  {4'h0, fbe[3:0]}, tg, rd, rb,
                  len, 8'h00, 8'h00, ft };
        end
    endtask

    // EP 侧 CplD 应答
    task mk_cpld; input [7:0] tg, rb, rd; input [15:0] cid; input [31:0] dat;
        begin
            cpl = {8'h00, tg, rd, rb, 8'h04, 8'h00,
                   cid[7:0], cid[15:8], 8'h01, 8'h00, 8'h00, 8'h4A};
            d   = {96'd0, dat};
        end
    endtask

    // =====================================================================
    // 等待 & 检查
    // =====================================================================
    task wait0; input integer n;
        integer k;
        begin
            k = 0;
            while ((cnt0 < n) && (k < 4000)) begin @(posedge clk); k = k + 1; end
            if (cnt0 < n) begin
                errors = errors + 1;
                $display("FAIL 超时: up 链路包数 期望>=%0d 实际 %0d", n, cnt0);
            end
        end
    endtask
    task wait1; input integer n;
        integer k;
        begin
            k = 0;
            while ((cnt1 < n) && (k < 4000)) begin @(posedge clk); k = k + 1; end
            if (cnt1 < n) begin
                errors = errors + 1;
                $display("FAIL 超时: down0 链路包数 期望>=%0d 实际 %0d", n, cnt1);
            end
        end
    endtask
    task wait2; input integer n;
        integer k;
        begin
            k = 0;
            while ((cnt2 < n) && (k < 4000)) begin @(posedge clk); k = k + 1; end
            if (cnt2 < n) begin
                errors = errors + 1;
                $display("FAIL 超时: down1 链路包数 期望>=%0d 实际 %0d", n, cnt2);
            end
        end
    endtask

    task chk8; input [8*40:1] nm; input [7:0] g, e;
        begin
            if (g !== e) begin
                errors = errors + 1;
                $display("FAIL %0s : got %02x exp %02x", nm, g, e);
            end else $display("  ok %0s = %02x", nm, g);
        end
    endtask
    task chk32; input [8*40:1] nm; input [31:0] g, e;
        begin
            if (g !== e) begin
                errors = errors + 1;
                $display("FAIL %0s : got %08x exp %08x", nm, g, e);
            end else $display("  ok %0s = %08x", nm, g);
        end
    endtask
    task chki; input [8*40:1] nm; input integer g, e;
        begin
            if (g !== e) begin
                errors = errors + 1;
                $display("FAIL %0s : got %0d exp %0d", nm, g, e);
            end else $display("  ok %0s = %0d", nm, g);
        end
    endtask
    task fail; input [8*80:1] msg;
        begin
            errors = errors + 1;
            $display("FAIL %0s", msg);
        end
    endtask

    // 主机配置读写小任务 (仅经 up 端口; bus/dev 由调用者给)
    task u_wr; input [7:0] tag; input [3:0] fbe; input [7:0] bus, dev;
               input [9:0] dw; input [31:0] wdat; input [8*40:1] nm;
        integer base;
        begin
            base = cnt0;
            mk_cfg(8'h44, 8'h00, 8'h10, tag, {4'h0, fbe}, bus, dev, dw, 8'h01);
            d = {96'd0, wdat};
            send_u(h, d);
            wait0(base + 1);
            chk8(nm, c0_h[base][7:0], 8'h0A);
            chk8("  wr status", c0_h[base][55:48], 8'h00);
        end
    endtask

    task u_rd; input [7:0] tag; input [7:0] bus, dev; input [9:0] dw;
               input [31:0] exp; input [8*40:1] nm;
        integer base;
        begin
            base = cnt0;
            mk_cfg(8'h04, 8'h00, 8'h10, tag, 8'hFF, bus, dev, dw, 8'h01);
            send_u(h, 128'd0);
            wait0(base + 1);
            chk32(nm, c0_d[base][31:0], exp);
        end
    endtask

    // Type1 CfgRd1 (向下行桥本地配置空间读)
    task u_rd1; input [7:0] tag; input [7:0] bus, dev; input [9:0] dw;
                input [31:0] exp; input [8*40:1] nm;
        integer base;
        begin
            base = cnt0;
            mk_cfg(8'h05, 8'h00, 8'h10, tag, 8'hFF, bus, dev, dw, 8'h01);
            send_u(h, 128'd0);
            wait0(base + 1);
            chk32(nm, c0_d[base][31:0], exp);
        end
    endtask

    // Type1 CfgWr1 (写下行桥本地配置空间)
    task u_wr1; input [7:0] tag; input [3:0] fbe; input [7:0] bus, dev;
                input [9:0] dw; input [31:0] wdat; input [8*40:1] nm;
        integer base;
        begin
            base = cnt0;
            mk_cfg(8'h45, 8'h00, 8'h10, tag, {4'h0, fbe}, bus, dev, dw, 8'h01);
            d = {96'd0, wdat};
            send_u(h, d);
            wait0(base + 1);
            chk8(nm, c0_h[base][7:0], 8'h0A);
            chk8("  wr1 status", c0_h[base][55:48], 8'h00);
        end
    endtask

    // 期望 CfgRd1 得到 UR Cpl (无数据, status=0x20), 且两下行链路未收到转发
    task u_rd1_ur; input [7:0] tag; input [7:0] bus, dev; input [9:0] dw;
                   input [8*40:1] nm;
        integer base, n1, n2;
        begin
            base = cnt0; n1 = cnt1; n2 = cnt2;
            mk_cfg(8'h05, 8'h00, 8'h10, tag, 8'hFF, bus, dev, dw, 8'h01);
            send_u(h, 128'd0);
            wait0(base + 1);
            chk8(nm, c0_h[base][7:0], 8'h0A);
            chk8("  ur status", c0_h[base][55:48], 8'h20);
            chki("  ur ndw", c0_n[base], 0);
            repeat (20) @(posedge clk);
            chki("  ur no d0 tx", cnt1, n1);
            chki("  ur no d1 tx", cnt2, n2);
        end
    endtask

    // ---------------------------------------------------------------------
    // T26 (E55 离线复现): 主机视角 Type1 CfgWr1/CfgRd1 到下行端口 (经矩阵)
    //   响应必须走 up 端口 B 通路回链路: Cpl(0A)/CplD(4A), CID=bus:dev0,
    //   无 down0/down1 链路 TX, 无 UR, 仅 up 统计 fwd +1, down0 本地完成不计 fwd.
    // ---------------------------------------------------------------------
    task t26_wr1; input [7:0] tag; input [3:0] fbe; input [7:0] bus, dev;
                  input [9:0] dw; input [31:0] wdat; input [8*40:1] nm;
        integer base, n1, n2, ur0, uf0, df0;
        begin
            n1 = cnt1; n2 = cnt2; ur0 = u_ur; uf0 = u_fw; df0 = a_fw;
            base = cnt0;
            mk_cfg(8'h45, 8'h00, 8'h10, tag, {4'h0, fbe}, bus, dev, dw, 8'h01);
            d = {96'd0, wdat};
            send_u(h, d);
            wait0(base + 1);
            chk8(nm, c0_h[base][7:0], 8'h0A);
            chk8("  wr1 len", c0_h[base][31:24], 8'h00);
            chk8("  wr1 bc", c0_h[base][63:56], 8'h04);
            chk8("  wr1 status", c0_h[base][55:48], 8'h00);
            chk8("  wr1 cidlo", c0_h[base][47:40], 8'h00);
            chk8("  wr1 cidhi", c0_h[base][39:32], bus);
            chk8("  wr1 tag", c0_h[base][87:80], tag);
            chki("  wr1 ndw", c0_n[base], 0);
            chki("  wr1 type", c0_t[base], 0);
            chki("  wr1 no d0 tx", cnt1, n1);
            chki("  wr1 no d1 tx", cnt2, n2);
            chki("  wr1 no ur", u_ur, ur0);
            chki("  wr1 up fwd +1", u_fw, uf0 + 1);
            chki("  wr1 d0 fwd unchanged", a_fw, df0);
        end
    endtask

    task t26_rd1; input [7:0] tag; input [7:0] bus, dev; input [9:0] dw;
                  input [31:0] exp; input [8*40:1] nm;
        integer base, n1, n2, ur0, uf0, df0;
        begin
            n1 = cnt1; n2 = cnt2; ur0 = u_ur; uf0 = u_fw; df0 = a_fw;
            base = cnt0;
            mk_cfg(8'h05, 8'h00, 8'h10, tag, 4'hF, bus, dev, dw, 8'h01);
            send_u(h, 128'd0);
            wait0(base + 1);
            chk8(nm, c0_h[base][7:0], 8'h4A);
            chk8("  rd1 len", c0_h[base][31:24], 8'h01);
            chk8("  rd1 bc", c0_h[base][63:56], 8'h04);
            chk8("  rd1 status", c0_h[base][55:48], 8'h00);
            chk8("  rd1 la", c0_h[base][95:88], 8'h00);
            chk8("  rd1 cidlo", c0_h[base][47:40], 8'h00);
            chk8("  rd1 cidhi", c0_h[base][39:32], bus);
            chk8("  rd1 tag", c0_h[base][87:80], tag);
            chki("  rd1 ndw", c0_n[base], 1);
            chki("  rd1 type", c0_t[base], 0);
            chk32(nm, c0_d[base][31:0], exp);
            chki("  rd1 no d0 tx", cnt1, n1);
            chki("  rd1 no d1 tx", cnt2, n2);
            chki("  rd1 no ur", u_ur, ur0);
            chki("  rd1 up fwd +1", u_fw, uf0 + 1);
            chki("  rd1 d0 fwd unchanged", a_fw, df0);
        end
    endtask

    // =====================================================================
    // 测试序列
    // =====================================================================
    task run_tests;
        begin
            // ---------------- T0 (E54) ----------------
            $display("[T0] 复位后 0x18 读回 sec/sub=0, 然后主机写 0x18 分配总线号");
            mk_cfg(8'h04, 8'h00, 8'h10, 8'h01, 4'hF, 8'h00, 8'h00, 10'd6, 8'h01);
            send_u(h, 128'd0);
            wait0(1);
            chk32("T0 up 0x18 复位", c0_d[0][31:0], 32'h0000_0000);
            // up: pri=0 sec=1 sub=3
            mk_cfg(8'h44, 8'h00, 8'h10, 8'h02, 4'hF, 8'h00, 8'h00, 10'd6, 8'h01);
            d = {96'd0, 32'h0003_0100};
            send_u(h, d);
            wait0(2);
            chk8("T0 up 0x18 wr ft", c0_h[1][7:0], 8'h0A);
            chk8("T0 up 0x18 wr st", c0_h[1][55:48], 8'h00);
            // down0: pri=1 sec=2 sub=2 (Type1 bus1 dev0)
            mk_cfg(8'h45, 8'h00, 8'h10, 8'h03, 4'hF, 8'h01, 8'h00, 10'd6, 8'h01);
            d = {96'd0, 32'h0002_0201};
            send_u(h, d);
            wait0(3);
            chk8("T0 d0 0x18 wr st", c0_h[2][55:48], 8'h00);
            // down1: pri=1 sec=3 sub=3 (Type1 bus1 dev1)
            mk_cfg(8'h45, 8'h00, 8'h10, 8'h04, 4'hF, 8'h01, 8'h08, 10'd6, 8'h01);
            d = {96'd0, 32'h0003_0301};
            send_u(h, d);
            wait0(4);
            chk8("T0 d1 0x18 wr st", c0_h[3][55:48], 8'h00);
            // 回读 up 0x18: pri=0(学到的) sec=1 sub=3
            mk_cfg(8'h04, 8'h00, 8'h10, 8'h05, 4'hF, 8'h00, 8'h00, 10'd6, 8'h01);
            send_u(h, 128'd0);
            wait0(5);
            chk32("T0 up 0x18 读回", c0_d[4][31:0], 32'h0003_0100);
            // 回读 down0 0x18: pri=1 sec=2 sub=2
            mk_cfg(8'h05, 8'h00, 8'h10, 8'h06, 4'hF, 8'h01, 8'h00, 10'd6, 8'h01);
            send_u(h, 128'd0);
            wait0(6);
            chk32("T0 d0 0x18 读回", c0_d[5][31:0], 32'h0002_0201);
            // 回读 down1 0x18: pri=1 sec=3 sub=3
            mk_cfg(8'h05, 8'h00, 8'h10, 8'h07, 4'hF, 8'h01, 8'h08, 10'd6, 8'h01);
            send_u(h, 128'd0);
            wait0(7);
            chk32("T0 d1 0x18 读回", c0_d[6][31:0], 32'h0003_0301);
            chk8("T0 u_sec", u_sec, 8'h01);
            chk8("T0 u_sub", u_sub, 8'h03);
            chk8("T0 d0_pri", a_pri, 8'h01);
            chk8("T0 d0_sec", a_sec, 8'h02);
            chk8("T0 d1_sec", b_sec, 8'h03);
            // 清掉 T0 期间采集的包, 后续 T1..T10 包序号从 0 开始
            repeat (30) @(posedge clk);
            cnt0 = 0; cnt1 = 0; cnt2 = 0;
            repeat (2) @(posedge clk);

            // ---------------- T1 ----------------
            $display("[T1] CfgRd0 bus0 dev0 -> up 端口本地 Type1 Cfg");
            mk_cfg(8'h04, 8'h00, 8'h10, 8'h11, 4'hF, 8'h00, 8'h00, 10'd0, 8'h01);
            send_u(h, 128'd0);
            wait0(1);
            chk8 ("T1 ft",     c0_h[0][7:0],   8'h4A);
            chk8 ("T1 tag",    c0_h[0][87:80], 8'h11);
            chk8 ("T1 reqbus", c0_h[0][71:64], 8'h00);
            chk8 ("T1 reqdev", c0_h[0][79:72], 8'h10);
            chk8 ("T1 status", c0_h[0][55:48], 8'h00);
            chk8 ("T1 bc",     c0_h[0][63:56], 8'h04);
            chk8 ("T1 ndw",    c0_n[0],        3'd1);
            chk8 ("T1 type",   c0_t[0],        2'd0);
            chk32("T1 data",   c0_d[0][31:0],  32'h8011_10EE);

            // ---------------- T2 ----------------
            $display("[T2] CfgRd1 bus1 dev0 -> down0 自身 Type1 Cfg");
            mk_cfg(8'h05, 8'h00, 8'h10, 8'h22, 4'hF, 8'h01, 8'h00, 10'd0, 8'h01);
            send_u(h, 128'd0);
            wait0(2);
            chk8 ("T2 ft",   c0_h[1][7:0],   8'h4A);
            chk8 ("T2 tag",  c0_h[1][87:80], 8'h22);
            chk8 ("T2 cid",  c0_h[1][39:32], 8'h01);
            chk32("T2 data", c0_d[1][31:0],  32'h8012_10EE);

            // ---------------- T3 ----------------
            $display("[T3] CfgRd1 bus2 dev0 -> down0 改写 Type0 下发 EP");
            mk_cfg(8'h05, 8'h00, 8'h10, 8'h33, 4'hF, 8'h02, 8'h00, 10'd0, 8'h01);
            send_u(h, 128'd0);
            wait1(1);
            chk8("T3 d0 ft",   c1_h[0][7:0],   8'h04);
            chk8("T3 d0 bus",  c1_h[0][71:64], 8'h02);   // E53: 保留目标 Bus
            chk8("T3 d0 dev",  c1_h[0][79:72], 8'h00);
            chk8("T3 d0 reg",  c1_h[0][95:88], 8'h00);
            chk8("T3 d0 tag",  c1_h[0][55:48], 8'h33);
            chk8("T3 d0 type", c1_t[0],        2'd2);
            mk_cpld(8'h33, 8'h00, 8'h10, 16'h0200, 32'hDEAD_BEEF);
            send_a(cpl, d);
            wait0(3);
            chk8 ("T3 up ft",   c0_h[2][7:0],   8'h4A);
            chk8 ("T3 up tag",  c0_h[2][87:80], 8'h33);
            chk8 ("T3 up type", c0_t[2],        2'd0);
            chk32("T3 up data", c0_d[2][31:0],  32'hDEAD_BEEF);

            // ---------------- T4 ----------------
            $display("[T4] MemRd 0xDFB00000 -> down0 转发 + CplD 回主机");
            mk_mem3(8'h00, 8'h00, 8'h10, 8'h44, 4'hF, 32'hDFB0_0000, 8'h01);
            send_u(h, 128'd0);
            wait1(2);
            chk8("T4 d0 ft",   c1_h[1][7:0],   8'h00);
            chk8("T4 d0 a31",  c1_h[1][71:64], 8'hDF);
            chk8("T4 d0 a23",  c1_h[1][79:72], 8'hB0);
            chk8("T4 d0 a15",  c1_h[1][87:80], 8'h00);
            chk8("T4 d0 tag",  c1_h[1][55:48], 8'h44);
            chk8("T4 d0 ndw",  c1_n[1],        3'd0);
            chk8("T4 d0 type", c1_t[1],        2'd2);
            mk_cpld(8'h44, 8'h00, 8'h10, 16'h0200, 32'h1122_3344);
            send_a(cpl, d);
            wait0(4);
            chk8 ("T4 up ft",   c0_h[3][7:0],   8'h4A);
            chk8 ("T4 up tag",  c0_h[3][87:80], 8'h44);
            chk32("T4 up data", c0_d[3][31:0],  32'h1122_3344);

            // ---------------- T5 ----------------
            $display("[T5] MemRd 0xDFB01000 -> down1 转发");
            mk_mem3(8'h00, 8'h00, 8'h10, 8'h55, 4'hF, 32'hDFB0_1000, 8'h01);
            send_u(h, 128'd0);
            wait2(1);
            chk8("T5 d1 ft",   c2_h[0][7:0],   8'h00);
            chk8("T5 d1 a31",  c2_h[0][71:64], 8'hDF);
            chk8("T5 d1 a23",  c2_h[0][79:72], 8'hB0);
            chk8("T5 d1 a15",  c2_h[0][87:80], 8'h10);
            chk8("T5 d1 tag",  c2_h[0][55:48], 8'h55);
            chk8("T5 d1 type", c2_t[0],        2'd2);
            chk8("T5 d0 未动", c1_h[0][7:0],   8'h04);

            // ---------------- T6 ----------------
            $display("[T6] MemRd 0xDEAD0000 -> UR");
            mk_mem3(8'h00, 8'h00, 8'h10, 8'h66, 4'hF, 32'hDEAD_0000, 8'h01);
            send_u(h, 128'd0);
            wait0(5);
            chk8 ("T6 ft",     c0_h[4][7:0],   8'h0A);
            chk8 ("T6 tag",    c0_h[4][87:80], 8'h66);
            chk8 ("T6 status", c0_h[4][55:48], 8'h20);
            chk8 ("T6 bc",     c0_h[4][63:56], 8'h04);
            chk8 ("T6 ndw",    c0_n[4],        3'd0);
            chki ("T6 stat_ur", u_ur,          1);

            // ---------------- T7 ----------------
            $display("[T7] MemWr 0xDEAD0000 -> 丢弃, 不得有任何输出");
            i = cnt0; t = cnt1; cnt2 = cnt2;
            mk_mem3(8'h40, 8'h00, 8'h10, 8'h77, 4'hF, 32'hDEAD_0000, 8'h01);
            d = {96'd0, 32'hA5A5_5A5A};
            send_u(h, d);
            repeat (80) @(posedge clk);
            chki("T7 up 无输出",   cnt0, i);
            chki("T7 down0 无输出", cnt1, t);

            // ---------------- T8 ----------------
            $display("[T8] down1 EP 发 MSI(MemWr) -> 上行 Posted 到主机");
            mk_mem3(8'h40, 8'h03, 8'h00, 8'h00, 4'hF, 32'h0000_0000, 8'h01);
            d = {96'd0, 32'hCAFE_0001};
            send_b(h, d);
            wait0(6);
            chk8 ("T8 up ft",   c0_h[5][7:0],   8'h40);
            chk8 ("T8 up type", c0_t[5],        2'd1);
            chk8 ("T8 up ndw",  c0_n[5],        3'd1);
            chk32("T8 up data", c0_d[5][31:0],  32'hCAFE_0001);

            // ---------------- T9 ----------------
            $display("[T9] CfgWr1 bus1 dev1 off 0x20 -> down1 本地写 + 读回");
            mk_cfg(8'h45, 8'h00, 8'h10, 8'h99, 4'hF, 8'h01, 8'h08, 10'd8, 8'h01);
            d = {96'd0, 32'h1234_5670};
            send_u(h, d);
            wait0(7);
            chk8("T9 wr ft",     c0_h[6][7:0],   8'h0A);
            chk8("T9 wr tag",    c0_h[6][87:80], 8'h99);
            chk8("T9 wr status", c0_h[6][55:48], 8'h00);
            chk8("T9 wr cid",    c0_h[6][39:32], 8'h01);
            mk_cfg(8'h05, 8'h00, 8'h10, 8'h9A, 4'hF, 8'h01, 8'h08, 10'd8, 8'h01);
            send_u(h, 128'd0);
            wait0(8);
            chk8 ("T9 rd ft",   c0_h[7][7:0],   8'h4A);
            chk32("T9 rd data", c0_d[7][31:0],  32'h1230_5670);

            // ---------------- T10 ----------------
            $display("[T10] CfgWr0 off 0xE0 (WIN0) -> 路由窗口可编程");
            mk_cfg(8'h44, 8'h00, 8'h10, 8'hA0, 4'hF, 8'h00, 8'h00, 10'd56, 8'h01);
            d = {96'd0, 32'h3000_0000};
            send_u(h, d);
            wait0(9);
            chk8("T10 wr ft", c0_h[8][7:0], 8'h0A);
            mk_cfg(8'h04, 8'h00, 8'h10, 8'hA3, 4'hF, 8'h00, 8'h00, 10'd56, 8'h01);
            send_u(h, 128'd0);
            wait0(10);
            chk32("T10 WIN0 读回", c0_d[9][31:0], 32'h3000_0000);
            mk_mem3(8'h00, 8'h00, 8'h10, 8'hA1, 4'hF, 32'h3000_0000, 8'h01);
            send_u(h, 128'd0);
            wait1(3);
            chk8("T10 d0 ft",  c1_h[2][7:0],   8'h00);
            chk8("T10 d0 a31", c1_h[2][71:64], 8'h30);
            chk8("T10 d0 tag", c1_h[2][55:48], 8'hA1);
            mk_cpld(8'hA1, 8'h00, 8'h10, 16'h0200, 32'h5A5A_1234);
            send_a(cpl, d);
            wait0(11);
            chk32("T10 CplD 回读", c0_d[10][31:0], 32'h5A5A_1234);
            mk_cfg(8'h44, 8'h00, 8'h10, 8'hA2, 4'hF, 8'h00, 8'h00, 10'd56, 8'h01);
            d = {96'd0, 32'hDFB0_0000};
            send_u(h, d);
            wait0(12);
            chk8("T10 恢复 ft", c0_h[11][7:0], 8'h0A);

            // ---------------- T11 (E55) 复位默认值 ----------------
            $display("[T11] 复位默认值 (0x20 应为禁用态 0x0000FFF0)");
            u_rd(8'hA4, 8'h00, 8'h00, 10'd0,  32'h8011_10EE, "T11 0x00");
            u_rd(8'hA5, 8'h00, 8'h00, 10'd1,  32'h0010_0000, "T11 0x04");
            u_rd(8'hA6, 8'h00, 8'h00, 10'd2,  32'h0604_0001, "T11 0x08");
            u_rd(8'hA7, 8'h00, 8'h00, 10'd3,  32'h0001_0000, "T11 0x0C");
            u_rd(8'hA8, 8'h00, 8'h00, 10'd6,  32'h0003_0100, "T11 0x18 (T0 写入)");
            u_rd(8'hA9, 8'h00, 8'h00, 10'd7,  32'h0000_00F0, "T11 0x1C");
            u_rd(8'hAA, 8'h00, 8'h00, 10'd8,  32'h0000_FFF0, "T11 0x20 禁用态");
            u_rd(8'hAB, 8'h00, 8'h00, 10'd9,  32'h0000_FFF0, "T11 0x24");
            u_rd(8'hAC, 8'h00, 8'h00, 10'd13, 32'h0000_0040, "T11 0x34");
            u_rd(8'hAD, 8'h00, 8'h00, 10'd15, 32'h0000_0100, "T11 0x3C");
            u_rd(8'hAE, 8'h00, 8'h00, 10'd16, 32'h0003_5001, "T11 0x40");
            u_rd(8'hAF, 8'h00, 8'h00, 10'd17, 32'h0000_0008, "T11 0x44");
            u_rd(8'hB0, 8'h00, 8'h00, 10'd20, 32'h0052_0010, "T11 0x50");
            u_rd(8'hB1, 8'h00, 8'h00, 10'd21, 32'h0000_8000, "T11 0x54");
            u_rd(8'hB2, 8'h00, 8'h00, 10'd22, 32'h0000_2810, "T11 0x58");
            u_rd(8'hB3, 8'h00, 8'h00, 10'd23, 32'h0000_0011, "T11 0x5C");
            u_rd(8'hB4, 8'h00, 8'h00, 10'd24, 32'h0011_0000, "T11 0x60");
            u_rd(8'hB5, 8'h00, 8'h00, 10'd31, 32'h0000_0002, "T11 0x7C LinkCap2");
            u_rd(8'hB6, 8'h00, 8'h00, 10'd32, 32'h0000_0001, "T11 0x80");
            u_rd(8'hB7, 8'h00, 8'h00, 10'd56, 32'hDFB0_0000, "T11 0xE0");
            u_rd(8'hB8, 8'h00, 8'h00, 10'd57, 32'hDFB0_1000, "T11 0xE4");

            // ---------------- T12 (E55) PMCSR 写 ----------------
            $display("[T12] PMCSR (0x44) 写 D0/D1/D2/D3 读回");
            u_wr(8'hB9, 4'h1, 8'h00, 8'h00, 10'd17, 32'h0000_0000, "T12 wr D0");
            u_rd(8'hBA, 8'h00, 8'h00, 10'd17, 32'h0000_0008, "T12 rd D0");
            u_wr(8'hBB, 4'h1, 8'h00, 8'h00, 10'd17, 32'h0000_0001, "T12 wr D1");
            u_rd(8'hBC, 8'h00, 8'h00, 10'd17, 32'h0000_0009, "T12 rd D1");
            u_wr(8'hBD, 4'h1, 8'h00, 8'h00, 10'd17, 32'h0000_0002, "T12 wr D2");
            u_rd(8'hBE, 8'h00, 8'h00, 10'd17, 32'h0000_000A, "T12 rd D2");
            u_wr(8'hBF, 4'h1, 8'h00, 8'h00, 10'd17, 32'h0000_0003, "T12 wr D3");
            u_rd(8'hC0, 8'h00, 8'h00, 10'd17, 32'h0000_000B, "T12 rd D3");
            u_wr(8'hC1, 4'h1, 8'h00, 8'h00, 10'd17, 32'hFFFF_FFFC, "T12 wr Hi");
            u_rd(8'hC2, 8'h00, 8'h00, 10'd17, 32'h0000_0008, "T12 rd Hi");

            // ---------------- T13 (E55) 写白名单 / 只读寄存器 ----------------
            $display("[T13] 写白名单/掩码 (0x04/0x0C/0x3C/0x3E/0x58/0x5C/0x60/0x1C/0x24)");
            u_wr(8'hC3, 4'hF, 8'h00, 8'h00, 10'd1, 32'hFFFF_FFFF, "T13 0x04 wr F");
            u_rd(8'hC4, 8'h00, 8'h00, 10'd1, 32'h0010_0547, "T13 0x04 mask");
            u_wr(8'hC5, 4'hF, 8'h00, 8'h00, 10'd1, 32'h0000_0000, "T13 0x04 wr 0");
            u_rd(8'hC6, 8'h00, 8'h00, 10'd1, 32'h0010_0000, "T13 0x04 clr");
            u_wr(8'hC7, 4'h1, 8'h00, 8'h00, 10'd3, 32'h0000_0040, "T13 0x0C wr");
            u_rd(8'hC8, 8'h00, 8'h00, 10'd3, 32'h0001_0040, "T13 0x0C rd");
            u_wr(8'hC9, 4'hF, 8'h00, 8'h00, 10'd15, 32'hFFFF_FF0B, "T13 0x3C wr");
            u_rd(8'hCA, 8'h00, 8'h00, 10'd15, 32'h0000_010B, "T13 0x3C rd");
            u_wr(8'hCB, 4'hC, 8'h00, 8'h00, 10'd15, 32'hFFFF_FFFF, "T13 0x3E wr");
            u_rd(8'hCC, 8'h00, 8'h00, 10'd15, 32'h0000_010B, "T13 0x3E RO");
            u_wr(8'hCD, 4'hF, 8'h00, 8'h00, 10'd22, 32'hFFFF_FFFF, "T13 0x58 wr F");
            u_rd(8'hCE, 8'h00, 8'h00, 10'd22, 32'h0000_7CFF, "T13 0x58 mask");
            u_wr(8'hCF, 4'hF, 8'h00, 8'h00, 10'd23, 32'hFFFF_FFFF, "T13 0x5C wr F");
            u_rd(8'hD0, 8'h00, 8'h00, 10'd23, 32'h0000_0011, "T13 0x5C RO");
            u_wr(8'hD1, 4'hF, 8'h00, 8'h00, 10'd24, 32'hFFFF_FFFF, "T13 0x60 wr F");
            u_rd(8'hD2, 8'h00, 8'h00, 10'd24, 32'h0011_00C8, "T13 0x60 mask");
            u_wr(8'hD3, 4'hF, 8'h00, 8'h00, 10'd7, 32'hFFFF_FFFF, "T13 0x1C wr F");
            u_rd(8'hD4, 8'h00, 8'h00, 10'd7, 32'h0000_F0F0, "T13 0x1C mask");
            u_wr(8'hD5, 4'hF, 8'h00, 8'h00, 10'd9, 32'hFFFF_FFFF, "T13 0x24 wr F");
            u_rd(8'hD6, 8'h00, 8'h00, 10'd9, 32'hFFF0_FFF0, "T13 0x24 mask");
            u_wr(8'hD6, 4'hF, 8'h00, 8'h00, 10'd7, 32'h0000_00F0, "T13 0x1C restore");
            u_wr(8'hD7, 4'hF, 8'h00, 8'h00, 10'd9, 32'h0000_FFF0, "T13 0x24 restore");

            // ---------------- T14 (E55) 字节/字配置写 + 窗口掩码 ----------------
            $display("[T14] 字节/字配置写 (0x18 partial BE) 与 0x20/0xE0 字节使能");
            u_wr(8'hD7, 4'h2, 8'h00, 8'h00, 10'd6, 32'h0000_AA00, "T14 0x18 sec byte");
            u_rd(8'hD8, 8'h00, 8'h00, 10'd6, 32'h0003_AA00, "T14 0x18 sec rd");
            u_wr(8'hD9, 4'h4, 8'h00, 8'h00, 10'd6, 32'h0055_0000, "T14 0x18 sub byte");
            u_rd(8'hDA, 8'h00, 8'h00, 10'd6, 32'h0055_AA00, "T14 0x18 sub rd");
            u_wr(8'hDB, 4'h6, 8'h00, 8'h00, 10'd6, 32'h0001_0200, "T14 0x18 word");
            u_rd(8'hDC, 8'h00, 8'h00, 10'd6, 32'h0001_0200, "T14 0x18 word rd");
            u_wr(8'hDD, 4'hF, 8'h00, 8'h00, 10'd6, 32'hAA03_0100, "T14 0x18 dword");
            u_rd(8'hDE, 8'h00, 8'h00, 10'd6, 32'h0003_0100, "T14 0x18 dword rd");
            u_wr(8'hDF, 4'h1, 8'h00, 8'h00, 10'd1, 32'h0000_00FF, "T14 0x04 byte0");
            u_rd(8'hE0, 8'h00, 8'h00, 10'd1, 32'h0010_0047, "T14 0x04 lo");
            u_wr(8'hE1, 4'h2, 8'h00, 8'h00, 10'd1, 32'h0000_0500, "T14 0x04 byte1");
            u_rd(8'hE2, 8'h00, 8'h00, 10'd1, 32'h0010_0547, "T14 0x04 hi");
            u_wr(8'hE3, 4'hF, 8'h00, 8'h00, 10'd1, 32'h0000_0000, "T14 0x04 clr");
            u_wr(8'hE4, 4'hF, 8'h00, 8'h00, 10'd8, 32'hFFFF_FFFF, "T14 0x20 wr F");
            u_rd(8'hE5, 8'h00, 8'h00, 10'd8, 32'hFFF0_FFF0, "T14 0x20 mask");
            u_wr(8'hE6, 4'hF, 8'h00, 8'h00, 10'd8, 32'h1234_5670, "T14 0x20 wr 1234");
            u_rd(8'hE7, 8'h00, 8'h00, 10'd8, 32'h1230_5670, "T14 0x20 mask2");
            u_wr(8'hE8, 4'hF, 8'h00, 8'h00, 10'd8, 32'h0000_FFF0, "T14 0x20 restore");
            u_rd(8'hE9, 8'h00, 8'h00, 10'd8, 32'h0000_FFF0, "T14 0x20 restore rd");
            u_wr(8'hEA, 4'hF, 8'h00, 8'h00, 10'd56, 32'h3000_0000, "T14 WIN0 wr");
            u_rd(8'hEB, 8'h00, 8'h00, 10'd56, 32'h3000_0000, "T14 WIN0 rd");
            u_wr(8'hEC, 4'h1, 8'h00, 8'h00, 10'd56, 32'h0000_00FF, "T14 WIN0 byte0");
            u_rd(8'hED, 8'h00, 8'h00, 10'd56, 32'h3000_0000, "T14 WIN0 mask");
            u_wr(8'hEE, 4'hF, 8'h00, 8'h00, 10'd56, 32'h3000_0ABC, "T14 WIN0 align");
            u_rd(8'hEF, 8'h00, 8'h00, 10'd56, 32'h3000_0000, "T14 WIN0 align rd");
            u_wr(8'hF0, 4'hF, 8'h00, 8'h00, 10'd56, 32'hDFB0_0000, "T14 WIN0 restore");

            // ---------------- T15 (E55) rst_n 复位 ----------------
            $display("[T15] rst_n 复位后配置空间恢复默认, down 端口可写字段也复位");
            @(negedge clk); rst_n = 1'b0;
            repeat (8) @(posedge clk);
            @(negedge clk); rst_n = 1'b1;
            repeat (8) @(posedge clk);
            cnt0 = 0; cnt1 = 0; cnt2 = 0;
            repeat (2) @(posedge clk);
            u_rd(8'hF0, 8'h00, 8'h00, 10'd0,  32'h8011_10EE, "T15 rst 0x00");
            u_rd(8'hF1, 8'h00, 8'h00, 10'd1,  32'h0010_0000, "T15 rst 0x04");
            u_rd(8'hF2, 8'h00, 8'h00, 10'd3,  32'h0001_0000, "T15 rst 0x0C");
            u_rd(8'hF3, 8'h00, 8'h00, 10'd6,  32'h0000_0000, "T15 rst 0x18");
            u_rd(8'hF4, 8'h00, 8'h00, 10'd7,  32'h0000_00F0, "T15 rst 0x1C");
            u_rd(8'hF5, 8'h00, 8'h00, 10'd8,  32'h0000_FFF0, "T15 rst 0x20");
            u_rd(8'hF6, 8'h00, 8'h00, 10'd9,  32'h0000_FFF0, "T15 rst 0x24");
            u_rd(8'hF7, 8'h00, 8'h00, 10'd15, 32'h0000_0100, "T15 rst 0x3C");
            u_rd(8'hF8, 8'h00, 8'h00, 10'd17, 32'h0000_0008, "T15 rst 0x44");
            u_rd(8'hF9, 8'h00, 8'h00, 10'd22, 32'h0000_2810, "T15 rst 0x58");
            u_rd(8'hFA, 8'h00, 8'h00, 10'd24, 32'h0011_0000, "T15 rst 0x60");
            u_rd(8'hFB, 8'h00, 8'h00, 10'd31, 32'h0000_0002, "T15 rst 0x7C");
            u_rd(8'hFC, 8'h00, 8'h00, 10'd56, 32'hDFB0_0000, "T15 rst 0xE0");
            u_rd(8'hFD, 8'h00, 8'h00, 10'd57, 32'hDFB0_1000, "T15 rst 0xE4");
            u_wr(8'hFE, 4'hF, 8'h00, 8'h00, 10'd6, 32'h0003_0100, "T15 up 0x18 realloc");
            u_rd1(8'hF1, 8'h01, 8'h00, 10'd8,  32'h0000_FFF0, "T15 rst d0 0x20");
            u_rd1(8'hF2, 8'h01, 8'h08, 10'd8,  32'h0000_FFF0, "T15 rst d1 0x20");
            u_rd1(8'hF3, 8'h01, 8'h08, 10'd6,  32'h0000_0001, "T15 rst d1 0x18");

            // ---------------- T16 (E55) down 非 0 devfn 配置请求 UR ----------------
            $display("[T16] 下行 Secondary 总线非 0 devfn CfgRd1 -> UR, 不转发到 EP");
            // rst_n 后 up.sec=1, 下行 pri 跟随 up.sec=1; 重新配置 down0 sec=2
            u_wr1(8'h50, 4'hF, 8'h01, 8'h00, 10'd6, 32'h0002_0201, "T16 d0 0x18 wr");
            u_rd1(8'h51, 8'h01, 8'h00, 10'd6, 32'h0002_0201, "T16 d0 0x18 rd");
            // bus=2 dev=1 (非 0 devfn) -> UR, 两下行都不得收到
            u_rd1_ur(8'h52, 8'h02, 8'h08, 10'd0, "T16 d0 dev1 UR");
            u_rd1_ur(8'h53, 8'h02, 8'h01, 10'd0, "T16 d0 dev0.1 UR");
            // bus=2 dev=0 -> 仍正常改写 Type0 转发到 down0
            i = cnt1;
            mk_cfg(8'h05, 8'h00, 8'h10, 8'h54, 4'hF, 8'h02, 8'h00, 10'd0, 8'h01);
            send_u(h, 128'd0);
            wait1(i + 1);
            chk8("T16 d0 fw ft",   c1_h[i][7:0],   8'h04);
            chk8("T16 d0 fw bus",  c1_h[i][71:64], 8'h02);
            chk8("T16 d0 fw dev",  c1_h[i][79:72], 8'h00);
            chk8("T16 d0 fw type", c1_t[i],        2'd2);
            // 配置 down1 sec=3, bus=3 dev=1 -> UR, bus=3 dev=0 -> 转发到 down1
            u_wr1(8'h55, 4'hF, 8'h01, 8'h08, 10'd6, 32'h0003_0301, "T16 d1 0x18 wr");
            u_rd1_ur(8'h56, 8'h03, 8'h01, 10'd0, "T16 d1 dev1 UR");
            i = cnt2;
            mk_cfg(8'h05, 8'h00, 8'h10, 8'h57, 4'hF, 8'h03, 8'h00, 10'd0, 8'h01);
            send_u(h, 128'd0);
            wait2(i + 1);
            chk8("T16 d1 fw ft",   c2_h[i][7:0],   8'h04);
            chk8("T16 d1 fw bus",  c2_h[i][71:64], 8'h03);
            chk8("T16 d1 fw dev",  c2_h[i][79:72], 8'h00);
            chk8("T16 d1 fw type", c2_t[i],        2'd2);

            // ---------------- T17: rc_rel 分类 + CplD 头字段 ----------------
            $display("[T17] rc_rel 元数据分类 + CplD 头字段/ByteCount/FirstBE");
            repeat (20) @(posedge clk);
            // CfgRd0 -> NP, 无数据
            i = cnt0; t = rel_cnt;
            mk_cfg(8'h04, 8'h00, 8'h10, 8'h60, 4'hF, 8'h00, 8'h00, 10'd0, 8'h01);
            send_u(h, 128'd0);
            wait0(i + 1);
            chki("T17 cfgrd rel cnt", rel_cnt, t + 1);
            chk8("T17 cfgrd rel ch(NP)",  {6'd0, rel_ch_log[t]}, 8'd1);
            chki("T17 cfgrd rel hd",       rel_hd_log[t], 0);
            chki("T17 cfgrd rel ndw",      rel_ndw_log[t], 0);
            chk8("T17 cplD ft",     c0_h[i][7:0],   8'h4A);
            chk8("T17 cplD len",    c0_h[i][31:24], 8'h01);
            chk8("T17 cplD bc",     c0_h[i][63:56], 8'h04);
            chk8("T17 cplD status", c0_h[i][55:48], 8'h00);
            chk8("T17 cplD b1/b2",  c0_h[i][23:16], 8'h00);
            chk8("T17 cplD cidlo",  c0_h[i][47:40], 8'h00);
            chk8("T17 cplD cidhi",  c0_h[i][39:32], 8'h00);
            chk32("T17 cplD data",  c0_d[i][31:0],  32'h8011_10EE);

            // MemWr Posted 带 1DW 数据 -> P, has_data=1, ndw=1
            t = rel_cnt; j = cnt1;
            mk_mem3(8'h40, 8'h00, 8'h10, 8'h61, 4'hF, 32'hDFB0_0000, 8'h01);
            d = {96'd0, 32'h1357_2468};
            send_u(h, d);
            wait1(j + 1);
            chki("T17 memwr rel cnt", rel_cnt, t + 1);
            chk8("T17 memwr rel ch(P)",  {6'd0, rel_ch_log[t]}, 8'd0);
            chki("T17 memwr rel hd",       rel_hd_log[t], 1);
            chki("T17 memwr rel ndw",      rel_ndw_log[t], 1);
            chk8("T17 memwr down0 ft",  c1_h[j][7:0], 8'h40);
            chk8("T17 memwr down0 ndw", {5'd0, c1_n[j]}, 8'd1);
            chk8("T17 memwr down0 type",{6'd0, c1_t[j]}, 8'h01);

            // 下行 EP CplD -> down0 释放元数据应为 Cpl(2), hd=1, ndw=1
            t = a_rel_cnt; i = cnt0;
            mk_cpld(8'h62, 8'h00, 8'h10, 16'h0200, 32'h2468_ACE0);
            send_a(cpl, d);
            wait0(i + 1);
            chki("T17 down cpl rel cnt", a_rel_cnt, t + 1);
            chk8("T17 down cpl rel ch", {6'd0, a_rel_ch_l}, 8'd2);
            chki("T17 down cpl rel hd",  a_rel_hd_l, 1);
            chki("T17 down cpl rel ndw", a_rel_ndw_l, 1);
            if (c0_h[i] !== cpl || c0_d[i] !== d || c0_n[i] !== 3'd1 || c0_t[i] !== 2'd0) begin
                errors = errors + 1;
                $display("FAIL T17 CplD 转发头/数据不保真 hdr=%024h", c0_h[i]);
            end else $display("  ok T17 CplD 转发头/数据保真");

            // ---------------- T18: CfgWr 释放元数据 + 无数据 Cpl 字段 ----------------
            $display("[T18] CfgWr 释放元数据(NP+hd,ndw1) + 无数据 Cpl 字段");
            i = cnt0; t = rel_cnt;
            mk_cfg(8'h44, 8'h00, 8'h10, 8'h63, 4'hF, 8'h00, 8'h00, 10'd17, 8'h01);
            d = {96'd0, 32'h0000_0001};       // PMCSR D1
            send_u(h, d);
            wait0(i + 1);
            chki("T18 cfgwr rel cnt", rel_cnt, t + 1);
            chk8("T18 cfgwr rel ch(NP)", {6'd0, rel_ch_log[t]}, 8'd1);
            chki("T18 cfgwr rel hd",       rel_hd_log[t], 1);
            chki("T18 cfgwr rel ndw",      rel_ndw_log[t], 1);
            chk8("T18 cpl ft",     c0_h[i][7:0],   8'h0A);
            chk8("T18 cpl len",    c0_h[i][31:24], 8'h00);
            chk8("T18 cpl bc",     c0_h[i][63:56], 8'h04);
            chk8("T18 cpl status", c0_h[i][55:48], 8'h00);
            chki("T18 cpl ndw",    c0_n[i], 0);
            chki("T18 cpl type",   c0_t[i], 0);
            // CfgWr 后紧跟 CfgRd 读回 PMCSR D1, 再恢复 D0
            u_rd(8'h64, 8'h00, 8'h00, 10'd17, 32'h0000_0009, "T18 PMCSR D1 读回");
            u_wr(8'h65, 4'hF, 8'h00, 8'h00, 10'd17, 32'h0000_0000, "T18 PMCSR D0 恢复");
            u_rd(8'h66, 8'h00, 8'h00, 10'd17, 32'h0000_0008, "T18 PMCSR D0 读回");

            // ---------------- T19: 背靠背 0x44 写 + 0x04 读 ----------------
            $display("[T19] 背靠背 0x44 写 + 0x04 读 (连续两拍 rx_tlp_vld)");
            i = cnt0;
            mk_cfg(8'h44, 8'h00, 8'h10, 8'h67, 4'hF, 8'h00, 8'h00, 10'd17, 8'h01);
            h = h; d = {96'd0, 32'h0000_0002};     // D2
            // 构造第二包前保存第一包
            begin : b2b
                reg [95:0] h_first; reg [127:0] d_first;
                h_first = h; d_first = d;
                mk_cfg(8'h04, 8'h00, 8'h10, 8'h68, 4'hF, 8'h00, 8'h00, 10'd17, 8'h01);
                @(negedge clk);
                u_rx_vld = 1'b1; u_rx_hdr = h_first; u_rx_dw = d_first;
                @(negedge clk);
                u_rx_hdr = h; u_rx_dw = 128'd0;
                @(negedge clk);
                u_rx_vld = 1'b0;
            end
            wait0(i + 2);
            chk8("T19 wr cpl tag",  c0_h[i][87:80], 8'h67);
            chk8("T19 wr cpl ft",   c0_h[i][7:0],   8'h0A);
            chk8("T19 wr cpl st",   c0_h[i][55:48], 8'h00);
            chki("T19 wr cpl ndw",  c0_n[i], 0);
            chk8("T19 rd cplD tag", c0_h[i+1][87:80], 8'h68);
            chk8("T19 rd cplD ft",  c0_h[i+1][7:0],   8'h4A);
            chk32("T19 rd D2",      c0_d[i+1][31:0],  32'h0000_000A);
            u_wr(8'h69, 4'hF, 8'h00, 8'h00, 10'd17, 32'h0000_0000, "T19 PMCSR D0 恢复");

            // ---------------- T20: 输出反压 + 8 深 rq 满不丢包 ----------------
            $display("[T20] ld_rdy=0 反压: 8 条背靠背配置读全数返回不丢包");
            repeat (20) @(posedge clk);
            @(negedge clk); u_ld_rdy = 1'b0;
            i = cnt0; t = rel_cnt;
            begin : burst8
                integer jj;
                @(negedge clk);
                u_rx_vld = 1'b1;
                for (jj = 0; jj < 8; jj = jj + 1) begin
                    mk_cfg(8'h04, 8'h00, 8'h10, 8'h70 + jj, 4'hF, 8'h00, 8'h00, 10'd0, 8'h01);
                    u_rx_hdr = h; u_rx_dw = 128'd0;
                    @(negedge clk);
                end
                u_rx_vld = 1'b0;
            end
            repeat (20) @(posedge clk);
            if (u_ld_vld !== 1'b1) fail("T20 ld_vld should hold while ld_rdy=0");
            if (u_ld_hdr[87:80] !== 8'h70) fail("T20 held first response header/tag mismatch");
            chki("T20 stall no capture", cnt0, i);
            @(negedge clk); u_ld_rdy = 1'b1;
            wait0(i + 8);
            for (j = 0; j < 8; j = j + 1) begin
                chk8("T20 burst tag", c0_h[i+j][87:80], 8'h70 + j);
                chk8("T20 burst ft",  c0_h[i+j][7:0],   8'h4A);
                chk32("T20 burst data", c0_d[i+j][31:0], 32'h8011_10EE);
            end
            chki("T20 burst rel cnt", rel_cnt, t + 8);
            for (j = 0; j < 8; j = j + 1) begin
                chk8("T20 rel ch NP", {6'd0, rel_ch_log[t+j]}, 8'd1);
                chki("T20 rel hd", rel_hd_log[t+j], 0);
            end

            // ---------------- T21: 非法配置/4DW 请求 -> UR/丢弃 ----------------
            $display("[T21] 非法 Length/4DW 请求: Cfg -> UR, 4DW MemWr -> 丢弃");
            repeat (20) @(posedge clk);
            i = cnt0; j = cnt1; t = cnt2;
            // CfgRd0 len=2 -> UR
            mk_cfg(8'h04, 8'h00, 8'h10, 8'h80, 4'hF, 8'h00, 8'h00, 10'd0, 8'h02);
            send_u(h, 128'd0);
            wait0(i + 1);
            chk8("T21 cfg len2 ft",  c0_h[i][7:0],   8'h0A);
            chk8("T21 cfg len2 tag", c0_h[i][87:80], 8'h80);
            chk8("T21 cfg len2 st",  c0_h[i][55:48], 8'h20);
            chk8("T21 cfg len2 bc",  c0_h[i][63:56], 8'h04);
            chki("T21 cfg len2 ndw", c0_n[i], 0);
            chki("T21 stat_ur +1", u_ur, 1);
            // CfgWr1 len=2 写 0x18 sub=0x99 -> UR 且配置未改
            mk_cfg(8'h45, 8'h00, 8'h10, 8'h81, 4'hF, 8'h00, 8'h00, 10'd6, 8'h02);
            d = {96'd0, 32'h0099_0000};
            send_u(h, d);
            wait0(i + 2);
            chk8("T21 cfgwr len2 st", c0_h[i+1][55:48], 8'h20);
            chk8("T21 cfgwr len2 tag", c0_h[i+1][87:80], 8'h81);
            u_rd(8'h82, 8'h00, 8'h00, 10'd6, 32'h0003_0100, "T21 len2 未写配置");
            i = cnt0;
            // CfgRd0 4DW -> UR
            mk_cfg(8'h24, 8'h00, 8'h10, 8'h83, 4'hF, 8'h00, 8'h00, 10'd0, 8'h01);
            send_u(h, 128'd0);
            wait0(i + 1);
            chk8("T21 cfg4dw ft", c0_h[i][7:0],   8'h0A);
            chk8("T21 cfg4dw st", c0_h[i][55:48], 8'h20);
            chki("T21 cfg4dw ndw", c0_n[i], 0);
            // MemRd 4DW -> UR
            i = cnt0;
            mk_mem3(8'h20, 8'h00, 8'h10, 8'h84, 4'hF, 32'hDFB0_0000, 8'h01);
            send_u(h, 128'd0);
            wait0(i + 1);
            chk8("T21 memrd4dw ft", c0_h[i][7:0],   8'h0A);
            chk8("T21 memrd4dw st", c0_h[i][55:48], 8'h20);
            chki("T21 memrd4dw ndw", c0_n[i], 0);
            chki("T21 stat_ur +4", u_ur, 4);
            // MemWr 4DW -> Posted 丢弃, 无任何输出/转发
            i = cnt0; j = cnt1; t = cnt2;
            mk_mem3(8'h60, 8'h00, 8'h10, 8'h85, 4'hF, 32'hDFB0_0000, 8'h01);
            d = {96'd0, 32'hDEAD_BEEF};
            send_u(h, d);
            repeat (80) @(posedge clk);
            chki("T21 memwr4dw up 无输出", cnt0, i);
            chki("T21 memwr4dw d0 无转发", cnt1, j);
            chki("T21 memwr4dw d1 无转发", cnt2, t);
            chki("T21 stat_ur 不变", u_ur, 4);

            // ---------------- T22: 下行端口链路侧收到配置请求 -> 本链路 UR ----------------
            $display("[T22] 下行端口链路侧非法 Cfg 请求 -> 本链路 UR (不送矩阵)");
            i = cnt0; j = cnt1;
            t = a_ur;
            mk_cfg(8'h04, 8'h00, 8'h10, 8'h86, 4'hF, 8'h00, 8'h00, 10'd0, 8'h01);
            send_a(h, 128'd0);
            wait1(j + 1);
            chk8("T22 down UR ft",  c1_h[j][7:0],   8'h0A);
            chk8("T22 down UR tag", c1_h[j][87:80], 8'h86);
            chk8("T22 down UR st",  c1_h[j][55:48], 8'h20);
            chki("T22 down UR ndw", c1_n[j], 0);
            chki("T22 down UR type",c1_t[j], 0);
            repeat (20) @(posedge clk);
            chki("T22 up 未收到", cnt0, i);
            chki("T22 stat_ur +1", a_ur, t + 1);

            // ---------------- T23: Msg/MsgD (4DW header) routing boundary ----------------
            $display("[T23] Msg/MsgD (4DW header) routing: up drop / down->up pass-through");
            repeat (20) @(posedge clk);
            begin : t23
                integer r0, ur0;
                // up A receives MsgD -> dropped (no response/forward)
                i = cnt0; j = cnt1; t = cnt2; ur0 = u_ur;
                mk_mem3(8'h70, 8'h00, 8'h10, 8'h90, 4'hF, 32'h1122_3344, 8'h01);
                d = {64'd0, 32'hCAFE_BABE, 32'h9988_7766};
                send_u(h, d);
                repeat (60) @(posedge clk);
                chki("T23a up MsgD no Cpl", cnt0, i);
                chki("T23a up MsgD no d0 fwd", cnt1, j);
                chki("T23a up MsgD no d1 fwd", cnt2, t);
                chki("T23a up MsgD no UR", u_ur, ur0);
                // down0 A receives MsgD (4DW hdr + 1DW payload) -> routed up
                r0 = a_rel_cnt; i = cnt0;
                mk_mem3(8'h70, 8'h00, 8'h10, 8'h91, 4'hF, 32'h1122_3344, 8'h01);
                d = {64'd0, 32'hCAFE_BABE, 32'h9988_7766};
                send_a(h, d);
                wait0(i + 1);
                if (c0_h[i] !== h) begin
                    errors = errors + 1;
                    $display("FAIL T23b MsgD hdr not preserved: got=%024h exp=%024h", c0_h[i], h);
                end else $display("  ok T23b MsgD hdr preserved");
                if (c0_d[i] !== d) begin
                    errors = errors + 1;
                    $display("FAIL T23b MsgD data not preserved: got=%032h exp=%032h", c0_d[i], d);
                end else $display("  ok T23b MsgD data preserved");
                chki("T23b MsgD up ndw (hdr DW + payload)", c0_n[i], 2);
                chki("T23b MsgD up type Posted", c0_t[i], 1);
                chki("T23b MsgD rel cnt", a_rel_cnt, r0 + 1);
                chk8("T23b MsgD rel ch(P)", {6'd0, a_rel_ch_l}, 8'd0);
                chki("T23b MsgD rel hd", a_rel_hd_l, 1);
                chki("T23b MsgD rel ndw(payload only)", a_rel_ndw_l, 1);
                // down0 A receives Msg (4DW hdr, no payload) -> routed up, ndw=1 (4th hdr DW)
                r0 = a_rel_cnt; i = cnt0;
                mk_mem3(8'h30, 8'h00, 8'h10, 8'h92, 4'hF, 32'h1122_3344, 8'h00);
                d = {96'd0, 32'h5566_7788};
                send_a(h, d);
                wait0(i + 1);
                if (c0_h[i] !== h) begin
                    errors = errors + 1;
                    $display("FAIL T23c Msg hdr not preserved");
                end else $display("  ok T23c Msg hdr preserved");
                if (c0_d[i] !== d) begin
                    errors = errors + 1;
                    $display("FAIL T23c Msg data not preserved");
                end else $display("  ok T23c Msg data preserved");
                chki("T23c Msg up ndw (4th hdr DW)", c0_n[i], 1);
                chki("T23c Msg up type Posted", c0_t[i], 1);
                repeat (10) @(posedge clk);
                chki("T23c Msg rel cnt", a_rel_cnt, r0 + 1);
                chk8("T23c Msg rel ch(P)", {6'd0, a_rel_ch_l}, 8'd0);
                chki("T23c Msg rel hd", a_rel_hd_l, 0);
                chki("T23c Msg rel ndw", a_rel_ndw_l, 0);
            end

            // ---------------- T24: A 通路 1DW MemRd UR BC/LA ----------------
            $display("[T24] A 通路 1DW MemRd UR 全 16 种 FirstBE (3DW/4DW) + len>1 边界");
            repeat (20) @(posedge clk);
            t = u_ur;
            for (j = 0; j < 16; j = j + 1) begin
                fb = j[3:0];
                i = cnt0;
                mk_mem3(8'h00, 8'h00, 8'h10, 8'hC0 + j, {4'h0, fb}, 32'h0000_0014, 8'h01);
                send_u(h, 128'd0);
                wait0(i + 1);
                chk8("T24 3DW ft", c0_h[i][7:0], 8'h0A);
                chk8("T24 3DW st", c0_h[i][55:48], 8'h20);
                chk8("T24 3DW bc", c0_h[i][63:56], calc_bc_1dw(fb));
                chk8("T24 3DW la", c0_h[i][95:88], 8'h14 + calc_la_lo(fb));
                chk8("T24 3DW tag", c0_h[i][87:80], 8'hC0 + j);
                chki("T24 3DW ndw", c0_n[i], 0);
                chki("T24 3DW type", c0_t[i], 0);
                i = cnt0;
                mk_mem4(8'h20, 8'h00, 8'h10, 8'hD0 + j, {4'h0, fb}, 32'h0000_0014, 32'h0000_0000, 8'h01);
                send_u(h, d);
                wait0(i + 1);
                chk8("T24 4DW ft", c0_h[i][7:0], 8'h0A);
                chk8("T24 4DW st", c0_h[i][55:48], 8'h20);
                chk8("T24 4DW bc", c0_h[i][63:56], calc_bc_1dw(fb));
                chk8("T24 4DW la", c0_h[i][95:88], 8'h14 + calc_la_lo(fb));
                chk8("T24 4DW tag", c0_h[i][87:80], 8'hD0 + j);
                chki("T24 4DW ndw", c0_n[i], 0);
                chki("T24 4DW type", c0_t[i], 0);
            end
            // Length>1DW MemRd UR: BC=4 / LA=0 (3DW/4DW)
            i = cnt0;
            mk_mem3(8'h00, 8'h00, 8'h10, 8'hE0, 8'h0F, 32'h0000_0014, 8'h02);
            send_u(h, 128'd0);
            wait0(i + 1);
            chk8("T24 3DW len2 ft", c0_h[i][7:0], 8'h0A);
            chk8("T24 3DW len2 st", c0_h[i][55:48], 8'h20);
            chk8("T24 3DW len2 bc", c0_h[i][63:56], 8'h04);
            chk8("T24 3DW len2 la", c0_h[i][95:88], 8'h00);
            chk8("T24 3DW len2 tag", c0_h[i][87:80], 8'hE0);
            chki("T24 3DW len2 ndw", c0_n[i], 0);
            i = cnt0;
            mk_mem4(8'h20, 8'h00, 8'h10, 8'hE1, 8'h0F, 32'h0000_0014, 32'h0000_0000, 8'h02);
            send_u(h, d);
            wait0(i + 1);
            chk8("T24 4DW len2 ft", c0_h[i][7:0], 8'h0A);
            chk8("T24 4DW len2 st", c0_h[i][55:48], 8'h20);
            chk8("T24 4DW len2 bc", c0_h[i][63:56], 8'h04);
            chk8("T24 4DW len2 la", c0_h[i][95:88], 8'h00);
            chk8("T24 4DW len2 tag", c0_h[i][87:80], 8'hE1);
            chki("T24 4DW len2 ndw", c0_n[i], 0);
            chki("T24 u_ur +34", u_ur, t + 34);

            // ---------------- T25: B 通路 link_down 边界 ----------------
            $display("[T25] B 通路 link_down: 本地配置可读 / Cfg+MemRd UR / posted 丢弃");
            repeat (20) @(posedge clk);
            @(negedge clk); d0_link_up = 1'b0;
            repeat (5) @(posedge clk);
            // T25a: b_local 仍可完成 (down0 bus=1 devfn=0), 无 stat_ur
            j = cnt0; t = a_ur;
            mk_cfg(8'h05, 8'h00, 8'h10, 8'hF0, 8'h0F, 8'h01, 8'h00, 10'd0, 8'h01);
            send_u(h, 128'd0);
            wait0(j + 1);
            chk8("T25a local ft", c0_h[j][7:0], 8'h4A);
            chk8("T25a local st", c0_h[j][55:48], 8'h00);
            chk8("T25a local bc", c0_h[j][63:56], 8'h04);
            chk8("T25a local la", c0_h[j][95:88], 8'h00);
            chk8("T25a local tag", c0_h[j][87:80], 8'hF0);
            chki("T25a local ndw", c0_n[j], 1);
            chk32("T25a local data", c0_d[j][31:0], 32'h8012_10EE);
            chki("T25a local no stat_ur", a_ur, t);

            // T25b: Type1 Cfg 到 Secondary(bus=2) -> UR (BC=4/LA=0)
            i = cnt0; t = a_ur;
            mk_cfg(8'h05, 8'h00, 8'h10, 8'hF1, 8'h0F, 8'h02, 8'h00, 10'd0, 8'h01);
            send_u(h, 128'd0);
            wait0(i + 1);
            chk8("T25b sec cfg ft", c0_h[i][7:0], 8'h0A);
            chk8("T25b sec cfg st", c0_h[i][55:48], 8'h20);
            chk8("T25b sec cfg bc", c0_h[i][63:56], 8'h04);
            chk8("T25b sec cfg la", c0_h[i][95:88], 8'h00);
            chk8("T25b sec cfg tag", c0_h[i][87:80], 8'hF1);
            chki("T25b sec cfg ndw", c0_n[i], 0);
            chki("T25b sec cfg type", c0_t[i], 0);
            chki("T25b down stat_ur +1", a_ur, t + 1);

            // T25c: Type1 Cfg 非 0 devfn (bus=1 devfn=1) -> down0 UR
            i = cnt0; t = a_ur;
            mk_cfg(8'h05, 8'h00, 8'h10, 8'hF2, 8'h0F, 8'h01, 8'h01, 10'd0, 8'h01);
            send_u(h, 128'd0);
            wait0(i + 1);
            chk8("T25c devfn1 cfg ft", c0_h[i][7:0], 8'h0A);
            chk8("T25c devfn1 cfg st", c0_h[i][55:48], 8'h20);
            chk8("T25c devfn1 cfg bc", c0_h[i][63:56], 8'h04);
            chk8("T25c devfn1 cfg la", c0_h[i][95:88], 8'h00);
            chk8("T25c devfn1 cfg tag", c0_h[i][87:80], 8'hF2);
            chki("T25c devfn1 cfg ndw", c0_n[i], 0);
            chki("T25c devfn1 cfg type", c0_t[i], 0);
            chki("T25c down stat_ur +1", a_ur, t + 1);

            // T25d: 3DW MemRd 到 down0 (全 16 种 FirstBE) -> UR BC/LA
            for (j = 0; j < 16; j = j + 1) begin
                fb = j[3:0];
                i = cnt0; t = a_ur;
                mk_mem3(8'h00, 8'h00, 8'h10, 8'h20 + j, {4'h0, fb}, 32'hDFB0_0014, 8'h01);
                send_u(h, 128'd0);
                wait0(i + 1);
                chk8("T25d memrd ft", c0_h[i][7:0], 8'h0A);
                chk8("T25d memrd st", c0_h[i][55:48], 8'h20);
                chk8("T25d memrd bc", c0_h[i][63:56], calc_bc_1dw(fb));
                chk8("T25d memrd la", c0_h[i][95:88], 8'h14 + calc_la_lo(fb));
                chk8("T25d memrd tag", c0_h[i][87:80], 8'h20 + j);
                chki("T25d memrd ndw", c0_n[i], 0);
                chki("T25d memrd type", c0_t[i], 0);
                chki("T25d down stat_ur +1", a_ur, t + 1);
            end
            // Length>1DW -> BC=4 / LA=0
            i = cnt0; t = a_ur;
            mk_mem3(8'h00, 8'h00, 8'h10, 8'h35, 8'h0F, 32'hDFB0_0014, 8'h02);
            send_u(h, 128'd0);
            wait0(i + 1);
            chk8("T25d len2 ft", c0_h[i][7:0], 8'h0A);
            chk8("T25d len2 st", c0_h[i][55:48], 8'h20);
            chk8("T25d len2 bc", c0_h[i][63:56], 8'h04);
            chk8("T25d len2 la", c0_h[i][95:88], 8'h00);
            chk8("T25d len2 tag", c0_h[i][87:80], 8'h35);
            chki("T25d len2 ndw", c0_n[i], 0);
            chki("T25d down stat_ur +1", a_ur, t + 1);

            // T25e: posted MemWr/Msg/Cpl/IO 全丢弃, 无上行反馈, stat_ur 不增
            repeat (10) @(posedge clk);
            // 主机经 up/down0 B 通路发 Posted MemWr (link_down) -> 丢弃
            b0 = cnt0; b1 = cnt1; b2 = cnt2; bur = a_ur; bfw = a_fw;
            mk_mem3(8'h40, 8'h00, 8'h10, 8'h36, 8'h0F, 32'hDFB0_0000, 8'h01);
            d = {96'd0, 32'h1357_9BDF};
            send_u(h, d);
            repeat (60) @(posedge clk);
            chki("T25e hostmemwr no up out", cnt0, b0);
            chki("T25e hostmemwr no d0tx", cnt1, b1);
            chki("T25e hostmemwr no d1tx", cnt2, b2);
            chki("T25e hostmemwr no ur", a_ur, bur);
            chki("T25e hostmemwr no fwd", a_fw, bfw);

            // 直注 down0 B 通路: Posted MemWr
            b0 = cnt0; b1 = cnt1; b2 = cnt2; bur = a_ur; bfw = a_fw;
            mk_mem3(8'h40, 8'h00, 8'h10, 8'h37, 8'h0F, 32'hDFB0_0000, 8'h01);
            d = {96'd0, 32'hAAAA_5555};
            inj_d0(h, d, 3'd1);
            repeat (40) @(posedge clk);
            chki("T25e inj MemWr no up", cnt0, b0);
            chki("T25e inj MemWr no d0tx", cnt1, b1);
            chki("T25e inj MemWr no d1tx", cnt2, b2);
            chki("T25e inj MemWr no ur", a_ur, bur);
            chki("T25e inj MemWr no fwd", a_fw, bfw);

            // 直注 down0 B 通路: Msg (4DW 头, tp=10000, ndw=1)
            b0 = cnt0; b1 = cnt1; b2 = cnt2; bur = a_ur; bfw = a_fw;
            mk_mem4(8'h30, 8'h00, 8'h10, 8'h38, 8'h0F, 32'h1122_3344, 32'h0000_0000, 8'h01);
            inj_d0(h, d, 3'd1);
            repeat (40) @(posedge clk);
            chki("T25e inj Msg no up", cnt0, b0);
            chki("T25e inj Msg no d0tx", cnt1, b1);
            chki("T25e inj Msg no d1tx", cnt2, b2);
            chki("T25e inj Msg no ur", a_ur, bur);
            chki("T25e inj Msg no fwd", a_fw, bfw);

            // 直注 down0 B 通路: CplD
            b0 = cnt0; b1 = cnt1; b2 = cnt2; bur = a_ur; bfw = a_fw;
            mk_cpld(8'h39, 8'h00, 8'h10, 16'h0200, 32'h1234_5678);
            inj_d0(cpl, d, 3'd1);
            repeat (40) @(posedge clk);
            chki("T25e inj Cpl no up", cnt0, b0);
            chki("T25e inj Cpl no d0tx", cnt1, b1);
            chki("T25e inj Cpl no d1tx", cnt2, b2);
            chki("T25e inj Cpl no ur", a_ur, bur);
            chki("T25e inj Cpl no fwd", a_fw, bfw);

            // 直注 down0 B 通路: IO Read (tp=00010)
            b0 = cnt0; b1 = cnt1; b2 = cnt2; bur = a_ur; bfw = a_fw;
            mk_mem3(8'h02, 8'h00, 8'h10, 8'h3A, 8'h0F, 32'h0000_0010, 8'h01);
            inj_d0(h, 128'd0, 3'd0);
            repeat (40) @(posedge clk);
            chki("T25e inj IO no up", cnt0, b0);
            chki("T25e inj IO no d0tx", cnt1, b1);
            chki("T25e inj IO no d1tx", cnt2, b2);
            chki("T25e inj IO no ur", a_ur, bur);
            chki("T25e inj IO no fwd", a_fw, bfw);

            // T25f: 恢复 link_up=1, 校验正常转发/回环
            @(negedge clk); d0_link_up = 1'b1;
            repeat (10) @(posedge clk);
            i = cnt0; j = cnt1; b2 = cnt2;
            mk_mem3(8'h00, 8'h00, 8'h10, 8'h3B, 8'h0F, 32'hDFB0_0000, 8'h01);
            send_u(h, 128'd0);
            wait1(j + 1);
            chk8("T25f d0 tx ft", c1_h[j][7:0], 8'h00);
            chk8("T25f d0 tx tag", c1_h[j][55:48], 8'h3B);
            chki("T25f d0 tx type", c1_t[j], 2);
            chki("T25f d0 tx ndw", c1_n[j], 0);
            chki("T25f no d1 tx", cnt2, b2);
            mk_cpld(8'h3B, 8'h00, 8'h10, 16'h0200, 32'h2468_ACE0);
            send_a(cpl, d);
            wait0(i + 1);
            chk8("T25f up ft", c0_h[i][7:0], 8'h4A);
            chk8("T25f up tag", c0_h[i][87:80], 8'h3B);
            chk32("T25f up data", c0_d[i][31:0], 32'h2468_ACE0);
            repeat (20) @(posedge clk);
            chki("T25f no extra up", cnt0, i + 1);

            // ---------------- T26 (E55 离线复现) ----------------
            $display("[T26] E55 离线复现: 主机视角 down0 0x44 PMCSR/0x04 Command 写读");
            repeat (20) @(posedge clk);
            begin : t26
                integer u_ur0, u_fw0, d0_ur0, d0_fw0, d1_ur0, d1_fw0;
                integer wr0, n1, n2, jj;
                u_ur0 = u_ur; u_fw0 = u_fw;
                d0_ur0 = a_ur; d0_fw0 = a_fw;
                d1_ur0 = b_ur; d1_fw0 = b_fw;

                // T26a: 上行端口经 Type0(devfn=0) 学习 Primary=1
                i = cnt0; j = u_fw;
                mk_cfg(8'h04, 8'h00, 8'h10, 8'h10, 4'hF, 8'h01, 8'h00, 10'd0, 8'h01);
                send_u(h, 128'd0);
                wait0(i + 1);
                chk8 ("T26a learn ft",     c0_h[i][7:0],   8'h4A);
                chk8 ("T26a learn len",    c0_h[i][31:24], 8'h01);
                chk8 ("T26a learn bc",     c0_h[i][63:56], 8'h04);
                chk8 ("T26a learn status", c0_h[i][55:48], 8'h00);
                chk8 ("T26a learn cidlo",  c0_h[i][47:40], 8'h00);
                chk8 ("T26a learn cidhi",  c0_h[i][39:32], 8'h01);
                chk8 ("T26a learn tag",    c0_h[i][87:80], 8'h10);
                chki("T26a learn type",    c0_t[i],        0);
                chki("T26a learn ndw",     c0_n[i],        1);
                chk32("T26a learn data",   c0_d[i][31:0],  32'h8011_10EE);
                chk8 ("T26a u_pri",        u_pri,          8'h01);
                chki("T26a u_fw 不变",     u_fw,           j);

                // T26b: Type0 bus=1 dev0 写 up 0x18=00070501 并读回
                i = cnt0; j = u_fw;
                mk_cfg(8'h44, 8'h00, 8'h10, 8'h11, 4'hF, 8'h01, 8'h00, 10'd6, 8'h01);
                d = {96'd0, 32'h0007_0501};
                send_u(h, d);
                wait0(i + 1);
                chk8 ("T26b up18 ft",     c0_h[i][7:0],   8'h0A);
                chk8 ("T26b up18 bc",     c0_h[i][63:56], 8'h04);
                chk8 ("T26b up18 status", c0_h[i][55:48], 8'h00);
                chk8 ("T26b up18 cidhi",  c0_h[i][39:32], 8'h01);
                chk8 ("T26b up18 tag",    c0_h[i][87:80], 8'h11);
                chki("T26b up18 ndw",     c0_n[i],        0);
                chki("T26b u_fw 不变",    u_fw,           j);
                u_rd(8'h12, 8'h01, 8'h00, 10'd6, 32'h0007_0501, "T26b up 0x18 读回");
                chk8 ("T26b u_sec",       u_sec,          8'h05);
                chk8 ("T26b u_sub",       u_sub,          8'h07);
                chk8 ("T26b d0_pri",      a_pri,          8'h05);
                chk8 ("T26b d1_pri",      b_pri,          8'h05);

                // T26c: d0_link_up=1: 主机写 down0 0x44=0/1/2/3/0 读回 + 0x04=FFFFFFFF/0
                $display("[T26c] d0_link_up=1: bus5 dev0 写 0x44=0/1/2/3/0 + 读回; 0x04=FFFFFFFF/0");
                wr0 = wr44_commit_cnt;
                t26_wr1(8'h20, 4'hF, 8'h05, 8'h00, 10'd17, 32'h0000_0000, "T26c 0x44 wr 0");
                chki("T26c 0x44 commit 1", wr44_commit_cnt, wr0 + 1);
                t26_rd1(8'h21, 8'h05, 8'h00, 10'd17, 32'h0000_0008, "T26c 0x44 rd D0");
                t26_wr1(8'h22, 4'hF, 8'h05, 8'h00, 10'd17, 32'h0000_0001, "T26c 0x44 wr 1");
                chki("T26c 0x44 commit 2", wr44_commit_cnt, wr0 + 2);
                t26_rd1(8'h23, 8'h05, 8'h00, 10'd17, 32'h0000_0009, "T26c 0x44 rd D1");
                t26_wr1(8'h24, 4'hF, 8'h05, 8'h00, 10'd17, 32'h0000_0002, "T26c 0x44 wr 2");
                chki("T26c 0x44 commit 3", wr44_commit_cnt, wr0 + 3);
                t26_rd1(8'h25, 8'h05, 8'h00, 10'd17, 32'h0000_000A, "T26c 0x44 rd D2");
                t26_wr1(8'h26, 4'hF, 8'h05, 8'h00, 10'd17, 32'h0000_0003, "T26c 0x44 wr 3");
                chki("T26c 0x44 commit 4", wr44_commit_cnt, wr0 + 4);
                t26_rd1(8'h27, 8'h05, 8'h00, 10'd17, 32'h0000_000B, "T26c 0x44 rd D3");
                t26_wr1(8'h28, 4'hF, 8'h05, 8'h00, 10'd17, 32'h0000_0000, "T26c 0x44 wr 0b");
                chki("T26c 0x44 commit 5", wr44_commit_cnt, wr0 + 5);
                t26_rd1(8'h29, 8'h05, 8'h00, 10'd17, 32'h0000_0008, "T26c 0x44 rd D0b");
                wr0 = wr04_commit_cnt;
                t26_wr1(8'h2A, 4'hF, 8'h05, 8'h00, 10'd1, 32'hFFFF_FFFF, "T26c 0x04 wr F");
                chki("T26c 0x04 commit 1", wr04_commit_cnt, wr0 + 1);
                t26_rd1(8'h2B, 8'h05, 8'h00, 10'd1, 32'h0010_0547, "T26c 0x04 rd mask");
                t26_wr1(8'h2C, 4'hF, 8'h05, 8'h00, 10'd1, 32'h0000_0000, "T26c 0x04 wr 0");
                chki("T26c 0x04 commit 2", wr04_commit_cnt, wr0 + 2);
                t26_rd1(8'h2D, 8'h05, 8'h00, 10'd1, 32'h0010_0000, "T26c 0x04 rd 0");

                // T26d: switch_only 板态 d0_link_up=0, 重复同一写读序列
                $display("[T26d] d0_link_up=0 (switch_only 板态): 重复 0x44/0x04 写读");
                @(negedge clk); d0_link_up = 1'b0;
                repeat (8) @(posedge clk);
                wr0 = wr44_commit_cnt;
                t26_wr1(8'h40, 4'hF, 8'h05, 8'h00, 10'd17, 32'h0000_0000, "T26d 0x44 wr 0");
                chki("T26d 0x44 commit 1", wr44_commit_cnt, wr0 + 1);
                t26_rd1(8'h41, 8'h05, 8'h00, 10'd17, 32'h0000_0008, "T26d 0x44 rd D0");
                t26_wr1(8'h42, 4'hF, 8'h05, 8'h00, 10'd17, 32'h0000_0001, "T26d 0x44 wr 1");
                chki("T26d 0x44 commit 2", wr44_commit_cnt, wr0 + 2);
                t26_rd1(8'h43, 8'h05, 8'h00, 10'd17, 32'h0000_0009, "T26d 0x44 rd D1");
                t26_wr1(8'h44, 4'hF, 8'h05, 8'h00, 10'd17, 32'h0000_0002, "T26d 0x44 wr 2");
                chki("T26d 0x44 commit 3", wr44_commit_cnt, wr0 + 3);
                t26_rd1(8'h45, 8'h05, 8'h00, 10'd17, 32'h0000_000A, "T26d 0x44 rd D2");
                t26_wr1(8'h46, 4'hF, 8'h05, 8'h00, 10'd17, 32'h0000_0003, "T26d 0x44 wr 3");
                chki("T26d 0x44 commit 4", wr44_commit_cnt, wr0 + 4);
                t26_rd1(8'h47, 8'h05, 8'h00, 10'd17, 32'h0000_000B, "T26d 0x44 rd D3");
                t26_wr1(8'h48, 4'hF, 8'h05, 8'h00, 10'd17, 32'h0000_0000, "T26d 0x44 wr 0b");
                chki("T26d 0x44 commit 5", wr44_commit_cnt, wr0 + 5);
                t26_rd1(8'h49, 8'h05, 8'h00, 10'd17, 32'h0000_0008, "T26d 0x44 rd D0b");
                wr0 = wr04_commit_cnt;
                t26_wr1(8'h4A, 4'hF, 8'h05, 8'h00, 10'd1, 32'hFFFF_FFFF, "T26d 0x04 wr F");
                chki("T26d 0x04 commit 1", wr04_commit_cnt, wr0 + 1);
                t26_rd1(8'h4B, 8'h05, 8'h00, 10'd1, 32'h0010_0547, "T26d 0x04 rd mask");
                t26_wr1(8'h4C, 4'hF, 8'h05, 8'h00, 10'd1, 32'h0000_0000, "T26d 0x04 wr 0");
                chki("T26d 0x04 commit 2", wr04_commit_cnt, wr0 + 2);
                t26_rd1(8'h4D, 8'h05, 8'h00, 10'd1, 32'h0010_0000, "T26d 0x04 rd 0");

                // T26e: ld_rdy=0 反压: 8 条背靠背 down0 0x44 写不丢包/按序/恰好提交 8 次
                $display("[T26e] ld_rdy=0 反压: 8 条背靠背 down0 0x44 写");
                repeat (20) @(posedge clk);
                wr0 = wr44_commit_cnt;
                j = u_fw;
                i = cnt0; n1 = cnt1; n2 = cnt2;
                @(negedge clk);
                u_ld_rdy = 1'b0;
                u_rx_vld = 1'b1;
                for (jj = 0; jj < 8; jj = jj + 1) begin
                    mk_cfg(8'h45, 8'h00, 8'h10, 8'h30 + jj, 4'hF, 8'h05, 8'h00, 10'd17, 8'h01);
                    d = {96'd0, 30'd0, jj[1:0]};
                    u_rx_hdr = h; u_rx_dw = d;
                    @(negedge clk);
                end
                u_rx_vld = 1'b0; u_rx_hdr = 96'd0; u_rx_dw = 128'd0;
                repeat (120) @(posedge clk);
                chki("T26e stall no capture", cnt0, i);
                chki("T26e 8 commits", wr44_commit_cnt, wr0 + 8);
                chki("T26e up fw +8", u_fw, j + 8);
                chki("T26e no d0 tx", cnt1, n1);
                chki("T26e no d1 tx", cnt2, n2);
                if (u_ld_vld !== 1'b1) fail("T26e ld_vld should hold while ld_rdy=0");
                if (u_ld_hdr[87:80] !== 8'h30) fail("T26e held first tag mismatch");
                if (u_ld_hdr[7:0] !== 8'h0A) fail("T26e held first ft mismatch");
                @(negedge clk); u_ld_rdy = 1'b1;
                wait0(i + 8);
                for (jj = 0; jj < 8; jj = jj + 1) begin
                    chk8 ("T26e burst ft",     c0_h[i+jj][7:0],   8'h0A);
                    chk8 ("T26e burst tag",    c0_h[i+jj][87:80], 8'h30 + jj);
                    chk8 ("T26e burst status", c0_h[i+jj][55:48], 8'h00);
                    chk8 ("T26e burst cidlo",  c0_h[i+jj][47:40], 8'h00);
                    chk8 ("T26e burst cidhi",  c0_h[i+jj][39:32], 8'h05);
                    chk8 ("T26e burst bc",     c0_h[i+jj][63:56], 8'h04);
                    chk8 ("T26e burst len",    c0_h[i+jj][31:24], 8'h00);
                    chki("T26e burst ndw",     c0_n[i+jj],        0);
                    chki("T26e burst type",    c0_t[i+jj],        0);
                end
                repeat (20) @(posedge clk);
                chki("T26e no extra up", cnt0, i + 8);
                t26_rd1(8'h38, 8'h05, 8'h00, 10'd17, 32'h0000_000B, "T26e 0x44 rd final D3");
                @(negedge clk); d0_link_up = 1'b1;
                repeat (10) @(posedge clk);
                chki("T26 up ur 未增",  u_ur, u_ur0);
                chki("T26 up fw 增 37", u_fw, u_fw0 + 37);
                chki("T26 d0 ur 未增",  a_ur, d0_ur0);
                chki("T26 d0 fw 未增",  a_fw, d0_fw0);
                chki("T26 d1 ur 未增",  b_ur, d1_ur0);
                chki("T26 d1 fw 未增",  b_fw, d1_fw0);
            end

            $display("统计: up ur=%0d fwd=%0d | d0 ur=%0d fwd=%0d | d1 ur=%0d fwd=%0d",
                     u_ur, u_fw, a_ur, a_fw, b_ur, b_fw);
        end
    endtask

    // T26 leaves the upstream bridge at 01:00.0 with Secondary=5.
    task run_fault_tests;
        integer k, base, tx0, tx1, n_ur;
        reg [5:0] seen;
        begin
            $display("[T27] Reject Type 1 reads/writes to the upstream primary bus");
            u_rd1_ur(8'hD0, u_pri, 0, 0, "T27 CfgRd1 primary");
            base = cnt0;
            mk_cfg(8'h45, 0, 8'h10, 8'hD1, 15, u_pri, 0, 6, 1);
            send_u(h, 32'h00FF_AB01);
            wait0(base + 1);
            chk8("T27 CfgWr1 UR", c0_h[base][55:48], 8'h20);
            chk8("T27 CfgWr1 tag", c0_h[base][87:80], 8'hD1);
            u_rd(8'hD2, 1, 0, 6, 32'h0007_0501, "T27 no write to 0x18");

            $display("[T28] Downstream MemRd returns local UR");
            tx0 = cnt1; base = cnt0;
            mk_mem3(0, 6, 0, 8'hD3, 6, 32'h1234_0014, 1);
            send_a(h, 0);
            wait1(tx0 + 1);
            chk8("T28 UR status", c1_h[tx0][55:48], 8'h20);
            chk8("T28 requester", c1_h[tx0][71:64], 6);
            chk8("T28 tag", c1_h[tx0][87:80], 8'hD3);
            chk8("T28 BC", c1_h[tx0][63:56], 2);
            chk8("T28 LA", c1_h[tx0][95:88], 8'h15);
            repeat (30) @(posedge clk);
            chki("T28 no upstream packet", cnt0, base);

            $display("[T29] Overlap blocks both destinations until reprogrammed");
            u_wr(8'hD4, 15, 1, 0, 57, 32'hDFB0_0000, "T29 set overlap");
            u_rd(8'hD5, 1, 0, 58, 1, "T29 0xE8 conflict");
            base = cnt0; tx0 = cnt1; tx1 = cnt2;
            mk_mem3(0, 0, 16, 8'hD6, 15, 32'hDFB0_0004, 1);
            send_u(h, 0);
            mk_mem3(8'h40, 0, 16, 8'hD7, 15, 32'hDFB0_0004, 1);
            send_u(h, 32'h1122_3344);
            repeat (50) @(posedge clk);
            chki("T29 one reply", cnt0, base + 1);
            chk8("T29 read UR", c0_h[base][55:48], 8'h20);
            chk8("T29 read tag", c0_h[base][87:80], 8'hD6);
            chki("T29 no d0", cnt1, tx0);
            chki("T29 no d1", cnt2, tx1);
            u_wr(8'hD8, 15, 1, 0, 57, 32'hDFB0_1000, "T29 clear overlap");
            u_rd(8'hD9, 1, 0, 58, 0, "T29 0xE8 clear");

            $display("[T30] Drop link with blocked output, queued read, write and config");
            base = cnt0; tx0 = cnt1; n_ur = a_ur;
            @(negedge clk); a_ld_rdy = 0;
            mk_mem3(0, 0, 16, 8'hDB, 6, 32'hDFB0_0014, 1);
            send_u(h, 0);
            mk_mem3(0, 0, 16, 8'hDC, 15, 32'hDFB0_0004, 1);
            send_u(h, 0);
            mk_mem3(8'h40, 0, 16, 8'hDD, 15, 32'hDFB0_0008, 1);
            send_u(h, 32'hFEED_FACE);
            mk_cfg(8'h45, 0, 16, 8'hDE, 15, a_sec, 0, 1, 1);
            send_u(h, 6);
            repeat (50) @(posedge clk);
            chki("T30 blocked", a_ld_vld, 1);
            chk8("T30 output tag", a_ld_hdr[55:48], 8'hDB);
            @(negedge clk); d0_link_up = 0;
            @(negedge clk); d0_link_up = 1; a_ld_rdy = 1;
            repeat (90) @(posedge clk);
            chki("T30 no stale TX", cnt1, tx0);
            chki("T30 exactly three URs", cnt0, base + 3);
            chki("T30 UR count", a_ur, n_ur + 3);
            for (k = 0; k < 3; k = k + 1) begin
                chk8("T30 Cpl", c0_h[base+k][7:0], 8'h0A);
                chk8("T30 UR", c0_h[base+k][55:48], 8'h20);
                chk8("T30 tag", c0_h[base+k][87:80], (k == 2) ? 8'hDE : 8'hDB + k);
            end
            chk8("T30 first BC", c0_h[base][63:56], 2);
            chk8("T30 first LA", c0_h[base][95:88], 8'h15);

            // An already accepted read belongs to DL. A falling link must not
            // generate another response or resend it on the next link.
            base = cnt0; tx0 = cnt1;
            mk_mem3(0, 0, 16, 8'hDF, 15, 32'hDFB0_0000, 1);
            send_u(h, 0);
            wait1(tx0 + 1);
            @(negedge clk); d0_link_up = 0;
            repeat (4) @(negedge clk);
            d0_link_up = 1;
            repeat (40) @(posedge clk);
            chki("T30 no UR after DL handshake", cnt0, base);
            chki("T30 no duplicate TX", cnt1, tx0 + 1);

            $display("[T31] Full tq, B pending, fabric slot pending, return backpressure");
            base = cnt0; tx0 = cnt1;
            @(negedge clk); a_ld_rdy = 0; block_return = 1;
            for (k = 0; k < 6; k = k + 1) begin
                mk_mem3(0, 0, 16, 8'hE0+k, 15, 32'hDFB0_0000, 1);
                send_u(h, 0);
            end
            mk_mem3(8'h40, 0, 16, 8'hE6, 15, 32'hDFB0_0004, 1);
            send_u(h, 32'hBAD0_DADA);
            repeat (60) @(posedge clk);
            chki("T31 full tq", u_d0.tq_full, 1);
            chki("T31 waiting B", u_d0.b_in_pt, 1);
            chki("T31 waiting fabric", f2a_vld, 1);
            @(negedge clk); d0_link_up = 0;
            @(negedge clk); d0_link_up = 1; a_ld_rdy = 1;
            repeat (50) @(posedge clk);
            chki("T31 full fq", u_d0.fq_full, 1);
            @(negedge clk); block_return = 0;
            repeat (120) @(posedge clk);
            chki("T31 no stale TX", cnt1, tx0);
            chki("T31 six URs", cnt0, base + 6);
            seen = 0;
            for (k = 0; k < 6; k = k + 1) begin
                chk8("T31 status", c0_h[base+k][55:48], 8'h20);
                seen[c0_h[base+k][87:80] - 8'hE0] = 1'b1;
            end
            chki("T31 each tag once", seen, 63);
            mk_mem3(8'h40, 0, 16, 8'hE7, 15, 32'hDFB0_0004, 1);
            send_u(h, 32'hCAFE_BABE);
            wait1(tx0 + 1);
            chk8("T31 fresh tag", c1_h[tx0][55:48], 8'hE7);
            chk32("T31 fresh data", c1_d[tx0][31:0], 32'hCAFE_BABE);
        end
    endtask
endmodule
