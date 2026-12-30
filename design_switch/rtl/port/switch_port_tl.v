`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// switch_port_tl.v -- 交换机端口 TL 层 (链路 MAC <-> 交换矩阵)
//
// 角色 (IS_UP):
//   1 = 上行端口 (主机侧):
//       * E53: Primary Bus 不再写死, 从链路上的 Type0 配置请求 (devfn=0) 学习。
//         PCIe 规则: 根端口只对"目标总线==其下游总线"的配置访问发 Type0,
//         因此上行链路上收到的 Type0(devfn=0) 必定是发给本端口的; 真实主机
//         把它分配在 bus1, 而仿真旧拓扑是 bus0, 学习后两者都能工作。
//         学习到的 Primary 用于 Completer ID 和 0x18 回读。Secondary/Subordinate
//         复位为 0, 由主机写 0x18 动态分配 (E54, 见 switch_cfg_type1.v);
//         down 端口的 Primary 跟随 up 的 Secondary, 下行路由随主机分配自动生效。
//       * 链路来的配置请求: 仅 Type0 DevFn=0 -> 本地完成 (Type1 桥);
//         总线号==down 端口 Primary -> 按 devfn 选 down0/down1;
//         总线号落在 down 端口 Secondary..Subordinate -> 送对应 down 端口;
//         其余 -> UR。
//       * 链路来的内存请求: 唯一命中 4KB 窗口0/窗口1 -> down0/down1;
//         未命中: 读 -> UR, 写 -> 丢弃 (posted, Spec 2.2.9)。
//       * 矩阵来的 Cpl/Msg 原样发链路, 其它丢弃。
//   0 = 下行端口 (EP 侧):
//       * 链路来的 MemWr/Cpl/Msg 送回矩阵 (dst=0, 上行);
//         链路来的配置请求和未支持的 MemRd -> UR (记 stat_ur)。
//       * 矩阵来的 Type1 配置: 总线号==Secondary -> 改写 Type0 下发 EP
//                           (E53: 保留 Bus 号, 只清 DevFn, 使 EP 的
//                            Completer ID 正确);
//                           总线号==Primary 且 dev==自己 -> 本地完成, Cpl 回矩阵;
//                           其它总线号 -> UR 回矩阵。
//       * 矩阵来的 Mem/Msg -> 原样下发 EP。
//
// 结构:
//   * 入站 FIFO (链路->处理) 8 深, 与 dl_fc 通告的 8 个 NP 头信用匹配。
//   * 出站队列: tq (->链路) 4 深, fq (->矩阵) 4 深。
//   * 两条**独立** FSM:
//       A 通路: 链路 -> {矩阵 | 本地配置完成 -> 链路} (UR 也在此)
//       B 通路: 矩阵 -> {链路 | 本地配置完成 -> 矩阵}
//     两条通路的目的队列交叉, 用固定优先级仲裁 (tq: B 优先, fq: A 优先),
//     避免 "上行被下行请求堵住" 的环状等待 (详见 docs/02_architecture.md)。
//   * 本地配置读需要 2 拍 (同步读 RAM), 期间只占用本通路。
//
// 头字段位序沿用 Gen1 16-bit 数据通路 (与 tl_cfg.v 完全一致):
//   byte0=hdr[7:0]=Fmt/Type; byte4=hdr[39:32]=RequesterID[15:8](Bus);
//   byte5=hdr[47:40]=RequesterID[7:0](DevFn); byte6=hdr[55:48]=Tag;
//   byte7[3:0]=hdr[59:56]=FirstBE; byte8=hdr[71:64]=配置 Bus / Mem 地址[31:24];
//   byte9=hdr[79:72]=配置 DevFn; byte10[3:0]=hdr[83:80]=ExtReg;
//   byte11[7:2]=hdr[95:90]=Reg[7:2]。
//   Length[9:0] = {hdr[17:16], hdr[31:24]} (byte3=Length[7:0], 与 tl_cfg 生成的
//   CplD/MSI 头 8'h01 吻合; 注意 dl_rx 内部信用计数用的公式与此不同)。
//-----------------------------------------------------------------------------
module switch_port_tl #(
    parameter        IS_UP       = 1,
    parameter [7:0]  PRI_BUS_DEF = 8'd0,
    parameter [2:0]  DEV_NUM     = 3'd0,
    parameter [15:0] DEVICE_ID   = 16'h8011,
    parameter [3:0]  PORT_TYPE   = 4'h5,
    parameter [31:0] WIN0_DEF    = 32'hDFB0_0000,
    parameter [31:0] WIN1_DEF    = 32'hDFB0_1000
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         link_up,

    // ---- 链路 RX (dl_rx 递交: 单拍 vld + 12B 头 + 头后 <=4DW) ----
    input  wire         rx_tlp_vld,
    input  wire [11:0]  rx_tlp_seq,
    input  wire [95:0]  rx_tlp_hdr,
    input  wire [127:0] rx_tlp_dw,

    // ---- 链路 TX (dl_tx 加载: valid/ready 握手) ----
    output wire         ld_vld,
    output reg  [95:0]  ld_hdr,
    output reg  [127:0] ld_data,
    output reg  [2:0]   ld_ndw,
    output reg  [1:0]   ld_type,
    input  wire         ld_rdy,
    // 入站 TLP 从 rq 弹出(消费)时释放信用元数据 (单拍, 0=P 1=NP 2=Cpl)
    output reg          rc_rel_vld,
    output reg  [1:0]   rc_rel_ch,
    output reg          rc_rel_has_data,
    output reg  [5:0]   rc_rel_ndw,

    // ---- 到矩阵 ----
    output wire         p2f_vld,
    output wire [95:0]  p2f_hdr,
    output wire [127:0] p2f_dw,
    output wire [2:0]   p2f_ndw,
    output wire [1:0]   p2f_dst,
    input  wire         p2f_rdy,

    // ---- 从矩阵 ----
    input  wire         f2p_vld,
    input  wire [95:0]  f2p_hdr,
    input  wire [127:0] f2p_dw,
    input  wire [2:0]   f2p_ndw,
    input  wire [1:0]   f2p_dst,
    output wire         f2p_rdy,

    // ---- 下行端口路由信息 (仅 up 端口使用; down 端口 tie 0) ----
    input  wire [7:0]   d0_pri,
    input  wire [7:0]   d0_sec,
    input  wire [7:0]   d0_sub,
    input  wire [7:0]   d1_pri,
    input  wire [7:0]   d1_sec,
    input  wire [7:0]   d1_sub,

    // ---- 本端口 Type1 路由输出 ----
    input  wire [7:0]   pri_bus,        // Primary Bus (up 端口接 PRI_BUS_DEF, down 端口接 up.o_sec)
    output wire [7:0]   o_pri,
    output wire [7:0]   o_sec,
    output wire [7:0]   o_sub,
    output wire [31:0]  o_w0,
    output wire [31:0]  o_w1,

    output reg  [15:0]  stat_ur,
    output reg  [15:0]  stat_fwd
);

    // =====================================================================
    // 0. Type1 配置空间 (单访问端口; up 端口只由 A 通路访问, down 只由 B 通路访问)
    // =====================================================================
    reg         acc_v, acc_wr;
    reg  [9:0]  acc_off;
    reg  [31:0] acc_wd;
    reg  [3:0]  acc_be;
    wire [31:0] acc_rd;

    // A/B 通路各自的配置访问请求 (同一端口内互斥, 见文件头)
    reg         ca_v, ca_wr;
    reg  [9:0]  ca_off;
    reg  [31:0] ca_wd;
    reg  [3:0]  ca_be;
    reg         cb_v, cb_wr;
    reg  [9:0]  cb_off;
    reg  [31:0] cb_wd;
    reg  [3:0]  cb_be;

    // ---- E53: 上行端口的 Primary Bus 从 Type0 配置请求学习 ----
    reg  [7:0]  up_bus;                       // 学到的 Primary (复位 = PRI_BUS_DEF)
    wire [7:0]  pri_i = IS_UP ? up_bus : pri_bus;

    switch_cfg_type1 #(
        .DEVICE_ID    (DEVICE_ID),
        .DEV_NUM      (DEV_NUM),
        .PORT_TYPE    (PORT_TYPE),
        .WIN0_DEF     (WIN0_DEF),
        .WIN1_DEF     (WIN1_DEF)
    ) u_cfg (
        .clk      (clk),
        .rst_n    (rst_n),
        .pri_bus  (pri_i),
        .acc_vld  (acc_v),
        .acc_wr   (acc_wr),
        .acc_off  (acc_off),
        .acc_wdata(acc_wd),
        .acc_be   (acc_be),
        .acc_rdata(acc_rd),
        .o_pri    (o_pri),
        .o_sec    (o_sec),
        .o_sub    (o_sub),
        .o_w0     (o_w0),
        .o_w1     (o_w1)
    );

    // =====================================================================
    // 1. 入站 FIFO: 链路 -> 处理 (8 深)
    // =====================================================================
    (* ram_style = "distributed" *) reg [95:0]  rq_h [0:7];
    (* ram_style = "distributed" *) reg [127:0] rq_d [0:7];
    reg [3:0] rq_w, rq_r;
    wire rq_empty = (rq_w == rq_r);
    wire rq_full  = (rq_w[3] != rq_r[3]) && (rq_w[2:0] == rq_r[2:0]);

    // =====================================================================
    // 2. 出站队列: tq -> 链路 (4 深), fq -> 矩阵 (4 深)
    // =====================================================================
    (* ram_style = "distributed" *) reg [95:0]  tq_h [0:3];
    (* ram_style = "distributed" *) reg [127:0] tq_d [0:3];
    (* ram_style = "distributed" *) reg [2:0]   tq_n [0:3];
    reg [2:0] tq_w, tq_r;
    wire tq_empty = (tq_w == tq_r);
    wire tq_full  = (tq_w[2] != tq_r[2]) && (tq_w[1:0] == tq_r[1:0]);

    (* ram_style = "distributed" *) reg [95:0]  fq_h [0:3];
    (* ram_style = "distributed" *) reg [127:0] fq_d [0:3];
    (* ram_style = "distributed" *) reg [2:0]   fq_n [0:3];
    (* ram_style = "distributed" *) reg [1:0]   fq_s [0:3];
    reg [2:0] fq_w, fq_r;
    wire fq_empty = (fq_w == fq_r);
    wire fq_full  = (fq_w[2] != fq_r[2]) && (fq_w[1:0] == fq_r[1:0]);

    // ---- 推入仲裁: tq 上 B(完成/响应) 优先; fq 上 A(上行请求) 优先 ----
    // A/B 各自把要推的包放在 a_p*/b_p* 寄存器里, 在 A_PT/B_PT 等状态保持到被授权。
    reg  [95:0]  a_phdr; reg [127:0] a_pdw; reg [2:0] a_pndw;
    reg  [95:0]  b_phdr; reg [127:0] b_pdw; reg [2:0] b_pndw;
    reg  [1:0]   a_pdst; reg [1:0] b_pdst;

    reg  [2:0]   ast, bst;               // A/B 通路状态
    reg          a_ev_ur, a_ev_fw, b_ev_ur, b_ev_fw;   // 统计事件 (单拍)
    localparam [2:0] P_IDLE = 3'd0, P_DEC = 3'd1, P_RD = 3'd2,
                     P_RD2  = 3'd3, P_PT  = 3'd4, P_PF = 3'd5;

    wire a_take = (ast == P_IDLE) && !rq_empty;

    // 信用释放元数据: A 通路从 rq 弹出 (链路 RX 消费点) 时解码
    wire [95:0] rq_rel_hdr   = rq_h[rq_r[2:0]];
    wire [4:0]  rq_rel_type  = rq_rel_hdr[4:0];
    wire        rq_rel_has_d = rq_rel_hdr[6];
    wire [9:0]  rq_rel_len   = {rq_rel_hdr[17:16], rq_rel_hdr[31:24]};
    wire        rq_rel_cpl   = (rq_rel_type == 5'b01010);
    wire        rq_rel_post  = (rq_rel_hdr[4:3] == 2'b10) ||
                               ((rq_rel_type == 5'b00000) && rq_rel_has_d);
    wire [1:0]  rq_rel_ch_w  = rq_rel_cpl ? 2'd2 : (rq_rel_post ? 2'd0 : 2'd1);
    wire [5:0]  rq_rel_ndw_w = !rq_rel_has_d ? 6'd0 :
                               ((rq_rel_len > 10'd4) ? 6'd4 : {2'b00, rq_rel_len[3:0]});

    wire a_in_pt = (ast == P_PT);
    wire a_in_pf = (ast == P_PF);
    wire b_in_pt = (bst == P_PT);
    wire b_in_pf = (bst == P_PF);

    // 真正掉链才取消未握手的 TX。LTSSM 在 Recovery 期间保持 link_up。
    // 旧包由 B 通路逐个处理，期间即使重连也不能向 DL 或 tq 发新包。
    reg slot_valid, draining;
    wire tx_pending = slot_valid || !tq_empty;
    wire drain_tx = !IS_UP && (!link_up || draining) && tx_pending;
    wire tx_open = link_up && !drain_tx;
    wire tq_push_b = b_in_pt && !tq_full && tx_open;
    wire tq_push_a = a_in_pt && !tq_full && !b_in_pt && tx_open;
    wire tq_push   = tq_push_a || tq_push_b;
    wire tq_gnt_a  = tq_push_a;
    wire tq_gnt_b  = tq_push_b;

    wire fq_push_a = a_in_pf && !fq_full;
    wire fq_push_b = b_in_pf && !fq_full && !a_in_pf;
    wire fq_push   = fq_push_a || fq_push_b;
    wire fq_gnt_a  = fq_push_a;
    wire fq_gnt_b  = fq_push_b;

    wire [95:0]  tq_ph = tq_push_b ? b_phdr : a_phdr;
    wire [127:0] tq_pd = tq_push_b ? b_pdw  : a_pdw;
    wire [2:0]   tq_pn = tq_push_b ? b_pndw : a_pndw;
    wire [95:0]  fq_ph = fq_push_b ? b_phdr : a_phdr;
    wire [127:0] fq_pd = fq_push_b ? b_pdw  : a_pdw;
    wire [2:0]   fq_pn = fq_push_b ? b_pndw : a_pndw;
    // B 通路回矩阵的目标恒为上行端口 (dst=0); up 端口 B 通路只走 P_PT 不发 fq.
    wire [1:0]   fq_ps = fq_push_b ? 2'd0 : a_pdst;

    // 发往链路的流控类别 (0=Cpl 1=Posted 2=NP)
    function [1:0] tlp_ch;
        input [95:0] h;
        reg   [4:0]  t;
        reg          dat;
        begin
            t   = h[4:0];
            dat = h[6];
            if (t == 5'b01010)                      tlp_ch = 2'd0;
            else if ((t == 5'b00000 && dat) ||
                     (t == 5'b10000))               tlp_ch = 2'd1;
            else                                    tlp_ch = 2'd2;
        end
    endfunction

    // =====================================================================
    // 3. 队列写/弹 & 出站接口
    // =====================================================================
    reg [3:0] rq_w_d, rq_r_d;
    assign p2f_vld = !fq_empty;
    assign p2f_hdr = fq_h[fq_r[1:0]];
    assign p2f_dw  = fq_d[fq_r[1:0]];
    assign p2f_ndw = fq_n[fq_r[1:0]];
    assign p2f_dst = fq_s[fq_r[1:0]];
    assign f2p_rdy = (bst == P_IDLE) && !drain_tx;

    // 记录在矩阵输出槽等待期间遇到的掉链，避免重连后误发旧请求。
    reg stalled_down;
    always @(posedge clk) begin
        if (!rst_n) draining <= 1'b0;
        else draining <= drain_tx;
        if (!rst_n || IS_UP || !f2p_vld || f2p_rdy) stalled_down <= 1'b0;
        else if (!link_up) stalled_down <= 1'b1;
    end

    // 输出槽保持: ld_vld/ld_* 必须保持到 dl_tx 以 ld_vld && ld_rdy 确认消费;
    // 空闲或同拍被消费时可从 tq 装载下一条, 避免加载握手竞态丢包。
    assign ld_vld = slot_valid && tx_open;
    wire ld_take = ld_vld && ld_rdy;
    wire drain_take = drain_tx && slot_valid && (bst == P_IDLE);
    wire tq_slot_free = !slot_valid || ld_take || drain_take;
    wire tq_issue = rst_n && (link_up || drain_tx) && tq_slot_free && !tq_empty;
    wire fq_issue = p2f_rdy && !fq_empty;

    // E54: 下行端口 (IS_UP=0) 即使下行链路未训练 (无下游对端), 也必须能应答
    // 来自矩阵的本地 Type1 配置访问 (否则主机扫描下游桥会一直等到 Cfg 超时)。
    // 上行端口仍只在 link_up 后工作。fq(->矩阵) 与 B 通路因此只受 rst_n 门控。
    wire port_run = rst_n && (IS_UP ? link_up : 1'b1);

    always @(posedge clk) begin
        if (!port_run) begin
            rq_w <= 4'd0; rq_r <= 4'd0;
            tq_w <= 3'd0; tq_r <= 3'd0;
            fq_w <= 3'd0; fq_r <= 3'd0;
            rc_rel_vld <= 1'b0; rc_rel_ch <= 2'd0;
            rc_rel_has_data <= 1'b0; rc_rel_ndw <= 6'd0;
        end else begin
            rc_rel_vld <= 1'b0;
            // 入站 (满且同拍 A 通路弹出时允许复用刚释放槽位, 不丢包)
            if (rx_tlp_vld && (!rq_full || a_take)) begin
                rq_h[rq_w[2:0]] <= rx_tlp_hdr;
                rq_d[rq_w[2:0]] <= rx_tlp_dw;
                rq_w <= rq_w + 4'd1;
            end
            // tq 推入
            if (tq_push) begin
                tq_h[tq_w[1:0]] <= tq_ph;
                tq_d[tq_w[1:0]] <= tq_pd;
                tq_n[tq_w[1:0]] <= tq_pn;
                tq_w <= tq_w + 3'd1;
            end
            // fq 推入
            if (fq_push) begin
                fq_h[fq_w[1:0]] <= fq_ph;
                fq_d[fq_w[1:0]] <= fq_pd;
                fq_n[fq_w[1:0]] <= fq_pn;
                fq_s[fq_w[1:0]] <= fq_ps;
                fq_w <= fq_w + 3'd1;
            end
            // tq -> 链路 (A 通路出队)
            if (tq_issue) tq_r <= tq_r + 3'd1;
            // fq -> 矩阵
            if (fq_issue) fq_r <= fq_r + 3'd1;
            // A 通路取入站包 (槽位消费 -> 释放信用元数据)
            if (a_take) begin
                rq_r <= rq_r + 4'd1;
                rc_rel_vld      <= 1'b1;
                rc_rel_ch       <= rq_rel_ch_w;
                rc_rel_has_data <= rq_rel_has_d;
                rc_rel_ndw      <= rq_rel_ndw_w;
            end
        end
    end

    // ---- 链路 TX 加载器 (输出保持至 ld_vld && ld_rdy) ----
    always @(posedge clk) begin
        if (!port_run) begin
            slot_valid <= 1'b0; ld_hdr <= 96'd0; ld_data <= 128'd0;
            ld_ndw <= 3'd0; ld_type <= 2'd0;
        end else if (tq_issue) begin
            ld_hdr  <= tq_h[tq_r[1:0]];
            ld_data <= tq_d[tq_r[1:0]];
            ld_ndw  <= tq_n[tq_r[1:0]];
            ld_type <= tlp_ch(tq_h[tq_r[1:0]]);
            slot_valid <= 1'b1;
        end else if (ld_take || drain_take) begin
            slot_valid <= 1'b0;
        end
    end

    // =====================================================================
    // A1/A2: 1DW FirstBE 字节数 / 首使能字节低地址 (Spec Table 2-22/2-23)
    // 覆盖全 16 种 FirstBE: 非连续 0101/1010/1001/1011/1101 与 0000
    // =====================================================================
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

    // =====================================================================
    // 4. A 通路: 链路 -> {矩阵 | 链路(本地 Cpl/UR)}
    // =====================================================================
    reg  [95:0]  ah;
    reg  [127:0] ad;
    reg  [1:0]   acpl_dst;

    wire [4:0]  a_tp  = ah[4:0];
    wire        a_dat = ah[6];
    wire        a_4dw = ah[5];
    wire [9:0]  a_len = {ah[17:16], ah[31:24]};
    // 数据 DW 数: 只有"带数据"的 TLP 才有载荷 (读请求 Length 是请求长度, 不是载荷)
    // 4DW 头的第 4 个头 DW 在 16-bit 数据通路上随数据区低 DW 承载:
    // 转发时 ndw 必须多带 1DW (否则 Msg/MsgD 等 4DW 头 TLP 会丢头 DW/错位)。
    // 3DW 头仍为载荷 DW 数 (超 4DW 按上限截断, 由上层协议检查拦截)。
    wire [2:0]  a_pay_ndw = a_dat ? ((a_len > 10'd4) ? 3'd4 : a_len[2:0]) : 3'd0;
    wire [2:0]  a_ndw = !a_4dw ? a_pay_ndw :
                        ((!a_dat || a_len == 10'd0) ? 3'd1 :
                         ((a_len >= 10'd3) ? 3'd4 : (a_len[2:0] + 3'd1)));
    wire [7:0]  a_rbus= ah[39:32];
    wire [7:0]  a_rdev= ah[47:40];
    wire [7:0]  a_tag = ah[55:48];
    wire [3:0]  a_fbe = ah[59:56];
    wire [2:0]  a_tc  = ah[14:12];
    wire [1:0]  a_at  = ah[21:20];
    wire [7:0]  a_cbus= ah[71:64];
    wire [7:0]  a_cdev= ah[79:72];
    wire [9:0]  a_coff= {ah[83:80], ah[95:90]};
    wire [31:0] a_dw2 = {ah[71:64], ah[79:72], ah[87:80], ah[95:88]};
    wire [31:0] a_dw3 = {ad[7:0], ad[15:8], ad[23:16], ad[31:24]};
    wire [31:0] a_addr= a_4dw ? a_dw3 : a_dw2;

    wire a_iscpl = (a_tp == 5'b01010);
    wire a_iscfg = (a_tp[4:1] == 4'b0010);        // 00100=Type0 / 00101=Type1
    wire a_iscfg1= a_tp[0];
    // 配置请求固定为 3DW 头 + Length=1DW; 非法配置请求按 UR 处理
    wire a_cfg_ok = a_iscfg && (a_len == 10'd1) && !a_4dw;
    wire a_ismem = (a_tp == 5'b00000);
    wire a_ismsg = (a_tp == 5'b10000);
    wire a_isio  = (a_tp == 5'b00010);

    // A1/A2: 1DW MemRd UR 按 FirstBE/地址填 BC/LA (含 3DW/4DW); 其余 UR 固定 4/0
    wire [7:0]  a_mem_bc   = calc_bc_1dw(a_fbe);
    wire [7:0]  a_mem_la   = {1'b0, a_addr[6:2], calc_la_lo(a_fbe)};
    wire        a_ur_mem1  = a_ismem && !a_dat && (a_len == 10'd1);
    wire [7:0]  a_ur_bc    = a_ur_mem1 ? a_mem_bc : 8'h04;
    wire [7:0]  a_ur_la    = a_ur_mem1 ? a_mem_la : 8'h00;

    wire [7:0]  a_b1  = {1'b0, a_tc, 4'b0000};
    wire [7:0]  a_b2  = {2'b00, a_at, 4'b0000};
    // E53: 本拍若是"学习型" Type0(devfn=0), 完成者 ID 直接用请求里的 Bus 号
    wire        a_t0_dev0 = IS_UP && a_cfg_ok && !a_iscfg1 && (a_cdev == 8'd0);
    wire [7:0]  a_pri_eff = a_t0_dev0 ? a_cbus : o_pri;
    wire [15:0] a_cid = {a_pri_eff, 2'b00, DEV_NUM, 3'b000};
    wire [95:0] a_cpl_sc = {8'h00, a_tag, a_rdev, a_rbus, 8'h04, 8'h00,
                            a_cid[7:0], a_cid[15:8], 8'h00, a_b2, a_b1, 8'h0A};
    wire [95:0] a_cpl_ur = {a_ur_la, a_tag, a_rdev, a_rbus, a_ur_bc, 8'h20,
                            a_cid[7:0], a_cid[15:8], 8'h00, a_b2, a_b1, 8'h0A};
    wire [95:0] a_cpl_d  = {8'h00, a_tag, a_rdev, a_rbus, 8'h04, 8'h00,
                            a_cid[7:0], a_cid[15:8], 8'h01, a_b2, a_b1, 8'h4A};

    // 桥的配置空间是 Type 1 Header，但访问上行桥本身必须使用 CfgRd0/CfgWr0。
    wire a_local = a_t0_dev0;
    wire hit0 = (a_addr[31:12] == o_w0[31:12]);
    wire hit1 = (a_addr[31:12] == o_w1[31:12]);

    // 学习: 链路 L0 上收到的 Type0(devfn=0) 一定是发给本端口的
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) up_bus <= PRI_BUS_DEF;
        else if ((ast == P_DEC) && a_t0_dev0) up_bus <= a_cbus;
    end

    reg  [1:0] a_dst;
    reg        a_ur, a_drop;
    always @(*) begin
        a_dst  = 2'd3;
        a_ur   = 1'b0;
        a_drop = 1'b0;
        if (IS_UP) begin
            if (a_iscfg) begin
                if (!a_cfg_ok) a_ur = 1'b1;
                else if (!a_iscfg1) a_ur = !a_t0_dev0;
                else if (a_cbus == o_pri) a_ur = 1'b1;
                else if (a_cbus == d0_pri) begin
                    if      (a_cdev[7:3] == 3'd0) a_dst = 2'd1;
                    else if (a_cdev[7:3] == 3'd1) a_dst = 2'd2;
                    else                          a_ur  = 1'b1;
                end else if ((a_cbus >= d0_sec) && (a_cbus <= d0_sub)) a_dst = 2'd1;
                else if ((a_cbus >= d1_sec) && (a_cbus <= d1_sub)) a_dst = 2'd2;
                else a_ur = 1'b1;
            end else if (a_ismem) begin
                // 无匹配、双匹配和未支持的 4DW 地址都不能投递到 EP。
                if (!a_4dw && (hit0 ^ hit1)) a_dst = hit0 ? 2'd1 : 2'd2;
                else if (a_dat) a_drop = 1'b1;
                else a_ur = 1'b1;
            end else if (a_iscpl || a_ismsg) begin
                a_drop = 1'b1;                        // 主机不会向下发 Cpl/Msg
            end else begin
                a_ur = 1'b1;                          // IO 等 M1 不支持
            end
        end else begin
            if (a_iscfg) a_ur = 1'b1;                 // EP 不该发配置请求
            else if (a_ismem && !a_dat) a_ur = 1'b1; // 无 DMA 读返回路径
            else if (a_iscpl || a_ismem || a_ismsg) a_dst = 2'd0;
            else if (a_isio) a_ur = 1'b1;              // IO 不支持 -> UR 回链路
            else a_drop = 1'b1;
        end
    end

    always @(posedge clk) begin
        if (!port_run) begin
            ast <= P_IDLE;
            ah <= 96'd0; ad <= 128'd0;
            ca_v <= 1'b0; ca_wr <= 1'b0; ca_off <= 10'd0; ca_wd <= 32'd0; ca_be <= 4'd0;
            acpl_dst <= 1'b0;
            a_phdr <= 96'd0; a_pdw <= 128'd0; a_pndw <= 3'd0; a_pdst <= 2'd0;
            a_ev_ur <= 1'b0; a_ev_fw <= 1'b0;
        end else begin
            ca_v <= 1'b0;
            a_ev_ur <= 1'b0;
            a_ev_fw <= 1'b0;
            case (ast)
                P_IDLE: if (!rq_empty) begin
                    ah <= rq_h[rq_r[2:0]];
                    ad <= rq_d[rq_r[2:0]];
                    ast <= P_DEC;
                end
                P_DEC: begin
                    if (a_local) begin
                        ca_off <= a_coff;
                        ca_be  <= a_fbe;
                        ca_wd  <= ad[31:0];
                        ca_wr  <= a_dat;
                        ca_v   <= 1'b1;
                        if (a_dat) begin
                            a_phdr <= a_cpl_sc; a_pdw <= 128'd0; a_pndw <= 3'd0;
                            ast <= P_PT;
                        end else begin
                            ast <= P_RD;
                        end
                    end else if (a_ur) begin
                        // A 通路 UR 必须回本链路 (up=主机应答, down=EP 侧非法请求);
                        // 修复旧实现 down 端口误走 P_PF/dst 残留导致 UR 卡死/错发上游.
                        a_ev_ur <= 1'b1;
                        a_phdr <= a_cpl_ur; a_pdw <= 128'd0; a_pndw <= 3'd0;
                        ast <= P_PT;
                    end else if (a_drop) begin
                        ast <= P_IDLE;
                    end else begin
                        a_phdr <= ah; a_pdw <= ad; a_pndw <= a_ndw; a_pdst <= a_dst;
                        a_ev_fw <= 1'b1;
                        ast <= P_PF;
                    end
                end
                P_RD:  ast <= P_RD2;
                P_RD2: begin
                    a_phdr <= a_cpl_d;
                    a_pdw  <= {96'd0, acc_rd};
                    a_pndw <= 3'd1;
                    ast    <= IS_UP ? P_PT : P_PF;
                end
                P_PT: if (tq_gnt_a || !link_up) ast <= P_IDLE;
                P_PF: if (fq_gnt_a) ast <= P_IDLE;
                default: ast <= P_IDLE;
            endcase
        end
    end

    // =====================================================================
    // 5. B 通路: 矩阵 -> {链路 | 矩阵(本地 Cpl)}
    // =====================================================================
    reg  [95:0]  bh;
    reg  [127:0] bd;
    reg  [2:0]   bndw;
    reg          b_link_lost;

    wire [4:0]  b_tp  = bh[4:0];
    wire        b_dat = bh[6];
    wire        b_4dw = bh[5];
    wire [9:0]  b_len = {bh[17:16], bh[31:24]};
    // 注: B 通路转发数据宽度直接用寄存器 bndw, 不再保留未使用的组合 b_ndw
    wire [7:0]  b_rbus= bh[39:32];
    wire [7:0]  b_rdev= bh[47:40];
    wire [7:0]  b_tag = bh[55:48];
    wire [3:0]  b_fbe = bh[59:56];
    wire [2:0]  b_tc  = bh[14:12];
    wire [1:0]  b_at  = bh[21:20];
    wire [7:0]  b_cbus= bh[71:64];
    wire [7:0]  b_cdev= bh[79:72];
    wire [9:0]  b_coff= {bh[83:80], bh[95:90]};
    wire [31:0] b_dw2 = {bh[71:64], bh[79:72], bh[87:80], bh[95:88]};
    wire [31:0] b_dw3 = {bd[7:0], bd[15:8], bd[23:16], bd[31:24]};
    wire [31:0] b_addr= b_4dw ? b_dw3 : b_dw2;

    wire b_iscpl = (b_tp == 5'b01010);
    wire b_iscfg = (b_tp[4:1] == 4'b0010);
    wire b_iscfg1= b_tp[0];
    wire b_ismem = (b_tp == 5'b00000);
    wire b_ismsg = (b_tp == 5'b10000);
    wire b_isio  = (b_tp == 5'b00010);

    // A1/A2: B 通路 1DW MemRd UR 的 BC/LA (Len>1DW 固定 4/0)
    wire [7:0]  b_mem_bc   = calc_bc_1dw(b_fbe);
    wire [7:0]  b_mem_la   = {1'b0, b_addr[6:2], calc_la_lo(b_fbe)};
    wire        b_ur_mem1  = b_ismem && !b_dat && (b_len == 10'd1);
    wire [7:0]  b_ur_bc    = b_ur_mem1 ? b_mem_bc : 8'h04;
    wire [7:0]  b_ur_la    = b_ur_mem1 ? b_mem_la : 8'h00;

    wire [7:0]  b_b1  = {1'b0, b_tc, 4'b0000};
    wire [7:0]  b_b2  = {2'b00, b_at, 4'b0000};
    wire [15:0] b_cid = {o_pri, 2'b00, DEV_NUM, 3'b000};
    wire [95:0] b_cpl_sc = {8'h00, b_tag, b_rdev, b_rbus, 8'h04, 8'h00,
                            b_cid[7:0], b_cid[15:8], 8'h00, b_b2, b_b1, 8'h0A};
    wire [95:0] b_cpl_ur = {b_ur_la, b_tag, b_rdev, b_rbus, b_ur_bc, 8'h20,
                            b_cid[7:0], b_cid[15:8], 8'h00, b_b2, b_b1, 8'h0A};
    wire [95:0] b_cpl_d  = {8'h00, b_tag, b_rdev, b_rbus, 8'h04, 8'h00,
                            b_cid[7:0], b_cid[15:8], 8'h01, b_b2, b_b1, 8'h4A};

    // Type1 -> Type0: 清 DevFn (byte9) 并清 ftype bit0; E53 保留 Bus (byte8),
    // 使 EP 生成的 Completer ID 等于自己的真实 BDF (例如 03:00.0)
    wire [95:0] b_hdr_t0 = {bh[95:80], 8'h00, bh[71:64], bh[63:8], bh[7:1], 1'b0};

    wire b_cfg_ok = b_iscfg && (b_len == 10'd1) && !b_4dw;
    wire b_local = (!IS_UP) && b_cfg_ok && b_iscfg1 && (b_cbus == o_pri) &&
                   (b_cdev[7:3] == DEV_NUM) && (b_cdev[2:0] == 3'd0);
    // E55: 下行 Secondary 总线是点对点 EP (devfn 必须为 0); 其它 devfn 不转发,
    // 落入 b_iscfg -> UR, 防止 EP 把非 0 devfn 也当自己应答产生 ghost 设备.
    wire b_rewr  = (!IS_UP) && b_cfg_ok && b_iscfg1 && (b_cbus == o_sec) &&
                   (b_cdev == 8'd0);
    // up 端口: Cpl / Msg / posted MemWr(MSI) 发链路
    wire b_up_fwd = b_iscpl || b_ismsg || (b_ismem && b_dat);

    always @(posedge clk) begin
        if (!port_run) begin
            bst <= P_IDLE;
            b_link_lost <= 1'b0;
            bh <= 96'd0; bd <= 128'd0; bndw <= 3'd0;
            cb_v <= 1'b0; cb_wr <= 1'b0; cb_off <= 10'd0; cb_wd <= 32'd0; cb_be <= 4'd0;
            b_phdr <= 96'd0; b_pdw <= 128'd0; b_pndw <= 3'd0; b_pdst <= 2'd0;
            b_ev_ur <= 1'b0; b_ev_fw <= 1'b0;
        end else begin
            cb_v <= 1'b0;
            b_ev_ur <= 1'b0;
            b_ev_fw <= 1'b0;
            case (bst)
                // 复用 B 通路的 UR 生成和 fq 反压。tq 内的配置请求已改写为 Type0，
                // 不会命中只接受 Type1 的 b_local。旧 Cpl 和 posted 写直接丢弃。
                P_IDLE: if (drain_take) begin
                    bh <= ld_hdr;
                    bd <= ld_data;
                    bndw <= ld_ndw;
                    b_link_lost <= 1'b1;
                    bst <= P_DEC;
                end else if (f2p_vld && f2p_rdy) begin
                    b_link_lost <= !link_up || stalled_down;
                    bh   <= f2p_hdr;
                    bd   <= f2p_dw;
                    bndw <= f2p_ndw;
                    b_pdst <= 2'd0;
                    bst  <= P_DEC;
                end
                P_DEC: begin
                    if (IS_UP) begin
                        if (b_up_fwd) begin
                            b_phdr <= bh; b_pdw <= bd; b_pndw <= bndw;
                            bst <= P_PT;
                        end else begin
                            bst <= P_IDLE;
                        end
                    end else if (b_local) begin
                        cb_off <= b_coff;
                        cb_be  <= b_fbe;
                        cb_wd  <= bd[31:0];
                        cb_wr  <= b_dat;
                        cb_v   <= 1'b1;
                        if (b_dat) begin
                            b_phdr <= b_cpl_sc; b_pdw <= 128'd0; b_pndw <= 3'd0;
                            bst <= P_PF;
                        end else begin
                            bst <= P_RD;
                        end
                    end else if (!link_up || b_link_lost) begin
                        // E54: 下行链路未训练 (无下游对端): 仅 Cfg/MemRd 回 UR
                        // (Cpl 错误完成, MemRd 带 BC/LA); Msg/Cpl/IO 与 posted
                        // MemWr 一律丢弃, 不占用下行队列。
                        if (b_iscfg || (b_ismem && !b_dat)) begin
                            b_phdr <= b_cpl_ur; b_pdw <= 128'd0; b_pndw <= 3'd0;
                            b_ev_ur <= 1'b1;
                            bst <= P_PF;
                        end else begin
                            bst <= P_IDLE;
                        end
                    end else if (b_rewr) begin
                        b_phdr <= b_hdr_t0; b_pdw <= bd; b_pndw <= bndw;
                        b_ev_fw <= 1'b1;
                        bst <= P_PT;
                    end else if (b_iscfg) begin
                        b_phdr <= b_cpl_ur; b_pdw <= 128'd0; b_pndw <= 3'd0;
                        b_ev_ur <= 1'b1;
                        bst <= P_PF;
                    end else begin
                        b_phdr <= bh; b_pdw <= bd; b_pndw <= bndw;
                        b_ev_fw <= 1'b1;
                        bst <= P_PT;
                    end
                end
                P_RD:  bst <= P_RD2;
                P_RD2: begin
                    b_phdr <= b_cpl_d;
                    b_pdw  <= {96'd0, acc_rd};
                    b_pndw <= 3'd1;
                    bst    <= P_PF;
                end
                P_PT: if (!IS_UP && !link_up) begin
                    // 包尚未进入 tq（包括队满阻塞），用原始请求返回 UR 或丢弃。
                    b_link_lost <= 1'b1;
                    bst <= P_DEC;
                end else if (tq_gnt_b) bst <= P_IDLE;
                P_PF: if (fq_gnt_b) bst <= P_IDLE;
                default: bst <= P_IDLE;
            endcase
        end
    end

    // =====================================================================
    // 6. 配置访问端口 (A/B 互斥: up 端口只用 A, down 端口只用 B)
    // =====================================================================
    always @(*) begin
        acc_v   = ca_v | cb_v;
        acc_wr  = ca_v ? ca_wr  : cb_wr;
        acc_off = ca_v ? ca_off : cb_off;
        acc_wd  = ca_v ? ca_wd  : cb_wd;
        acc_be  = ca_v ? ca_be  : cb_be;
    end

    // =====================================================================
    // 7. 统计 (单一驱动)
    // =====================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            stat_ur  <= 16'd0;
            stat_fwd <= 16'd0;
        end else begin
            stat_ur  <= stat_ur  + {15'd0, a_ev_ur} + {15'd0, b_ev_ur};
            stat_fwd <= stat_fwd + {15'd0, a_ev_fw} + {15'd0, b_ev_fw};
        end
    end

endmodule
