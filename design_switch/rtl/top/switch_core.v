`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// switch_core.v -- Gen1 x1 3 端口 PCIe 交换机 + 2 个片内 EP (无 PHY, PIPE 外露)
//
// 结构:
//   外部主机 --PIPE--  [up 端口: pcie_ep_mac + switch_port_tl(Type1)]
//                              |  (矩阵)
//        +---------------------+---------------------+
//        |                                           |
//   [down0: mac(DOWNSTREAM) + port_tl(Type1)]   [down1: ...]
//        |  PIPE 直连 (同 pipe_clk)                    |
//     [EP0: mac + tl_cfg + tl_bar0]                [EP1: ...]
//
//   * 上行 PIPE 由 switch_top 接 gt_glue, 仿真时由 TB 接行为 RC。
//   * down 端口: 只到 PIPE 层, 无 GT; 与本板 EP 的 PIPE 背靠背直连。
//     两个 MAC 用同一 pipe_clk, TX->RX 直连; rx_status 恒为 3'b011
//     (receiver detected), rx_valid = ~peer_tx_elec_idle。
//   * 路由 (M1 固定拓扑):
//       up 端口 Type1: Primary 由链路 Type0 配置请求学习 (真实主机=1, 仿真旧拓扑=0);
//                      Sec/Sub 复位为 0 (E54), 由主机写 0x18 动态分配;
//                      窗口 0xDFB00000/0xDFB01000
//       down0: Pri = up.Sec (跟随 up 的 0x18 Secondary), Sec/Sub 复位 0,
//              由主机写 0x18 分配; dev0 -> EP0 (BAR0 0xDFB00000)
//       down1: Pri = up.Sec, Sec/Sub 复位 0, 由主机写 0x18 分配;
//              dev1 -> EP1 (BAR0 0xDFB01000)
//   * 窗口寄存器可由主机写 up 端口 0xE0/0xE4 改写, 无需重新综合。
//
// 使用边界 (详见 docs/02_architecture.md):
//   * Gen1 16-bit 数据通路, 载荷最多 4DW (16B); 只保证 4B/8B/16B MMIO。
//   * 4DW(64-bit 地址) 内存请求不支持: 读 -> UR, 写 -> 丢弃。
//   * 无 AER/热插拔/PME; 无 TC/VC 映射; 不做 PCIe 到 PCI 的总线锁/桥窗口细粒度。
//-----------------------------------------------------------------------------
`include "pcie_ep_params.vh"
module switch_core #(
    parameter       FAST_SIM    = 0,        // 仿真加速 (上板必须 0)
    parameter       WITH_EP     = 1,        // 1=片内带 2 个 EP (switch_demo); 0=下行 PIPE 外露 (switch_only)
    parameter [7:0] LINK_NUM_D0 = 8'd1,     // down0 链路号 (与 EP0 约定一致)
    parameter [7:0] LINK_NUM_D1 = 8'd1      // down1 链路号
) (
    input  wire       pipe_clk,
    input  wire       pipe_rst_n,

    // ---- 上行 PIPE (MAC <-> PHY) ----
    output wire [15:0] up_tx_data,
    output wire [1:0]  up_tx_ki,
    output wire        up_tx_ei,
    output wire        up_tx_compliance,
    output wire        up_tx_detect_rx,
    output wire [1:0]  up_powerdown,
    input  wire [15:0] up_rx_data,
    input  wire [1:0]  up_rx_ki,
    input  wire        up_rx_valid,
    input  wire        up_rx_ei,
    input  wire [2:0]  up_rx_status,
    input  wire        up_phy_status,
    output wire        up_rx_polarity,

    // ---- 状态 / LED ----
    output wire        led_link,
    output wire        led_active,
    output wire [5:0]  o_up_ltssm,
    output wire [5:0]  o_d0_ltssm,
    output wire [5:0]  o_d1_ltssm,
    output wire [5:0]  o_ep0_ltssm,
    output wire [5:0]  o_ep1_ltssm,
    output wire        o_up_link, o_d0_link, o_d1_link, o_ep0_link, o_ep1_link,
    output wire [15:0] o_up_ur, o_up_fw, o_d0_ur, o_d0_fw, o_d1_ur, o_d1_fw,

    // ---- 下行端口 PIPE 外露 ----
    // WITH_EP=1: 由片内 EP 占用, 这组端口仅为便于顶层/仿真观察 (可悬空)
    // WITH_EP=0: 必须由外部链路对端驱动 rx_*; 板级无对端时 rx_elec_idle 应恒 1
    output wire [15:0] d0_pipe_tx_data,
    output wire [1:0]  d0_pipe_tx_ki,
    output wire        d0_pipe_tx_ei,
    output wire        d0_pipe_tx_compliance,
    output wire        d0_pipe_tx_detect_rx,
    output wire [1:0]  d0_pipe_powerdown,
    input  wire [15:0] d0_pipe_rx_data,
    input  wire [1:0]  d0_pipe_rx_ki,
    input  wire        d0_pipe_rx_ei,

    output wire [15:0] d1_pipe_tx_data,
    output wire [1:0]  d1_pipe_tx_ki,
    output wire        d1_pipe_tx_ei,
    output wire        d1_pipe_tx_compliance,
    output wire        d1_pipe_tx_detect_rx,
    output wire [1:0]  d1_pipe_powerdown,
    input  wire [15:0] d1_pipe_rx_data,
    input  wire [1:0]  d1_pipe_rx_ki,
    input  wire        d1_pipe_rx_ei
);

    // =================================================================
    // 0. 上行端口 MAC
    // =================================================================

    wire        up_link_up, up_dl_active;
    wire [5:0]  up_ltssm;
    wire        up_rx_tlp_vld, up_ld_vld, up_ld_rdy;
    wire [11:0] up_rx_tlp_seq;
    wire [95:0] up_rx_tlp_hdr;
    wire [127:0] up_rx_tlp_dw;
    wire [95:0] up_ld_hdr;
    wire [127:0] up_ld_data;
    wire [2:0]  up_ld_ndw;
    wire [1:0]  up_ld_type;
    wire        up_rc_rel_vld;
    wire [1:0]  up_rc_rel_ch;
    wire        up_rc_rel_has_data;
    wire [5:0]  up_rc_rel_ndw;
    wire [15:0] up_dbg_stat;
    wire [7:0]  up_fc_txcnt;

    pcie_ep_mac #(.SCRAM_EN(1), .FAST_SIM(FAST_SIM), .DOWNSTREAM(0)) u_mac_up (
        .pipe_clk          (pipe_clk),
        .pipe_rst_n        (pipe_rst_n),
        .pipe_tx_data      (up_tx_data),
        .pipe_tx_charisk   (up_tx_ki),
        .pipe_tx_elec_idle (up_tx_ei),
        .pipe_tx_compliance(up_tx_compliance),
        .pipe_tx_detect_rx (up_tx_detect_rx),
        .pipe_powerdown    (up_powerdown),
        .pipe_rx_data      (up_rx_data),
        .pipe_rx_charisk   (up_rx_ki),
        .pipe_rx_valid     (up_rx_valid),
        .pipe_rx_elec_idle (up_rx_ei),
        .pipe_rx_status    (up_rx_status),
        .pipe_phy_status   (up_phy_status),
        .pipe_rx_polarity  (up_rx_polarity),
        .link_up           (up_link_up),
        .ltssm_state       (up_ltssm),
        .dl_active         (up_dl_active),
        .rx_tlp_vld        (up_rx_tlp_vld),
        .rx_tlp_seq        (up_rx_tlp_seq),
        .rx_tlp_hdr        (up_rx_tlp_hdr),
        .rx_tlp_dw         (up_rx_tlp_dw),
        .tl_ld_vld         (up_ld_vld),
        .tl_ld_hdr         (up_ld_hdr),
        .tl_ld_data        (up_ld_data),
        .tl_ld_ndw         (up_ld_ndw),
        .tl_ld_type        (up_ld_type),
        .tl_ld_rdy         (up_ld_rdy),
        .tl_rc_rel_vld     (up_rc_rel_vld),
        .tl_rc_rel_ch      (up_rc_rel_ch),
        .tl_rc_rel_has_data(up_rc_rel_has_data),
        .tl_rc_rel_ndw     (up_rc_rel_ndw),
        .dbg_stat          (up_dbg_stat),
        .fc_txcnt_out      (up_fc_txcnt)
    );

    // =================================================================
    // 1. 端口 <-> 矩阵 总线
    // =================================================================
    // up 端口
    wire        u2f_vld, u2f_rdy;
    wire [95:0] u2f_hdr;
    wire [127:0] u2f_dw;
    wire [2:0]  u2f_ndw;
    wire [1:0]  u2f_dst;
    wire        f2u_vld, f2u_rdy;
    wire [95:0] f2u_hdr;
    wire [127:0] f2u_dw;
    wire [2:0]  f2u_ndw;
    wire [1:0]  f2u_dst;
    // down0
    wire        a2f_vld, a2f_rdy;
    wire [95:0] a2f_hdr;
    wire [127:0] a2f_dw;
    wire [2:0]  a2f_ndw;
    wire [1:0]  a2f_dst;
    wire        f2a_vld, f2a_rdy;
    wire [95:0] f2a_hdr;
    wire [127:0] f2a_dw;
    wire [2:0]  f2a_ndw;
    wire [1:0]  f2a_dst;
    // down1
    wire        b2f_vld, b2f_rdy;
    wire [95:0] b2f_hdr;
    wire [127:0] b2f_dw;
    wire [2:0]  b2f_ndw;
    wire [1:0]  b2f_dst;
    wire        f2b_vld, f2b_rdy;
    wire [95:0] f2b_hdr;
    wire [127:0] f2b_dw;
    wire [2:0]  f2b_ndw;
    wire [1:0]  f2b_dst;

    // Type1 路由输出
    wire [7:0]  up_pri, up_sec, up_sub;
    wire [31:0] up_w0, up_w1;
    wire [7:0]  d0_pri, d0_sec, d0_sub;
    wire [31:0] d0_w0, d0_w1;
    wire [7:0]  d1_pri, d1_sec, d1_sub;
    wire [31:0] d1_w0, d1_w1;

    wire [15:0] up_stat_ur, up_stat_fwd;
    wire [15:0] d0_stat_ur, d0_stat_fwd;
    wire [15:0] d1_stat_ur, d1_stat_fwd;

    // =================================================================
    // 2. 上行端口 TL (Type1 桥)
    // =================================================================
    switch_port_tl #(
        .IS_UP      (1),
        .PRI_BUS_DEF(8'd0),
        .DEV_NUM    (3'd0),
        .DEVICE_ID  (16'h8011),
        .PORT_TYPE  (4'h5),
        .WIN0_DEF   (32'hDFB0_0000),
        .WIN1_DEF   (32'hDFB0_1000)
    ) u_port_up (
        .clk        (pipe_clk),
        .rst_n      (pipe_rst_n),
        .link_up    (up_link_up),
        .rx_tlp_vld (up_rx_tlp_vld),
        .rx_tlp_seq (up_rx_tlp_seq),
        .rx_tlp_hdr (up_rx_tlp_hdr),
        .rx_tlp_dw  (up_rx_tlp_dw),
        .ld_vld     (up_ld_vld),
        .ld_hdr     (up_ld_hdr),
        .ld_data    (up_ld_data),
        .ld_ndw     (up_ld_ndw),
        .ld_type    (up_ld_type),
        .ld_rdy     (up_ld_rdy),
        .rc_rel_vld      (up_rc_rel_vld),
        .rc_rel_ch       (up_rc_rel_ch),
        .rc_rel_has_data (up_rc_rel_has_data),
        .rc_rel_ndw      (up_rc_rel_ndw),
        .p2f_vld    (u2f_vld), .p2f_hdr(u2f_hdr), .p2f_dw(u2f_dw),
        .p2f_ndw    (u2f_ndw), .p2f_dst(u2f_dst), .p2f_rdy(u2f_rdy),
        .f2p_vld    (f2u_vld), .f2p_hdr(f2u_hdr), .f2p_dw(f2u_dw),
        .f2p_ndw    (f2u_ndw), .f2p_dst(f2u_dst), .f2p_rdy(f2u_rdy),
        .d0_pri (d0_pri), .d0_sec(d0_sec), .d0_sub(d0_sub),
        .d1_pri (d1_pri), .d1_sec(d1_sec), .d1_sub(d1_sub),
        .pri_bus (8'd0),
        .o_pri (up_pri), .o_sec(up_sec), .o_sub(up_sub),
        .o_w0  (up_w0), .o_w1(up_w1),
        .stat_ur(up_stat_ur), .stat_fwd(up_stat_fwd)
    );

    // =================================================================
    // 3. 下行端口 0 (MAC DOWNSTREAM + Type1 TL) <-> EP0
    // =================================================================
    wire [15:0] d0_tx_data;
    wire [1:0]  d0_tx_ki;
    wire        d0_tx_ei;
    wire        d0_tx_compliance, d0_tx_detect_rx;
    wire [1:0]  d0_powerdown;
    wire        d0_rx_polarity;
    // 链路对端 -> down0 MAC 的接收侧 (由 EP0 或外部 PIPE 驱动)
    wire [15:0] d0_rx_data;
    wire [1:0]  d0_rx_ki;
    wire        d0_rx_ei;

    wire        d0_link_up, d0_dl_active;
    wire [5:0]  d0_ltssm;
    wire        d0_rx_tlp_vld, d0_ld_vld, d0_ld_rdy;
    wire [11:0] d0_rx_tlp_seq;
    wire [95:0] d0_rx_tlp_hdr;
    wire [127:0] d0_rx_tlp_dw;
    wire [95:0] d0_ld_hdr;
    wire [127:0] d0_ld_data;
    wire [2:0]  d0_ld_ndw;
    wire [1:0]  d0_ld_type;
    wire        d0_rc_rel_vld;
    wire [1:0]  d0_rc_rel_ch;
    wire        d0_rc_rel_has_data;
    wire [5:0]  d0_rc_rel_ndw;
    wire [15:0] d0_dbg_stat;
    wire [7:0]  d0_fc_txcnt;

    pcie_ep_mac #(.SCRAM_EN(1), .FAST_SIM(FAST_SIM),
                  .DOWNSTREAM(1), .LINK_NUM(LINK_NUM_D0)) u_mac_d0 (
        .pipe_clk          (pipe_clk),
        .pipe_rst_n        (pipe_rst_n),
        .pipe_tx_data      (d0_tx_data),
        .pipe_tx_charisk   (d0_tx_ki),
        .pipe_tx_elec_idle (d0_tx_ei),
        .pipe_tx_compliance(d0_tx_compliance),
        .pipe_tx_detect_rx (d0_tx_detect_rx),
        .pipe_powerdown    (d0_powerdown),
        .pipe_rx_data      (d0_rx_data),
        .pipe_rx_charisk   (d0_rx_ki),
        .pipe_rx_valid     (~d0_rx_ei),
        .pipe_rx_elec_idle (d0_rx_ei),
        .pipe_rx_status    (3'b011),
        .pipe_phy_status   (1'b1),
        .pipe_rx_polarity  (d0_rx_polarity),
        .link_up           (d0_link_up),
        .ltssm_state       (d0_ltssm),
        .dl_active         (d0_dl_active),
        .rx_tlp_vld        (d0_rx_tlp_vld),
        .rx_tlp_seq        (d0_rx_tlp_seq),
        .rx_tlp_hdr        (d0_rx_tlp_hdr),
        .rx_tlp_dw         (d0_rx_tlp_dw),
        .tl_ld_vld         (d0_ld_vld),
        .tl_ld_hdr         (d0_ld_hdr),
        .tl_ld_data        (d0_ld_data),
        .tl_ld_ndw         (d0_ld_ndw),
        .tl_ld_type        (d0_ld_type),
        .tl_ld_rdy         (d0_ld_rdy),
        .tl_rc_rel_vld     (d0_rc_rel_vld),
        .tl_rc_rel_ch      (d0_rc_rel_ch),
        .tl_rc_rel_has_data(d0_rc_rel_has_data),
        .tl_rc_rel_ndw     (d0_rc_rel_ndw),
        .dbg_stat          (d0_dbg_stat),
        .fc_txcnt_out      (d0_fc_txcnt)
    );

    switch_port_tl #(
        .IS_UP      (0),
        .PRI_BUS_DEF(8'd1),
        .DEV_NUM    (3'd0),
        .DEVICE_ID  (16'h8012),
        .PORT_TYPE  (4'h6),
        .WIN0_DEF   (32'hDFB0_0000),
        .WIN1_DEF   (32'hDFB0_1000)
    ) u_port_d0 (
        .clk        (pipe_clk),
        .rst_n      (pipe_rst_n),
        .link_up    (d0_link_up),
        .rx_tlp_vld (d0_rx_tlp_vld),
        .rx_tlp_seq (d0_rx_tlp_seq),
        .rx_tlp_hdr (d0_rx_tlp_hdr),
        .rx_tlp_dw  (d0_rx_tlp_dw),
        .ld_vld     (d0_ld_vld),
        .ld_hdr     (d0_ld_hdr),
        .ld_data    (d0_ld_data),
        .ld_ndw     (d0_ld_ndw),
        .ld_type    (d0_ld_type),
        .ld_rdy     (d0_ld_rdy),
        .rc_rel_vld      (d0_rc_rel_vld),
        .rc_rel_ch       (d0_rc_rel_ch),
        .rc_rel_has_data (d0_rc_rel_has_data),
        .rc_rel_ndw      (d0_rc_rel_ndw),
        .p2f_vld    (a2f_vld), .p2f_hdr(a2f_hdr), .p2f_dw(a2f_dw),
        .p2f_ndw    (a2f_ndw), .p2f_dst(a2f_dst), .p2f_rdy(a2f_rdy),
        .f2p_vld    (f2a_vld), .f2p_hdr(f2a_hdr), .f2p_dw(f2a_dw),
        .f2p_ndw    (f2a_ndw), .f2p_dst(f2a_dst), .f2p_rdy(f2a_rdy),
        .d0_pri (8'd0), .d0_sec(8'd0), .d0_sub(8'd0),
        .d1_pri (8'd0), .d1_sec(8'd0), .d1_sub(8'd0),
        .pri_bus (up_sec),
        .o_pri (d0_pri), .o_sec(d0_sec), .o_sub(d0_sub),
        .o_w0  (d0_w0), .o_w1(d0_w1),
        .stat_ur(d0_stat_ur), .stat_fwd(d0_stat_fwd)
    );

    // =================================================================
    // 3b. down0 的链路对端: 片内 EP0 (WITH_EP=1) 或外接 PIPE (WITH_EP=0)
    // =================================================================
    wire        ep0_link_w;
    wire [5:0]  ep0_ltssm_w;
    wire        ep0_act_w;

    assign d0_pipe_tx_data       = d0_tx_data;
    assign d0_pipe_tx_ki         = d0_tx_ki;
    assign d0_pipe_tx_ei         = d0_tx_ei;
    assign d0_pipe_tx_compliance = d0_tx_compliance;
    assign d0_pipe_tx_detect_rx  = d0_tx_detect_rx;
    assign d0_pipe_powerdown     = d0_powerdown;

    generate if (WITH_EP) begin : g_ep0
        ep_softcore #(.FAST_SIM(FAST_SIM), .DEVICE_ID(16'h8010)) u_ep0 (
            .clk           (pipe_clk),
            .rst_n         (pipe_rst_n),
            .tx_data       (d0_rx_data),
            .tx_ki         (d0_rx_ki),
            .tx_elec_idle  (d0_rx_ei),
            .tx_compliance (),
            .tx_detect_rx  (),
            .powerdown     (),
            .rx_data       (d0_tx_data),
            .rx_ki         (d0_tx_ki),
            .rx_elec_idle  (d0_tx_ei),
            .link_up       (ep0_link_w),
            .ltssm         (ep0_ltssm_w),
            .tl_active     (ep0_act_w)
        );
    end else begin : g_no_ep0
        assign d0_rx_data  = d0_pipe_rx_data;
        assign d0_rx_ki    = d0_pipe_rx_ki;
        assign d0_rx_ei    = d0_pipe_rx_ei;
        assign ep0_link_w  = 1'b0;
        assign ep0_ltssm_w = 6'd0;
        assign ep0_act_w   = 1'b0;
    end endgenerate

    // =================================================================
    // 4. 下行端口 1 <-> EP1
    // =================================================================
    wire [15:0] d1_tx_data;
    wire [1:0]  d1_tx_ki;
    wire        d1_tx_ei;
    wire        d1_tx_compliance, d1_tx_detect_rx;
    wire [1:0]  d1_powerdown;
    wire        d1_rx_polarity;
    wire [15:0] d1_rx_data;
    wire [1:0]  d1_rx_ki;
    wire        d1_rx_ei;

    wire        d1_link_up, d1_dl_active;
    wire [5:0]  d1_ltssm;
    wire        d1_rx_tlp_vld, d1_ld_vld, d1_ld_rdy;
    wire [11:0] d1_rx_tlp_seq;
    wire [95:0] d1_rx_tlp_hdr;
    wire [127:0] d1_rx_tlp_dw;
    wire [95:0] d1_ld_hdr;
    wire [127:0] d1_ld_data;
    wire [2:0]  d1_ld_ndw;
    wire [1:0]  d1_ld_type;
    wire        d1_rc_rel_vld;
    wire [1:0]  d1_rc_rel_ch;
    wire        d1_rc_rel_has_data;
    wire [5:0]  d1_rc_rel_ndw;
    wire [15:0] d1_dbg_stat;
    wire [7:0]  d1_fc_txcnt;

    pcie_ep_mac #(.SCRAM_EN(1), .FAST_SIM(FAST_SIM),
                  .DOWNSTREAM(1), .LINK_NUM(LINK_NUM_D1)) u_mac_d1 (
        .pipe_clk          (pipe_clk),
        .pipe_rst_n        (pipe_rst_n),
        .pipe_tx_data      (d1_tx_data),
        .pipe_tx_charisk   (d1_tx_ki),
        .pipe_tx_elec_idle (d1_tx_ei),
        .pipe_tx_compliance(d1_tx_compliance),
        .pipe_tx_detect_rx (d1_tx_detect_rx),
        .pipe_powerdown    (d1_powerdown),
        .pipe_rx_data      (d1_rx_data),
        .pipe_rx_charisk   (d1_rx_ki),
        .pipe_rx_valid     (~d1_rx_ei),
        .pipe_rx_elec_idle (d1_rx_ei),
        .pipe_rx_status    (3'b011),
        .pipe_phy_status   (1'b1),
        .pipe_rx_polarity  (d1_rx_polarity),
        .link_up           (d1_link_up),
        .ltssm_state       (d1_ltssm),
        .dl_active         (d1_dl_active),
        .rx_tlp_vld        (d1_rx_tlp_vld),
        .rx_tlp_seq        (d1_rx_tlp_seq),
        .rx_tlp_hdr        (d1_rx_tlp_hdr),
        .rx_tlp_dw         (d1_rx_tlp_dw),
        .tl_ld_vld         (d1_ld_vld),
        .tl_ld_hdr         (d1_ld_hdr),
        .tl_ld_data        (d1_ld_data),
        .tl_ld_ndw         (d1_ld_ndw),
        .tl_ld_type        (d1_ld_type),
        .tl_ld_rdy         (d1_ld_rdy),
        .tl_rc_rel_vld     (d1_rc_rel_vld),
        .tl_rc_rel_ch      (d1_rc_rel_ch),
        .tl_rc_rel_has_data(d1_rc_rel_has_data),
        .tl_rc_rel_ndw     (d1_rc_rel_ndw),
        .dbg_stat          (d1_dbg_stat),
        .fc_txcnt_out      (d1_fc_txcnt)
    );

    switch_port_tl #(
        .IS_UP      (0),
        .PRI_BUS_DEF(8'd1),
        .DEV_NUM    (3'd1),
        .DEVICE_ID  (16'h8013),
        .PORT_TYPE  (4'h6),
        .WIN0_DEF   (32'hDFB0_0000),
        .WIN1_DEF   (32'hDFB0_1000)
    ) u_port_d1 (
        .clk        (pipe_clk),
        .rst_n      (pipe_rst_n),
        .link_up    (d1_link_up),
        .rx_tlp_vld (d1_rx_tlp_vld),
        .rx_tlp_seq (d1_rx_tlp_seq),
        .rx_tlp_hdr (d1_rx_tlp_hdr),
        .rx_tlp_dw  (d1_rx_tlp_dw),
        .ld_vld     (d1_ld_vld),
        .ld_hdr     (d1_ld_hdr),
        .ld_data    (d1_ld_data),
        .ld_ndw     (d1_ld_ndw),
        .ld_type    (d1_ld_type),
        .ld_rdy     (d1_ld_rdy),
        .rc_rel_vld      (d1_rc_rel_vld),
        .rc_rel_ch       (d1_rc_rel_ch),
        .rc_rel_has_data (d1_rc_rel_has_data),
        .rc_rel_ndw      (d1_rc_rel_ndw),
        .p2f_vld    (b2f_vld), .p2f_hdr(b2f_hdr), .p2f_dw(b2f_dw),
        .p2f_ndw    (b2f_ndw), .p2f_dst(b2f_dst), .p2f_rdy(b2f_rdy),
        .f2p_vld    (f2b_vld), .f2p_hdr(f2b_hdr), .f2p_dw(f2b_dw),
        .f2p_ndw    (f2b_ndw), .f2p_dst(f2b_dst), .f2p_rdy(f2b_rdy),
        .d0_pri (8'd0), .d0_sec(8'd0), .d0_sub(8'd0),
        .d1_pri (8'd0), .d1_sec(8'd0), .d1_sub(8'd0),
        .pri_bus (up_sec),
        .o_pri (d1_pri), .o_sec(d1_sec), .o_sub(d1_sub),
        .o_w0  (d1_w0), .o_w1(d1_w1),
        .stat_ur(d1_stat_ur), .stat_fwd(d1_stat_fwd)
    );

    // =================================================================
    // 4b. down1 的链路对端: 片内 EP1 (WITH_EP=1) 或外接 PIPE (WITH_EP=0)
    // =================================================================
    wire        ep1_link_w;
    wire [5:0]  ep1_ltssm_w;
    wire        ep1_act_w;

    assign d1_pipe_tx_data       = d1_tx_data;
    assign d1_pipe_tx_ki         = d1_tx_ki;
    assign d1_pipe_tx_ei         = d1_tx_ei;
    assign d1_pipe_tx_compliance = d1_tx_compliance;
    assign d1_pipe_tx_detect_rx  = d1_tx_detect_rx;
    assign d1_pipe_powerdown     = d1_powerdown;

    generate if (WITH_EP) begin : g_ep1
        ep_softcore #(.FAST_SIM(FAST_SIM), .DEVICE_ID(16'h8011)) u_ep1 (
            .clk           (pipe_clk),
            .rst_n         (pipe_rst_n),
            .tx_data       (d1_rx_data),
            .tx_ki         (d1_rx_ki),
            .tx_elec_idle  (d1_rx_ei),
            .tx_compliance (),
            .tx_detect_rx  (),
            .powerdown     (),
            .rx_data       (d1_tx_data),
            .rx_ki         (d1_tx_ki),
            .rx_elec_idle  (d1_tx_ei),
            .link_up       (ep1_link_w),
            .ltssm         (ep1_ltssm_w),
            .tl_active     (ep1_act_w)
        );
    end else begin : g_no_ep1
        assign d1_rx_data  = d1_pipe_rx_data;
        assign d1_rx_ki    = d1_pipe_rx_ki;
        assign d1_rx_ei    = d1_pipe_rx_ei;
        assign ep1_link_w  = 1'b0;
        assign ep1_ltssm_w = 6'd0;
        assign ep1_act_w   = 1'b0;
    end endgenerate

    // =================================================================
    // 5. 交换矩阵
    // =================================================================
    switch_fabric u_fab (
        .clk   (pipe_clk),
        .rst_n (pipe_rst_n),
        .i0_vld(u2f_vld), .i0_hdr(u2f_hdr), .i0_dw(u2f_dw), .i0_ndw(u2f_ndw),
        .i0_dst(u2f_dst), .i0_rdy(u2f_rdy),
        .i1_vld(a2f_vld), .i1_hdr(a2f_hdr), .i1_dw(a2f_dw), .i1_ndw(a2f_ndw),
        .i1_dst(a2f_dst), .i1_rdy(a2f_rdy),
        .i2_vld(b2f_vld), .i2_hdr(b2f_hdr), .i2_dw(b2f_dw), .i2_ndw(b2f_ndw),
        .i2_dst(b2f_dst), .i2_rdy(b2f_rdy),
        .o0_vld(f2u_vld), .o0_hdr(f2u_hdr), .o0_dw(f2u_dw), .o0_ndw(f2u_ndw), .o0_rdy(f2u_rdy),
        .o1_vld(f2a_vld), .o1_hdr(f2a_hdr), .o1_dw(f2a_dw), .o1_ndw(f2a_ndw), .o1_rdy(f2a_rdy),
        .o2_vld(f2b_vld), .o2_hdr(f2b_hdr), .o2_dw(f2b_dw), .o2_ndw(f2b_ndw), .o2_rdy(f2b_rdy)
    );

    // =================================================================
    // 6. LED / 调试
    // =================================================================
    wire all_link_up = up_link_up & d0_link_up & d1_link_up &
                       (!WITH_EP || (ep0_link_w & ep1_link_w));
    reg  act_tgl;
    always @(posedge pipe_clk or negedge pipe_rst_n) begin
        if (!pipe_rst_n) act_tgl <= 1'b0;
        else if (up_rx_tlp_vld || up_ld_vld ||
                 d0_rx_tlp_vld || d0_ld_vld || d1_rx_tlp_vld || d1_ld_vld ||
                 ep0_act_w || ep1_act_w)
            act_tgl <= ~act_tgl;
    end
    assign led_link   = all_link_up;
    assign led_active = act_tgl;

    // 供 ILA 观察的汇总 (未使用的线网由综合裁剪)
    wire [63:0] dbg_summary = {up_stat_ur, up_stat_fwd, d0_stat_ur, d0_stat_fwd,
                               d1_stat_ur, d1_stat_fwd};
    wire [63:0] dbg_links   = {up_ltssm, d0_ltssm, d1_ltssm, ep0_ltssm_w, ep1_ltssm_w,
                               10'd0, up_link_up, d0_link_up, d1_link_up,
                               ep0_link_w, ep1_link_w, 9'd0};
    (* keep = "true" *) wire [63:0] dbg_summary_k = dbg_summary;
    (* keep = "true" *) wire [63:0] dbg_links_k   = dbg_links;

    // ---- 状态输出 ----
    assign o_up_ltssm  = up_ltssm;
    assign o_d0_ltssm  = d0_ltssm;
    assign o_d1_ltssm  = d1_ltssm;
    assign o_ep0_ltssm = ep0_ltssm_w;
    assign o_ep1_ltssm = ep1_ltssm_w;
    assign o_up_link   = up_link_up;
    assign o_d0_link   = d0_link_up;
    assign o_d1_link   = d1_link_up;
    assign o_ep0_link  = ep0_link_w;
    assign o_ep1_link  = ep1_link_w;
    assign o_up_ur     = up_stat_ur;
    assign o_up_fw     = up_stat_fwd;
    assign o_d0_ur     = d0_stat_ur;
    assign o_d0_fw     = d0_stat_fwd;
    assign o_d1_ur     = d1_stat_ur;
    assign o_d1_fw     = d1_stat_fwd;

endmodule
