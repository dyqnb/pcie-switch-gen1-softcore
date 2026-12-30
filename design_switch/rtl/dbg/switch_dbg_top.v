`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// switch_dbg_top.v -- DEBUG-ONLY board top: switch_only (WITH_EP=0) + ILA
//
// 与 switch_only_top.v 的 RTL 功能完全相同 (同 gt_glue + 同 switch_core 参数、
// 同样的下行 PIPE 空接), 唯一区别是把内部链路状态接到一个 ILA 核 (ila_link,
// 模块名由 make_proj.tcl 的 create_ip 生成), 用于上板定位 LTSSM/PHY 复位。
//
// 该顶层只在 SW_DBG=1 时被加入工程 (见 make_proj.tcl), 不属于交付镜像,
// 因此不改变 switch_only_top 的资源数与交付 bit。ILA 会占用 BRAM/FF, 只作调试。
//
// 探针分配 (与 design_g1/proj/make_proj.tcl 的 ila_link 配置一致, 7 探针):
//   probe0 [5:0]  up_ltssm                上行 LTSSM 状态
//   probe1 [15:0] {3'b0, up_link, up_rx_valid, up_rx_ei, up_phy_status,
//                  pipe_rst_n, mmcm_lock, gt_reset_fsm[4:0]}
//   probe2 [17:0] {up_rx_ki, up_rx_data}   PIPE RX
//   probe3 [17:0] {up_tx_ki, up_tx_data}   PIPE TX
//   probe4 [15:0] {ltssm_chg_cnt, rxvalid_cnt}  活动计数 (判断是否干等)
//   probe5 [15:0] {up_tx_ei, up_tx_detect_rx, up_tx_compliance, up_powerdown,
//                  up_rx_polarity, up_rx_status, 7'b0}
//   probe6 [39:0] 保留 (恒 0)
//-----------------------------------------------------------------------------
module switch_dbg_top #(
    parameter [2:0] LOOPBACK    = 3'b000,
    parameter       FAST_SIM    = 0,
    parameter [7:0] LINK_NUM_D0 = 8'd1,
    parameter [7:0] LINK_NUM_D1 = 8'd1
) (
    input  wire       sys_clk_p,
    input  wire       sys_clk_n,
    input  wire       sys_rst_n,
    input  wire       pcie_rxp,
    input  wire       pcie_rxn,
    output wire       pcie_txp,
    output wire       pcie_txn,
    output wire       led_link,
    output wire       led_active
);
    wire        pipe_clk, pipe_rst_n, mmcm_lock;
    wire [4:0]  gt_reset_fsm;
    wire [15:0] up_tx_data, up_rx_data;
    wire [1:0]  up_tx_ki, up_rx_ki;
    wire        up_tx_ei, up_tx_compliance, up_tx_detect_rx;
    wire [1:0]  up_powerdown;
    wire        up_rx_polarity, up_rx_valid, up_rx_ei, up_phy_status;
    wire [2:0]  up_rx_status;

    gt_glue #(.LOOPBACK(LOOPBACK)) u_phy (
        .refclk_p          (sys_clk_p),
        .refclk_n          (sys_clk_n),
        .sys_rst_n         (sys_rst_n),
        .pcie_rxp          (pcie_rxp),
        .pcie_rxn          (pcie_rxn),
        .pcie_txp          (pcie_txp),
        .pcie_txn          (pcie_txn),
        .pipe_clk          (pipe_clk),
        .pipe_rst_n        (pipe_rst_n),
        .mac_tx_data       (up_tx_data),
        .mac_tx_charisk    (up_tx_ki),
        .mac_tx_elec_idle  (up_tx_ei),
        .mac_tx_compliance (up_tx_compliance),
        .mac_tx_detect_rx  (up_tx_detect_rx),
        .mac_powerdown     (up_powerdown),
        .mac_rx_polarity   (up_rx_polarity),
        .mac_rx_data       (up_rx_data),
        .mac_rx_charisk    (up_rx_ki),
        .mac_rx_valid      (up_rx_valid),
        .mac_rx_elec_idle  (up_rx_ei),
        .mac_phy_status    (up_phy_status),
        .mac_rx_status     (up_rx_status),
        .mmcm_lock         (mmcm_lock),
        .gt_reset_fsm      (gt_reset_fsm)
    );

    wire [5:0]  up_ltssm, d0_ltssm, d1_ltssm, ep0_ltssm, ep1_ltssm;
    wire        up_link, d0_link, d1_link, ep0_link, ep1_link;
    wire [15:0] up_ur, up_fw, d0_ur, d0_fw, d1_ur, d1_fw;
    wire        led_active_c;

    (* keep = "true" *) wire [15:0] d0_tx_data;
    (* keep = "true" *) wire [1:0]  d0_tx_ki;
    (* keep = "true" *) wire        d0_tx_ei;
    (* keep = "true" *) wire        d0_tx_compliance, d0_tx_detect_rx;
    (* keep = "true" *) wire [1:0]  d0_powerdown;
    (* keep = "true" *) wire [15:0] d1_tx_data;
    (* keep = "true" *) wire [1:0]  d1_tx_ki;
    (* keep = "true" *) wire        d1_tx_ei;
    (* keep = "true" *) wire        d1_tx_compliance, d1_tx_detect_rx;
    (* keep = "true" *) wire [1:0]  d1_powerdown;

    switch_core #(
        .FAST_SIM   (FAST_SIM),
        .WITH_EP    (0),
        .LINK_NUM_D0(LINK_NUM_D0),
        .LINK_NUM_D1(LINK_NUM_D1)
    ) u_core (
        .pipe_clk        (pipe_clk),
        .pipe_rst_n      (pipe_rst_n),
        .up_tx_data      (up_tx_data),
        .up_tx_ki        (up_tx_ki),
        .up_tx_ei        (up_tx_ei),
        .up_tx_compliance(up_tx_compliance),
        .up_tx_detect_rx (up_tx_detect_rx),
        .up_powerdown    (up_powerdown),
        .up_rx_data      (up_rx_data),
        .up_rx_ki        (up_rx_ki),
        .up_rx_valid     (up_rx_valid),
        .up_rx_ei        (up_rx_ei),
        .up_rx_status    (up_rx_status),
        .up_phy_status   (up_phy_status),
        .up_rx_polarity  (up_rx_polarity),
        .led_link        (),
        .led_active      (led_active_c),
        .o_up_ltssm      (up_ltssm),
        .o_d0_ltssm      (d0_ltssm),
        .o_d1_ltssm      (d1_ltssm),
        .o_ep0_ltssm     (ep0_ltssm),
        .o_ep1_ltssm     (ep1_ltssm),
        .o_up_link       (up_link),
        .o_d0_link       (d0_link),
        .o_d1_link       (d1_link),
        .o_ep0_link      (ep0_link),
        .o_ep1_link      (ep1_link),
        .o_up_ur         (up_ur),
        .o_up_fw         (up_fw),
        .o_d0_ur         (d0_ur),
        .o_d0_fw         (d0_fw),
        .o_d1_ur         (d1_ur),
        .o_d1_fw         (d1_fw),
        .d0_pipe_tx_data      (d0_tx_data),
        .d0_pipe_tx_ki        (d0_tx_ki),
        .d0_pipe_tx_ei        (d0_tx_ei),
        .d0_pipe_tx_compliance(d0_tx_compliance),
        .d0_pipe_tx_detect_rx (d0_tx_detect_rx),
        .d0_pipe_powerdown    (d0_powerdown),
        .d0_pipe_rx_data      (16'h0000),
        .d0_pipe_rx_ki        (2'b00),
        .d0_pipe_rx_ei        (1'b1),
        .d1_pipe_tx_data      (d1_tx_data),
        .d1_pipe_tx_ki        (d1_tx_ki),
        .d1_pipe_tx_ei        (d1_tx_ei),
        .d1_pipe_tx_compliance(d1_tx_compliance),
        .d1_pipe_tx_detect_rx (d1_tx_detect_rx),
        .d1_pipe_powerdown    (d1_powerdown),
        .d1_pipe_rx_data      (16'h0000),
        .d1_pipe_rx_ki        (2'b00),
        .d1_pipe_rx_ei        (1'b1)
    );

    assign led_link   = up_link;
    assign led_active = led_active_c;

    // ---- 活动计数: 判断 LTSSM 是"卡住"还是"在动" ----
    reg [7:0] ltssm_chg_cnt = 8'd0;
    reg [5:0] up_ltssm_q   = 6'd0;
    reg [7:0] rxvalid_cnt  = 8'd0;
    always @(posedge pipe_clk) begin
        up_ltssm_q <= up_ltssm;
        if (up_ltssm != up_ltssm_q) ltssm_chg_cnt <= ltssm_chg_cnt + 8'd1;
        if (up_rx_valid)            rxvalid_cnt   <= rxvalid_cnt + 8'd1;
    end

    wire [5:0]  p0 = up_ltssm;
    wire [15:0] p1 = {3'b000, up_link, up_rx_valid, up_rx_ei, up_phy_status,
                      pipe_rst_n, mmcm_lock, gt_reset_fsm};
    wire [17:0] p2 = {up_rx_ki, up_rx_data};
    wire [17:0] p3 = {up_tx_ki, up_tx_data};
    wire [15:0] p4 = {ltssm_chg_cnt, rxvalid_cnt};
    wire [15:0] p5 = {up_tx_ei, up_tx_detect_rx, up_tx_compliance, up_powerdown,
                      up_rx_polarity, up_rx_status, 7'b0};
    // probe7 (link anomaly): 任意链路状态离开 L0 / 复位 / 时钟丢失 -> 触发 ila_link
    wire        link_anom = (!up_link) || (up_ltssm != 6'h16) || (!pipe_rst_n) ||
                            (!mmcm_lock) || (up_powerdown != 2'b00) || (!up_phy_status);

    ila_link u_ila (
        .clk    (pipe_clk),
        .probe0 (p0),
        .probe1 (p1),
        .probe2 (p2),
        .probe3 (p3),
        .probe4 (p4),
        .probe5 (p5),
        .probe6 (40'd0),
        .probe7 (link_anom)
    );

    // ---- TL 侧取证探针 (2026-12-16 v2, 仅调试构建): 写数据 / TX 握手 / 流控 / 链路 ----
    // probe0  [7:0]   {a_tp[4:0], ast[2:0]}
    // probe1  [9:0]   a_coff (DW 偏移)
    // probe2  [31:0]  a_wdata (= P_DEC 拍 ad[31:0], 配置写数据)
    // probe3  [5:0]   {a_ur, a_drop, a_dat, a_4dw, a_dst[1:0]}
    // probe4  [20:0]  {b_tp, bst, b_iscpl, b_local, b_rewr, b_up_fwd,
    //                  tq_empty, up_rx_tlp_vld, up_ld_vld, up_ld_rdy, up_ld_type, up_ld_ndw}
    // probe5  [21:0]  {up_link, dl_active, ltssm, in_recovery, pipe_rst_n, mmcm_lock,
    //                  rx_valid, rx_ei, tx_ei, phy_status, powerdown, gt_reset_fsm}
    // probe6  [11:0]  cpl_avail (RP 授予的 Cpl 信用剩余)
    // probe7  [15:0]  dl_tx 状态 {unack_cnt, lstate, streaming, replaying, tlp_req,
    //                             tlp_grant, tlp_adv, frame_busy, rp_busy, cpl_drain,
    //                             wst, load_ok, rcvd_ack, rcvd_nak}
    // probe8  [41:0]  dl_fc Cpl 信用 {inf_h, inf_d, lim_h, con_h, lim_d, con_d}
    // probe9  [11:0]  rcvd_ackd
    // probe10 [39:0]  {last_ackd, nxt_seq, stat_tx_tlp}
    // probe11 [0:0]   trig (配置写命中 0x44/0x04 的 P_DEC 拍)
    wire [4:0]  tl_a_tp    = u_core.u_port_up.a_tp;
    wire [9:0]  tl_a_coff  = u_core.u_port_up.a_coff;
    wire [31:0] tl_a_wdata = u_core.u_port_up.ad[31:0];
    wire        tl_a_ur    = u_core.u_port_up.a_ur;
    wire        tl_a_drop  = u_core.u_port_up.a_drop;
    wire        tl_a_dat   = u_core.u_port_up.a_dat;
    wire        tl_a_4dw   = u_core.u_port_up.a_4dw;
    wire [1:0]  tl_a_dst   = u_core.u_port_up.a_dst;
    wire [2:0]  tl_ast     = u_core.u_port_up.ast;
    wire [4:0]  tl_b_tp    = u_core.u_port_up.b_tp;
    wire [2:0]  tl_bst     = u_core.u_port_up.bst;
    wire        tl_b_iscpl = u_core.u_port_up.b_iscpl;
    wire        tl_b_local = u_core.u_port_up.b_local;
    wire        tl_b_rewr  = u_core.u_port_up.b_rewr;
    wire        tl_b_upfwd = u_core.u_port_up.b_up_fwd;
    wire        tl_tq_empty= u_core.u_port_up.tq_empty;
    wire        tl_rx_tlp_vld = u_core.up_rx_tlp_vld;
    wire        tl_ld_vld  = u_core.up_ld_vld;
    wire        tl_ld_rdy  = u_core.up_ld_rdy;
    wire [1:0]  tl_ld_type = u_core.up_ld_type;
    wire [2:0]  tl_ld_ndw  = u_core.up_ld_ndw;
    wire        tl_link_up = u_core.up_link_up;
    wire        tl_dl_active = u_core.up_dl_active;
    wire [5:0]  tl_ltssm   = u_core.up_ltssm;
    wire        tl_in_recovery = u_core.u_mac_up.in_recovery;
    wire [11:0] tl_cpl_avail = u_core.u_mac_up.cpl_avail;
    wire [1:0]  tl_unack_cnt = u_core.u_mac_up.u_dl_tx.unack_cnt;
    wire [1:0]  tl_lstate    = u_core.u_mac_up.u_dl_tx.lstate;
    wire        tl_streaming = u_core.u_mac_up.u_dl_tx.streaming;
    wire        tl_replaying = u_core.u_mac_up.u_dl_tx.replaying;
    wire        tl_tlp_req   = u_core.u_mac_up.u_dl_tx.tlp_req;
    wire        tl_tlp_grant = u_core.u_mac_up.tlp_grant;
    wire        tl_tlp_adv   = u_core.u_mac_up.tlp_adv;
    wire        tl_frame_busy= u_core.u_mac_up.u_dl_tx.frame_busy;
    wire        tl_rp_busy   = u_core.u_mac_up.u_dl_tx.rp_busy;
    wire        tl_cpl_drain = u_core.u_mac_up.u_dl_tx.cpl_drain;
    wire        tl_wst       = u_core.u_mac_up.u_dl_tx.wst;
    wire        tl_load_ok   = u_core.u_mac_up.u_dl_tx.load_ok;
    wire        tl_rcvd_ack  = u_core.u_mac_up.rcvd_ack;
    wire        tl_rcvd_nak  = u_core.u_mac_up.rcvd_nak;
    wire        tl_cpl_inf_h = u_core.u_mac_up.u_fc.cpl_inf_h;
    wire        tl_cpl_inf_d = u_core.u_mac_up.u_fc.cpl_inf_d;
    wire [7:0]  tl_cpl_lim_h = u_core.u_mac_up.u_fc.cpl_lim_h;
    wire [7:0]  tl_cpl_con_h = u_core.u_mac_up.u_fc.cpl_con_h;
    wire [11:0] tl_cpl_lim_d = u_core.u_mac_up.u_fc.cpl_lim_d;
    wire [11:0] tl_cpl_con_d = u_core.u_mac_up.u_fc.cpl_con_d;
    wire [11:0] tl_rcvd_ackd = u_core.u_mac_up.rcvd_ackd;
    wire [11:0] tl_last_ackd = u_core.u_mac_up.u_dl_tx.last_ackd;
    wire [11:0] tl_nxt_seq   = u_core.u_mac_up.u_dl_tx.nxt_seq;
    wire [15:0] tl_stat_tx_tlp = u_core.u_mac_up.u_dl_tx.stat_tx_tlp;

    wire [7:0]  tl_p0  = {tl_a_tp, tl_ast};
    wire [9:0]  tl_p1  = tl_a_coff;
    wire [31:0] tl_p2  = tl_a_wdata;
    wire [5:0]  tl_p3  = {tl_a_ur, tl_a_drop, tl_a_dat, tl_a_4dw, tl_a_dst};
    wire [20:0] tl_p4  = {tl_b_tp, tl_bst, tl_b_iscpl, tl_b_local, tl_b_rewr,
                          tl_b_upfwd, tl_tq_empty, tl_rx_tlp_vld, tl_ld_vld,
                          tl_ld_rdy, tl_ld_type, tl_ld_ndw};
    wire [21:0] tl_p5  = {tl_link_up, tl_dl_active, tl_ltssm, tl_in_recovery,
                          pipe_rst_n, mmcm_lock, up_rx_valid, up_rx_ei, up_tx_ei,
                          up_phy_status, up_powerdown, gt_reset_fsm};
    wire [11:0] tl_p6  = tl_cpl_avail;
    wire [15:0] tl_p7  = {tl_unack_cnt, tl_lstate, tl_streaming, tl_replaying,
                          tl_tlp_req, tl_tlp_grant, tl_tlp_adv, tl_frame_busy,
                          tl_rp_busy, tl_cpl_drain, tl_wst, tl_load_ok,
                          tl_rcvd_ack, tl_rcvd_nak};
    wire [41:0] tl_p8  = {tl_cpl_inf_h, tl_cpl_inf_d, tl_cpl_lim_h, tl_cpl_con_h,
                          tl_cpl_lim_d, tl_cpl_con_d};
    wire [11:0] tl_p9  = tl_rcvd_ackd;
    wire [39:0] tl_p10 = {tl_last_ackd, tl_nxt_seq, tl_stat_tx_tlp};
    wire        tl_trig = (tl_ast == 3'd1) && (tl_a_tp[4:1] == 4'b0010) && tl_a_dat &&
                          ((tl_a_coff == 10'd17) || (tl_a_coff == 10'd1));

    ila_tl u_ila_tl (
        .clk     (pipe_clk),
        .probe0  (tl_p0),
        .probe1  (tl_p1),
        .probe2  (tl_p2),
        .probe3  (tl_p3),
        .probe4  (tl_p4),
        .probe5  (tl_p5),
        .probe6  (tl_p6),
        .probe7  (tl_p7),
        .probe8  (tl_p8),
        .probe9  (tl_p9),
        .probe10 (tl_p10),
        .probe11 (tl_trig)
    );

endmodule
