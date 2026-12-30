`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// ep_softcore.v -- Gen1 x1 软 EP (MAC + Type0 配置空间 + BAR0 + doorbell->MSI)
//
// 一份源码, 三种摆法 (RTL 完全相同, 只是实例位置不同):
//   1) switch_core 片内 (WITH_EP=1): 与 down 端口 PIPE 背靠背直连 -> switch_demo
//   2) 板级独立实例 (switch_only 构建里没有 EP, 由外部器件接入)
//   3) 仿真 TB 里的链路对端 (switch_only 场景, 证明"只有交换机"也能工作)
//
// 边界 (与 design_g1 v1.1 单 EP 一致):
//   * Gen1 2.5GT/s x1, 16-bit @125MHz; 载荷 <=4DW
//   * BAR0 实际只有 16x32bit = 64B 用户寄存器 (BAR0_MASK 仍报 4KB)
//   * BAR0 word15 (offset 0x3C) 写入 -> 上送一条 MSI posted MemWr
//-----------------------------------------------------------------------------
module ep_softcore #(
    parameter        FAST_SIM  = 0,
    parameter [15:0] VENDOR_ID = 16'h10EE,
    parameter [15:0] DEVICE_ID = 16'h8010,
    parameter [31:0] BAR0_MASK = 32'hFFFF_F000
) (
    input  wire        clk,
    input  wire        rst_n,

    // ---- PIPE: 接链路对端 (switch 的 down 端口) ----
    output wire [15:0] tx_data,
    output wire [1:0]  tx_ki,
    output wire        tx_elec_idle,
    output wire        tx_compliance,
    output wire        tx_detect_rx,
    output wire [1:0]  powerdown,
    input  wire [15:0] rx_data,
    input  wire [1:0]  rx_ki,
    input  wire        rx_elec_idle,

    // ---- 状态 ----
    output wire        link_up,
    output wire [5:0]  ltssm,
    output wire        tl_active          // 有 TLP 收或发 (LED/统计用)
);
    wire        dl_active;
    wire        rx_tlp_vld, ld_vld, ld_rdy;
    wire [11:0] rx_tlp_seq;
    wire [95:0] rx_tlp_hdr;
    wire [127:0] rx_tlp_dw;
    wire [95:0] ld_hdr;
    wire [127:0] ld_data;
    wire [2:0]  ld_ndw;
    wire [1:0]  ld_type;
    wire        rc_rel_vld;
    wire [1:0]  rc_rel_ch;
    wire        rc_rel_has_data;
    wire [5:0]  rc_rel_ndw;
    wire [15:0] dbg_stat;
    wire [7:0]  fc_txcnt;

    pcie_ep_mac #(.SCRAM_EN(1), .FAST_SIM(FAST_SIM), .DOWNSTREAM(0)) u_mac (
        .pipe_clk          (clk),
        .pipe_rst_n        (rst_n),
        .pipe_tx_data      (tx_data),
        .pipe_tx_charisk   (tx_ki),
        .pipe_tx_elec_idle (tx_elec_idle),
        .pipe_tx_compliance(tx_compliance),
        .pipe_tx_detect_rx (tx_detect_rx),
        .pipe_powerdown    (powerdown),
        .pipe_rx_data      (rx_data),
        .pipe_rx_charisk   (rx_ki),
        .pipe_rx_valid     (~rx_elec_idle),
        .pipe_rx_elec_idle (rx_elec_idle),
        .pipe_rx_status    (3'b011),
        .pipe_phy_status   (1'b1),
        .pipe_rx_polarity  (),
        .link_up           (link_up),
        .ltssm_state       (ltssm),
        .dl_active         (dl_active),
        .rx_tlp_vld        (rx_tlp_vld),
        .rx_tlp_seq        (rx_tlp_seq),
        .rx_tlp_hdr        (rx_tlp_hdr),
        .rx_tlp_dw         (rx_tlp_dw),
        .tl_ld_vld         (ld_vld),
        .tl_ld_hdr         (ld_hdr),
        .tl_ld_data        (ld_data),
        .tl_ld_ndw         (ld_ndw),
        .tl_ld_type        (ld_type),
        .tl_ld_rdy         (ld_rdy),
        .tl_rc_rel_vld     (rc_rel_vld),
        .tl_rc_rel_ch      (rc_rel_ch),
        .tl_rc_rel_has_data(rc_rel_has_data),
        .tl_rc_rel_ndw     (rc_rel_ndw),
        .dbg_stat          (dbg_stat),
        .fc_txcnt_out      (fc_txcnt)
    );

    // ---- Type0 配置空间 + BAR0 用户寄存器 ----
    wire [31:0] bar0_rdata, bar0_wdata;
    wire [3:0]  bar0_wbe;
    wire        bar0_we;
    wire [9:0]  bar0_addr;
    reg         msi_req;

    tl_cfg #(.VENDOR_ID(VENDOR_ID), .DEVICE_ID(DEVICE_ID),
             .BAR0_MASK(BAR0_MASK)) u_tl (
        .clk        (clk),
        .rst_n      (rst_n),
        .link_up    (link_up),
        .dl_active  (dl_active),
        .rx_tlp_vld (rx_tlp_vld),
        .rx_tlp_seq (rx_tlp_seq),
        .rx_tlp_hdr (rx_tlp_hdr),
        .rx_tlp_dw  (rx_tlp_dw),
        .ld_vld     (ld_vld),
        .ld_hdr     (ld_hdr),
        .ld_data    (ld_data),
        .ld_ndw     (ld_ndw),
        .ld_type    (ld_type),
        .ld_rdy     (ld_rdy),
        .rc_rel_vld      (rc_rel_vld),
        .rc_rel_ch       (rc_rel_ch),
        .rc_rel_has_data (rc_rel_has_data),
        .rc_rel_ndw      (rc_rel_ndw),
        .bar0_rdata (bar0_rdata),
        .bar0_wdata (bar0_wdata),
        .bar0_we    (bar0_we),
        .bar0_wbe   (bar0_wbe),
        .bar0_addr  (bar0_addr),
        .msi_req    (msi_req)
    );

    tl_bar0 u_bar0 (
        .clk   (clk),
        .rst_n (rst_n),
        .addr  (bar0_addr),
        .we    (bar0_we),
        .wbe   (bar0_wbe),
        .wdata (bar0_wdata),
        .rdata (bar0_rdata)
    );

    // doorbell: BAR0 word15 写 -> MSI (与单 EP 演示一致)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) msi_req <= 1'b0;
        else begin
            msi_req <= 1'b0;
            if (bar0_we && (bar0_wbe == 4'hF) && (bar0_addr == 10'h00F)) msi_req <= 1'b1;
        end
    end

    assign tl_active = rx_tlp_vld | ld_vld;

endmodule
