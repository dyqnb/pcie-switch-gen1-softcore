`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// switch_top.v -- Gen1 x1 3 端口交换机板级顶层 (XC7A35T)
//
//   gt_glue (IBUFDS_GTE2 + MMCM + GTPE2 PIPE 封装) <-> switch_core
//   switch_core 内含: up 端口 (Type1 桥) + 2 个 down 端口 + 2 个片内 EP
//
// 引脚与约束见 design_switch/constraints/ (与单 EP 参考板一致)。
// 使用边界见 switch_core.v 文件头与 docs/02_architecture.md。
//-----------------------------------------------------------------------------
module switch_top #(
    parameter [2:0] LOOPBACK    = 3'b000,   // 0=正常 1=PCS环回 2=PMA环回 (仅 PHY 自检)
    parameter       FAST_SIM    = 0,        // 上板必须 0
    parameter [7:0] LINK_NUM_D0 = 8'd1,     // down0 链路号
    parameter [7:0] LINK_NUM_D1 = 8'd1      // down1 链路号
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

    switch_core #(
        .FAST_SIM   (FAST_SIM),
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
        .led_link        (led_link),
        .led_active      (led_active),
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

        // 片内已含 EP, 下行 PIPE 外露口不使用 (接收侧置空闲)
        .d0_pipe_tx_data      (),
        .d0_pipe_tx_ki        (),
        .d0_pipe_tx_ei        (),
        .d0_pipe_tx_compliance(),
        .d0_pipe_tx_detect_rx (),
        .d0_pipe_powerdown    (),
        .d0_pipe_rx_data      (16'h0000),
        .d0_pipe_rx_ki        (2'b00),
        .d0_pipe_rx_ei        (1'b1),
        .d1_pipe_tx_data      (),
        .d1_pipe_tx_ki        (),
        .d1_pipe_tx_ei        (),
        .d1_pipe_tx_compliance(),
        .d1_pipe_tx_detect_rx (),
        .d1_pipe_powerdown    (),
        .d1_pipe_rx_data      (16'h0000),
        .d1_pipe_rx_ki        (2'b00),
        .d1_pipe_rx_ei        (1'b1)
    );

    (* keep = "true" *) wire [63:0] dbg_ltssm_k = {up_ltssm, d0_ltssm, d1_ltssm,
                                                   ep0_ltssm, ep1_ltssm,
                                                   up_link, d0_link, d1_link,
                                                   ep0_link, ep1_link};
    (* keep = "true" *) wire [95:0] dbg_stat_k  = {up_ur, up_fw, d0_ur, d0_fw,
                                                   d1_ur, d1_fw};

endmodule
