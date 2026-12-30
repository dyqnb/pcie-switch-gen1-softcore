`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// switch_only_top.v -- "只有交换机" 的板级顶层 (不带片内 EP)
//
//   gt_glue (IBUFDS_GTE2 + MMCM + GTPE2 PIPE) <-> switch_core (WITH_EP=0)
//   1 个上行 GT 端口 + 2 个下行 PIPE 端口; 下行 PIPE 在本板上没有链路对端,
//   因此 down0/down1 会停在 Detect (这是预期行为, 不是故障)。
//
// 与 switch_top.v (demo, 带 2 个片内 EP) 的区别只在 3 处:
//   1) switch_core 的 WITH_EP = 0
//   2) down PIPE 接收侧恒为空闲 (rx_elec_idle = 1)
//   3) led_link 只表示"上行链路 L0" (demo 版表示 5 条链路全 L0)
//
// 下行 TX 用 (* keep *) 保住, 避免没有消费者时被综合裁掉 —— 这样本镜像的
// 资源数才是"真实 3 端口交换机"的数, 与 demo 镜像可以直接相减。
//
// 上板验收 (M1a): 主机能看到 01:00.0 的 Type1 桥, 配置空间可读写,
//   窗口寄存器 0xE0/0xE4 可编程; 02/03 总线下无设备 (符合预期)。
//-----------------------------------------------------------------------------
module switch_only_top #(
    parameter [2:0] LOOPBACK    = 3'b000,   // 0=正常 1=PCS环回 2=PMA环回 (仅 PHY 自检)
    parameter       FAST_SIM    = 0,        // 上板必须 0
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

    // 下行 PIPE TX: 无对端, 用 keep 保住整条 TX 通路 (资源可比性)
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

    // switch_only: 只有上行链路有意义 (下行无对端)
    assign led_link   = up_link;
    assign led_active = led_active_c;

    (* keep = "true" *) wire [63:0] dbg_ltssm_k = {up_ltssm, d0_ltssm, d1_ltssm,
                                                   ep0_ltssm, ep1_ltssm,
                                                   up_link, d0_link, d1_link,
                                                   ep0_link, ep1_link};
    (* keep = "true" *) wire [95:0] dbg_stat_k  = {up_ur, up_fw, d0_ur, d0_fw,
                                                   d1_ur, d1_fw};

endmodule
