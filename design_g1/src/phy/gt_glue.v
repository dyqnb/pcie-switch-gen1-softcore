`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// gt_glue.v -- GT 物理层集成 (P5, 板级)
//
// 组成: IBUFDS_GTE2 (200MHz PCIe 参考时钟) + pipe_clock (MMCM: PCLK 125MHz /
//       DCLK / OOBCLK) + pipe_wrapper (Xilinx 7-series PCIe PIPE GTPE2 封装,
//       GTPE2_COMMON QPLL 5GHz VCO -> 2.5G Gen1, 见 pipe_wrapper.v 头注)
//
// MAC 侧接口 = 标准 PIPE (16-bit @ 125MHz, 与 MAC 的 pipe_* 端口同名对接)。
// 时钟架构 (Xilinx PCIe PIPE 标准方案):
//   * PCLK = MMCM 从 TXOUTCLK (参考直出, TXOUTCLKSEL=3) 合成 125MHz 本地时钟
//   * TX 侧 TX buffer 旁路 (TXUSR), wrapper 复位 FSM 完成 TX 相位对齐
//   * RX 侧 RX buffer 吸收恢复时钟 ppm 漂移, CLK_CORRECT 删除 SKP
//   * MAC 全部逻辑单 PCLK 域
// 已知简化: 仅 Gen1 (PIPE_RATE 恒 00); TX 幅度/预加重固定; 极性不反转(由 MAC)。
//-----------------------------------------------------------------------------
module gt_glue #(
    parameter [2:0] LOOPBACK = 3'b000   // 0=正常, 1=近端PCS, 2=近端PMA (自检用)
) (
    // ---- 板级 ----
    input  wire        refclk_p,            // PCIe 参考时钟 200MHz (F6/F5)
    input  wire        refclk_n,
    input  wire        sys_rst_n,           // 板级复位 (异步入, wrapper 内部同步)
    input  wire        pcie_rxp,            // PCIe lane0 串行接收 (GTPE2_CHANNEL_X0Y1)
    input  wire        pcie_rxn,
    output wire        pcie_txp,
    output wire        pcie_txn,
    // ---- MAC 侧 (PIPE, PCLK 域) ----
    output wire        pipe_clk,            // PCLK 125MHz (MMCM)
    output wire        pipe_rst_n,
    input  wire [15:0] mac_tx_data,
    input  wire [1:0]  mac_tx_charisk,
    input  wire        mac_tx_elec_idle,
    input  wire        mac_tx_compliance,
    input  wire        mac_tx_detect_rx,
    input  wire [1:0]  mac_powerdown,
    input  wire        mac_rx_polarity,
    output wire [15:0] mac_rx_data,
    output wire [1:0]  mac_rx_charisk,
    output wire        mac_rx_valid,
    output wire        mac_rx_elec_idle,
    output wire        mac_phy_status,
    output wire [2:0]  mac_rx_status,
    // ---- 状态 (LED/调试) ----
    output wire        mmcm_lock,
    output wire [4:0]  gt_reset_fsm
);
    // ---- 参考时钟 ----
    wire refclk_o;
    IBUFDS_GTE2 u_ibufgt (
        .O      (refclk_o),
        .ODIV2  (),
        .CEB    (1'b0),
        .I      (refclk_p),
        .IB     (refclk_n)
    );

    // ---- 时钟 (MMCM) ----
    wire txoutclk, pclk, rxusrclk, dclk, oobclk;
    // PCLK 输出到 MAC (P5 勘误 E17: 此前遗漏此赋值, pipe_clk 悬空 -> xsim 为 z 不报错,
    // 综合把 MAC 时钟绑常量 0, 导致整个 MAC 被常量传播删除)
    assign pipe_clk = pclk;
        pipe_clock #(
        .PCIE_USERCLK1_FREQ (3),            // 125 MHz
        .PCIE_USERCLK2_FREQ (3)             // 125 MHz (MAC 单域 pipe_clk)
    ) u_clk (
        .CLK_TXOUTCLK (txoutclk),
        .CLK_RST_N    (sys_rst_n),
        .CLK_PCLK     (pclk),
        .CLK_RXUSRCLK (rxusrclk),
        .CLK_DCLK     (dclk),
        .CLK_OOBCLK   (oobclk),
        .CLK_USERCLK1 (),
        .CLK_USERCLK2 (),
        .CLK_MMCM_LOCK(mmcm_lock)
    );

    // ---- 复位: PCLK 域同步链 ----
    // 注意 (P5 综合勘误 E16): 复位不得与 mmcm_lock 组合相与 --
    // 综合期 GT/MMCM/BUFG 为空壳 (unisim_comp.v 纯声明), LOCKED 被绑常量 0,
    // pipe_rst_n 恒 0 会让综合把整个 MAC 当常量折叠删除 (xsim 无感)。
    // MMCM lock 的等待由 pipe_wrapper 复位 FSM 自身负责 (FSM_MMCM_LOCK 态)。
    reg [3:0] rst_sync;
    always @(posedge pclk or negedge sys_rst_n) begin
        if (!sys_rst_n) rst_sync <= 4'b0000;
        else            rst_sync <= {1'b1, rst_sync[3:1]};
    end
    assign pipe_rst_n = rst_sync[0];

    // ---- PIPE GT wrapper ----
    wire [31:0] w_rxdata;
    wire [3:0]  w_rxdatak;
    wire [2:0]  w_rxstatus3;
        pipe_wrapper #(
        .PCIE_SIM_MODE      ("FALSE"),      // 硬件 (非仿真加速)
        .PCIE_SIM_SPEEDUP   ("FALSE"),
        .PCIE_GT_DEVICE     ("GTP"),
        .PCIE_USE_MODE      ("1.0"),        // GTP IES/GES use mode
        .PCIE_PLL_SEL       ("CPLL"),       // GTP 用 COMMON PLL (本文件直连)
        .PCIE_EXT_CLK       ("TRUE"),
        .PCIE_ASYNC_EN      ("TRUE"),       // 参考时钟异步域 (板卡 200M vs 主机 100M)
        .PCIE_TXBUF_EN      ("FALSE"),      // TX buffer 旁路 + 相位对齐 (标准 PIPE 方案)
        .PCIE_RXBUF_EN      ("TRUE"),
        .PCIE_CHAN_BOND_EN  ("TRUE"),       // x1 单 lane, TS 序列触发缓冲对齐
        .PCIE_LINK_SPEED    (1),            // Gen1 only
        .PCIE_REFCLK_FREQ   (0),
        .PCIE_USERCLK2_FREQ (3),            // 125 MHz (见 §9.5 文档)
        .PCIE_TX_EIDLE_ASSERT_DELAY (3'd2),
        .LOOPBACK           (LOOPBACK)
    ) u_pipe (
        .PIPE_CLK           (refclk_o),
        .PIPE_RESET_N       (sys_rst_n),
        // 勘误 E26: PIPE_PCLK 是 wrapper 的输出端口 (EXT_CLK=TRUE 时为
        // assign PIPE_PCLK = PIPE_PCLK_IN 直通)。此前与 u_clk 的 CLK_PCLK 同接
        // pclk 造成双驱动 -- 仿真中两驱动相争恒为 X (MAC 永不复位), 综合期直通
        // LUT 被修剪所以硬件恰好未暴露。悬空之, pclk 仅由 pipe_clock 驱动。
        .PIPE_PCLK          (),
        .PIPE_PCLK_IN       (pclk),
        .PIPE_RXUSRCLK_IN   (rxusrclk),
        .PIPE_DCLK_IN       (dclk),
        .PIPE_OOBCLK_IN     (oobclk),
        .PIPE_MMCM_LOCK_IN  (mmcm_lock),
        .PIPE_MMCM_RST_N    (sys_rst_n),
        .PIPE_PCLK_LOCK     (),
        // TX
        .PIPE_TXDATA        ({16'd0, mac_tx_data}),
        .PIPE_TXDATAK       ({2'b00, mac_tx_charisk}),
        .PIPE_TXP           (pcie_txp),
        .PIPE_TXN           (pcie_txn),
        .PIPE_TXDETECTRX    (mac_tx_detect_rx),
        .PIPE_TXELECIDLE    (mac_tx_elec_idle),
        .PIPE_TXCOMPLIANCE  (mac_tx_compliance),
        .PIPE_TXDEEMPH      (1'b0),
        .PIPE_TXMARGIN      (3'd0),
        .PIPE_TXSWING       (1'b0),
        // RX
        .PIPE_RXP           (pcie_rxp),
        .PIPE_RXN           (pcie_rxn),
        .PIPE_RXDATA        (w_rxdata),
        .PIPE_RXDATAK       (w_rxdatak),
        .PIPE_RXVALID       (mac_rx_valid),
        .PIPE_RXSTATUS      (mac_rx_status),
        .PIPE_RXELECIDLE    (mac_rx_elec_idle),
        .PIPE_PHYSTATUS     (mac_phy_status),
        .PIPE_PHYSTATUS_RST (),
        .PIPE_EYESCANDATAERROR (),
        .PIPE_RXCHANISALIGNED  (),
        .PIPE_RXPOLARITY    (mac_rx_polarity),
        .PIPE_POWERDOWN     (mac_powerdown),
        .PIPE_RATE          (2'b00),        // Gen1 固定
        .PIPE_TXOUTCLK_OUT  (txoutclk),
        .gt_reset_fsm       (gt_reset_fsm)
    );

    assign mac_rx_data    = w_rxdata[15:0];
    assign mac_rx_charisk = w_rxdatak[1:0];

endmodule
