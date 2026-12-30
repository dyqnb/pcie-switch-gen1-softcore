`timescale 1ns/1ps
`include "build_cfg.vh"   // 构建变体宏 (make_proj.tcl 生成: nodbg 定义 DEBUG_ILA_OFF)
//-----------------------------------------------------------------------------
// pcie_ep_top.v -- PCIe 软核 EP 板级顶层 (P5, XC7A35T-FGG484-1 NIC 卡)
//
// 层次: gt_glue (IBUFDS_GTE2 + MMCM + GTPE2 PIPE 封装) <-> pcie_ep_mac
//       <-> tl_cfg + tl_bar0 + 用户 doorbell->MSI 演示块
// 演示行为: 主机写 BAR0 word15 (doorbell) -> EP 发一条 MSI (posted MemWr,
//           目标/数据 = 主机经 MSI Cap 配置的 MsgAddr/MsgData)。
// LED: led_link   = 链路 L0 (点亮常亮)
//      led_active = TLP 收发活动指示 (翻转)
// 引脚: 见 design/constraints/pcie_ep_a35t.xdc (取自 ref/fpga XDMA 工程板卡)
//-----------------------------------------------------------------------------
module pcie_ep_top #(
    // 环回自检: 0=正常对主机, 1=近端PCS环回, 2=近端PMA环回 (无主机时可自检 PHY)
    parameter [2:0] LOOPBACK = 3'b000
) (
    input  wire       sys_clk_p,          // PCIe 参考时钟 200MHz 差分
    input  wire       sys_clk_n,
    input  wire       sys_rst_n,          // 板级复位
    input  wire       pcie_rxp,           // lane0 串行
    input  wire       pcie_rxn,
    output wire       pcie_txp,
    output wire       pcie_txn,
    output wire       led_link,
    output wire       led_active
);
    // ---- PHY ----
    wire        pipe_clk, pipe_rst_n, mmcm_lock;
    wire [4:0]  gt_reset_fsm;
    wire [15:0] pipe_tx_data, pipe_rx_data;
    wire [1:0]  pipe_tx_charisk, pipe_rx_charisk;
    wire        pipe_tx_elec_idle, pipe_tx_compliance, pipe_tx_detect_rx;
    wire [1:0]  pipe_powerdown;
    wire        pipe_rx_polarity;
    wire        pipe_rx_valid, pipe_rx_elec_idle, pipe_phy_status;
    wire [2:0]  pipe_rx_status;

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
        .mac_tx_data       (pipe_tx_data),
        .mac_tx_charisk    (pipe_tx_charisk),
        .mac_tx_elec_idle  (pipe_tx_elec_idle),
        .mac_tx_compliance (pipe_tx_compliance),
        .mac_tx_detect_rx  (pipe_tx_detect_rx),
        .mac_powerdown     (pipe_powerdown),
        .mac_rx_polarity   (pipe_rx_polarity),
        .mac_rx_data       (pipe_rx_data),
        .mac_rx_charisk    (pipe_rx_charisk),
        .mac_rx_valid      (pipe_rx_valid),
        .mac_rx_elec_idle  (pipe_rx_elec_idle),
        .mac_phy_status    (pipe_phy_status),
        .mac_rx_status     (pipe_rx_status),
        .mmcm_lock         (mmcm_lock),
        .gt_reset_fsm      (gt_reset_fsm)
    );

    // ---- MAC ----
    wire        link_up, dl_active;
    wire [5:0]  ltssm_state;
    wire        rx_tlp_vld, tl_ld_vld, tl_ld_rdy;
    wire [11:0] rx_tlp_seq;
    wire [95:0] rx_tlp_hdr;
    wire [127:0] rx_tlp_dw;
    wire [95:0]  tl_ld_hdr;
    wire [127:0] tl_ld_data;
    wire [2:0]   tl_ld_ndw;
    wire [1:0]   tl_ld_type;
    wire         tl_rc_rel_vld;
    wire [1:0]   tl_rc_rel_ch;
    wire         tl_rc_rel_has_data;
    wire [5:0]   tl_rc_rel_ndw;
    wire [15:0]  dbg_stat;            // MAC 调试状态 (ILA probe5)
    wire [7:0]   fc_txcnt;            // dl_fc 已发出的帧数 (ILA probe6)
    wire [31:0]  bar0_rdata, bar0_wdata;
    wire [3:0]   bar0_wbe;
    wire         bar0_we;
    wire [9:0]   bar0_addr;

    pcie_ep_mac #(.SCRAM_EN(1)) u_mac (
        .pipe_clk          (pipe_clk),
        .pipe_rst_n        (pipe_rst_n),
        .pipe_tx_data      (pipe_tx_data),
        .pipe_tx_charisk   (pipe_tx_charisk),
        .pipe_tx_elec_idle (pipe_tx_elec_idle),
        .pipe_tx_compliance(pipe_tx_compliance),
        .pipe_tx_detect_rx (pipe_tx_detect_rx),
        .pipe_powerdown    (pipe_powerdown),
        .pipe_rx_data      (pipe_rx_data),
        .pipe_rx_charisk   (pipe_rx_charisk),
        .pipe_rx_valid     (pipe_rx_valid),
        .pipe_rx_elec_idle (pipe_rx_elec_idle),
        .pipe_rx_status    (pipe_rx_status),
        .pipe_phy_status   (pipe_phy_status),
        .pipe_rx_polarity  (pipe_rx_polarity),
        .link_up           (link_up),
        .ltssm_state       (ltssm_state),
        .dl_active         (dl_active),
        .rx_tlp_vld        (rx_tlp_vld),
        .rx_tlp_seq        (rx_tlp_seq),
        .rx_tlp_hdr        (rx_tlp_hdr),
        .rx_tlp_dw         (rx_tlp_dw),
        .tl_ld_vld         (tl_ld_vld),
        .tl_ld_hdr         (tl_ld_hdr),
        .tl_ld_data        (tl_ld_data),
        .tl_ld_ndw         (tl_ld_ndw),
        .tl_ld_type        (tl_ld_type),
        .tl_ld_rdy         (tl_ld_rdy),
        .tl_rc_rel_vld     (tl_rc_rel_vld),
        .tl_rc_rel_ch      (tl_rc_rel_ch),
        .tl_rc_rel_has_data(tl_rc_rel_has_data),
        .tl_rc_rel_ndw     (tl_rc_rel_ndw),
        .dbg_stat          (dbg_stat),
        .fc_txcnt_out      (fc_txcnt)
    );

    // ---- TL: 配置空间 + BAR0 + MSI ----
    reg  msi_req;

    tl_cfg u_tl (
        .clk        (pipe_clk),
        .rst_n      (pipe_rst_n),
        .link_up    (link_up),
        .dl_active  (dl_active),
        .rx_tlp_vld (rx_tlp_vld),
        .rx_tlp_seq (rx_tlp_seq),
        .rx_tlp_hdr (rx_tlp_hdr),
        .rx_tlp_dw  (rx_tlp_dw),
        .ld_vld     (tl_ld_vld),
        .ld_hdr     (tl_ld_hdr),
        .ld_data    (tl_ld_data),
        .ld_ndw     (tl_ld_ndw),
        .ld_type    (tl_ld_type),
        .ld_rdy     (tl_ld_rdy),
        .rc_rel_vld      (tl_rc_rel_vld),
        .rc_rel_ch       (tl_rc_rel_ch),
        .rc_rel_has_data (tl_rc_rel_has_data),
        .rc_rel_ndw      (tl_rc_rel_ndw),
        .bar0_rdata (bar0_rdata),
        .bar0_wdata (bar0_wdata),
        .bar0_we    (bar0_we),
        .bar0_wbe   (bar0_wbe),
        .bar0_addr  (bar0_addr),
        .msi_req    (msi_req)
    );

    tl_bar0 u_bar0 (
        .clk   (pipe_clk),
        .rst_n (pipe_rst_n),
        .addr  (bar0_addr),
        .we    (bar0_we),
        .wbe   (bar0_wbe),
        .wdata (bar0_wdata),
        .rdata (bar0_rdata)
    );

    // ---- TL 活动计数 (ILA probe6): 收到的 TLP / 发出的 TLP ----
    //   rx_tlp_cnt 增加 = 主机在访问我们 (CfgRd/MemWr...)
    //   tx_tlp_cnt 增加 = 我们在回应 (CplD/MSI)
    reg [7:0] rx_tlp_cnt, tx_tlp_cnt;
    always @(posedge pipe_clk or negedge pipe_rst_n) begin
        if (!pipe_rst_n) begin
            rx_tlp_cnt <= 8'd0;
            tx_tlp_cnt <= 8'd0;
        end else begin
            if (rx_tlp_vld  && rx_tlp_cnt != 8'hFF) rx_tlp_cnt <= rx_tlp_cnt + 8'd1;
            if (tl_ld_vld   && tx_tlp_cnt != 8'hFF) tx_tlp_cnt <= tx_tlp_cnt + 8'd1;
        end
    end

    // ---- LTSSM 进入次数 (判断是否在 L0 <-> 训练 之间反复) ----
    reg [7:0] l0_cnt, poll_cnt;
    reg       l0_d, poll_d;
    always @(posedge pipe_clk or negedge pipe_rst_n) begin
        if (!pipe_rst_n) begin
            l0_cnt <= 8'd0; poll_cnt <= 8'd0; l0_d <= 1'b0; poll_d <= 1'b0;
        end else begin
            l0_d   <= (ltssm_state == 6'h16);
            poll_d <= (ltssm_state == 6'h04);
            if ((ltssm_state == 6'h16) && !l0_d   && l0_cnt   != 8'hFF) l0_cnt   <= l0_cnt + 8'd1;
            if ((ltssm_state == 6'h04) && !poll_d && poll_cnt != 8'hFF) poll_cnt <= poll_cnt + 8'd1;
        end
    end

    // ---- 用户演示块: BAR0 word15 doorbell -> MSI 请求 ----
    always @(posedge pipe_clk or negedge pipe_rst_n) begin
        if (!pipe_rst_n) msi_req <= 1'b0;
        else begin
            msi_req <= 1'b0;
            if (bar0_we && (bar0_wbe == 4'hF) && (bar0_addr == 10'h00F))
                msi_req <= 1'b1;
        end
    end

    // ------------------------------------------------------------------
    // ILA 调试总线 (P5 硬件调试): mark_debug 供综合保留, 仅调试构建
    //   配合 synth -mark_debug + dbg_ila.tcl 插入 ILA 核
    // ------------------------------------------------------------------
    wire [5:0]  dbg_ltssm;
    wire [15:0] dbg_link;   // 见下方 assign (粘滞诊断 + DLLP 计数)
    wire [17:0] dbg_rx;     // {rx_charisk[1:0], rx_data[15:0]}
    wire [17:0] dbg_tx;     // {tx_charisk[1:0], tx_data[15:0]}
    wire [9:0]  dbg_gt;     // {powerdown[1:0], rx_status[2:0], gt_reset_fsm[4:0]}

    assign dbg_ltssm = ltssm_state;
    // ---- 接收方向活动粘滞标志 (定位 "L0 后 RX 是否有数据") ----
    reg rx_nz_seen, rx_k_seen;          // 见过非零 RX 数据 / 见过 K 码
    always @(posedge pipe_clk or negedge pipe_rst_n) begin
        if (!pipe_rst_n) begin
            rx_nz_seen <= 1'b0;
            rx_k_seen  <= 1'b0;
        end else begin
            if (pipe_rx_data != 16'd0 || pipe_rx_charisk != 2'b00) rx_nz_seen <= 1'b1;
            if (pipe_rx_charisk != 2'b00)                          rx_k_seen  <= 1'b1;
        end
    end

    // dbg_link[15:0]:
    //  [15:12] 收到合法 DLLP 计数低 4 位
    //  [11]    dl_active
    //  [10]    rx 从未见过 K 码 (1=没见过)
    //  [9]     rx 从未见过非零数据 (1=没见过)
    //  [8]     ltssm == L0 (0x16)
    //  [7]     link_up      [6] rx_elec_idle   [5] tx_elec_idle
    //  [4]     phy_status   [3] tx_detect_rx   [2] gt_reset_fsm[0]  [1] mmcm_lock
    assign dbg_link  = {dbg_stat[11:8], dl_active,
                        ~rx_k_seen, ~rx_nz_seen,
                        (ltssm_state == 6'h16),
                        link_up, pipe_rx_elec_idle, pipe_tx_elec_idle,
                        pipe_phy_status, pipe_tx_detect_rx,
                        gt_reset_fsm[0], mmcm_lock, 1'b0};
    assign dbg_rx    = {pipe_rx_charisk, pipe_rx_data};
    assign dbg_tx    = {pipe_tx_charisk, pipe_tx_data};
    assign dbg_gt    = {pipe_powerdown, pipe_rx_status, gt_reset_fsm[4:0]};

    // ------------------------------------------------------------------
    // ILA 核 (xilinx.com:ip:ila, 模块名 ila_link, 由工程脚本 create_ip 生成)
    //   深度 8192 @ pipe_clk(125MHz) ≈ 65µs; 5 条探针见上方 dbg_* 定义
    //   抓取: 下载后由硬件管理器设置触发 (建议 dbg_ltssm != 0 或 == 0x16)
    // ------------------------------------------------------------------
    // DEBUG_ILA=0 时裁剪 ILA (时序优化: 探针网占 MAC 周边拥塞大头)。
    // make_proj.tcl 会在 work 目录生成 build_cfg.vh 定义该宏; 仿真 stub 同理。
`ifdef DEBUG_ILA_OFF
    // (ILA 裁剪构建: dbg_* 总线仍保留寄存, 便于后续需要时重新挂 ILA)
`else
    ila_link u_ila (
        .clk    (pipe_clk),
        .probe0 (dbg_ltssm),
        .probe1 (dbg_link),
        .probe2 (dbg_rx),
        .probe3 (dbg_tx),
        .probe4 (dbg_gt),
        .probe5 (dbg_stat),      // dl_fc 内部状态 + DLLP 计数
        // probe6 (40bit): [39:32]=我们发出的FC帧数 [31:24]=进L0次数 [23:16]=进Polling次数
        //                 [15:8] =收到的TLP数   [7:0] =发出的TLP数
        .probe6 ({fc_txcnt, l0_cnt, poll_cnt, rx_tlp_cnt, tx_tlp_cnt})
    );
`endif

    // ---- LED ----
    reg act_tgl = 1'b0;
    always @(posedge pipe_clk) begin
        if (rx_tlp_vld || tl_ld_vld)
            act_tgl <= ~act_tgl;
    end
    assign led_link   = link_up;
    assign led_active = act_tgl;

endmodule
