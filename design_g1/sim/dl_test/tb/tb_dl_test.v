`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// tb_dl_test.v -- P3/P4 DLL+TL 验证 (EP 软核 vs 行为 mini-RC 桩, 未扰码)
//
// 链路: pcie_ep_mac <-> rc_dll_stub, 双向各 1 拍延迟 (PIPE 直连)
// 场景: 训练到 L0 -> FC 双向握手 (FI1/FI2) -> 桩发真实 CfgRd0 (seq0, 读 VID/DID)
//       -> EP dl_rx LCRC32/seq 校验 + 回 ACK -> tl_cfg 组装 CplD -> dl_tx 发送
//       -> 桩验证 CplD (LCRC/seq/BC=4/数据={DEVICE_ID,VENDOR_ID}) = PASS
// PASS 判据 = stub_pass (CplD 数据通路全链路: dl_rx -> tl_cfg -> dl_tx -> 线上帧)
//-----------------------------------------------------------------------------
module tb_dl_test;
    reg clk = 1'b0;
    always #4 clk = ~clk;                  // 125 MHz

    reg rst_n = 1'b0;
    initial begin
        #200 rst_n = 1'b1;
    end

    // ---- 简化 PHY: TxDetectRx 双脉冲握手 (同 pipe_phy_model) ----
    reg        phy_status = 1'b0;
    reg [7:0]  det_cnt = 8'd0;
    reg        det_d = 1'b0;
    wire       ep_tx_detect_rx;
    wire       det_start = ep_tx_detect_rx & ~det_d;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            det_d <= 1'b0; det_cnt <= 8'd0; phy_status <= 1'b0;
        end else begin
            det_d <= ep_tx_detect_rx;
            phy_status <= 1'b0;
            if (det_start) begin
                det_cnt <= 8'd1;
                phy_status <= 1'b1;                     // 起始脉冲
            end else if (det_cnt != 8'd0) begin
                if (det_cnt == 8'd5) begin
                    det_cnt <= 8'd0;
                    phy_status <= 1'b1;                 // 完成脉冲 (rx_status 恒 011)
                end else begin
                    det_cnt <= det_cnt + 8'd1;
                end
            end
        end
    end

    // ---- 桩发送线 ----
    wire [15:0] stub_tx_data;
    wire [1:0]  stub_tx_charisk;
    wire        stub_tx_elec_idle;
    wire        stub_pass, stub_cfgrd_sent, stub_dl_active;

    // ---- EP 软核 ----
    wire [15:0] ep_tx_data;
    wire [1:0]  ep_tx_charisk;
    wire        ep_tx_elec_idle;
    wire        ep_tx_compliance;
    wire        ep_rx_polarity;
    wire [1:0]  ep_powerdown;
    wire        ep_link_up, ep_dl_active;
    wire [5:0]  ep_ltssm;
    // TL 递交/加载 (tl_cfg 在 tb 层接入, MAC 保持 TL 无关)
    wire        rx_tlp_vld;
    wire [11:0] rx_tlp_seq;
    wire [95:0] rx_tlp_hdr;
    wire [127:0] rx_tlp_dw;
    wire        tl_ld_vld, tl_ld_rdy;
    wire [95:0] tl_ld_hdr;
    wire [127:0] tl_ld_data;
    wire [2:0]  tl_ld_ndw;
    wire [31:0] bar0_rdata, bar0_wdata;
    wire [3:0]  bar0_wbe;
    wire        bar0_we;
    wire [9:0]  bar0_addr;
    wire [1:0]  tl_ld_type;
    wire        tl_rc_rel_vld;
    wire [1:0]  tl_rc_rel_ch;
    wire        tl_rc_rel_has_data;
    wire [5:0]  tl_rc_rel_ndw;
    reg         msi_req = 1'b0;    // 用户 doorbell -> tl_cfg (声明须在实例前)

    // 桩 -> EP 接收方向 1 拍延迟
    reg [15:0] s2e_data = 16'h0;
    reg [1:0]  s2e_isk  = 2'b00;
    reg        s2e_vld  = 1'b1;
    always @(posedge clk) begin
        s2e_data <= stub_tx_data;
        s2e_isk  <= stub_tx_charisk;
        s2e_vld  <= 1'b1;
    end

    pcie_ep_mac #(.SCRAM_EN(0), .FAST_SIM(1)) u_dut (
        .pipe_clk         (clk),
        .pipe_rst_n       (rst_n),
        .pipe_tx_data     (ep_tx_data),
        .pipe_tx_charisk  (ep_tx_charisk),
        .pipe_tx_elec_idle(ep_tx_elec_idle),
        .pipe_tx_compliance(ep_tx_compliance),
        .pipe_tx_detect_rx(ep_tx_detect_rx),
        .pipe_powerdown   (ep_powerdown),
        .pipe_rx_data     (s2e_data),
        .pipe_rx_charisk  (s2e_isk),
        .pipe_rx_valid    (s2e_vld),
        .pipe_rx_elec_idle(1'b0),
        .pipe_rx_status   (3'b011),        // 接收端在位 (简化 PHY)
        .pipe_phy_status  (phy_status),
        .pipe_rx_polarity (ep_rx_polarity),
        .link_up          (ep_link_up),
        .ltssm_state      (ep_ltssm),
        .dl_active        (ep_dl_active),
        .rx_tlp_vld       (rx_tlp_vld),
        .rx_tlp_seq       (rx_tlp_seq),
        .rx_tlp_hdr       (rx_tlp_hdr),
        .rx_tlp_dw        (rx_tlp_dw),
        .tl_ld_vld        (tl_ld_vld),
        .tl_ld_hdr        (tl_ld_hdr),
        .tl_ld_data       (tl_ld_data),
        .tl_ld_ndw        (tl_ld_ndw),
        .tl_ld_type       (tl_ld_type),
        .tl_ld_rdy        (tl_ld_rdy),
        .tl_rc_rel_vld    (tl_rc_rel_vld),
        .tl_rc_rel_ch     (tl_rc_rel_ch),
        .tl_rc_rel_has_data(tl_rc_rel_has_data),
        .tl_rc_rel_ndw    (tl_rc_rel_ndw)
    );

    // ---- TL 配置空间 (P4) ----
    tl_cfg u_tl (
        .clk        (clk),
        .rst_n      (rst_n),
        .link_up    (ep_link_up),
        .dl_active  (ep_dl_active),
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

    // ---- BAR0 用户寄存器组 (tl_bar0 演示实现) ----
    tl_bar0 u_bar0 (
        .clk   (clk),
        .rst_n (rst_n),
        .addr  (bar0_addr),
        .we    (bar0_we),
        .wbe   (bar0_wbe),
        .wdata (bar0_wdata),
        .rdata (bar0_rdata)
    );

    // ---- 用户逻辑: doorbell (BAR0 word15 写) -> MSI 请求 ----
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) msi_req <= 1'b0;
        else begin
            msi_req <= 1'b0;
            if (bar0_we && (bar0_wbe == 4'hF) && bar0_addr == 10'h00F) begin
                msi_req <= 1'b1;
                $display("[%t] USER: doorbell hit (BAR0 word15=%08x) -> msi_req", $time, bar0_wdata);
            end
        end
    end

    // EP -> 桩接收方向 1 拍延迟
    reg [15:0] e2s_data = 16'h0;
    reg [1:0]  e2s_isk  = 2'b00;
    reg        e2s_vld  = 1'b1;
    always @(posedge clk) begin
        e2s_data <= ep_tx_data;
        e2s_isk  <= ep_tx_charisk;
        e2s_vld  <= ~ep_tx_elec_idle;
    end

    // ---- 行为 mini-RC 桩 ----
    rc_dll_stub #(.SCRAM(0)) u_stub (
        .pipe_clk         (clk),
        .pipe_rst_n       (rst_n),
        .pipe_tx_data     (stub_tx_data),
        .pipe_tx_charisk  (stub_tx_charisk),
        .pipe_tx_elec_idle(stub_tx_elec_idle),
        .pipe_rx_data     (e2s_data),
        .pipe_rx_charisk  (e2s_isk),
        .pipe_rx_valid    (e2s_vld),
        .stub_pass      (stub_pass),
        .stub_cfgrd_sent(stub_cfgrd_sent),
        .stub_dl_active (stub_dl_active)
    );

    // ---- 关键事件打印 ----
    always @(posedge clk) begin
        if (rx_tlp_vld)
            $display("[%t] EP_RX_TLP: seq=%0d hdr=%06x_%06x_%06x dw=%08x",
                     $time, rx_tlp_seq, rx_tlp_hdr[95:64], rx_tlp_hdr[63:32],
                     rx_tlp_hdr[31:0], rx_tlp_dw[31:0]);
        if (tl_ld_vld)
            $display("[%t] EP_TX_CPLD: hdr=%06x_%06x_%06x data=%08x",
                     $time, tl_ld_hdr[95:64], tl_ld_hdr[63:32],
                     tl_ld_hdr[31:0], tl_ld_data[31:0]);
        if (bar0_we)
            $display("[%t] EP_BAR0_WR: addr=%03x data=%08x", $time, bar0_addr, bar0_wdata);
    end

    // DLL 状态周期探针
    reg [11:0] dx_i = 12'd0;
    always @(posedge clk) begin
        dx_i <= dx_i + 12'd1;
        if (dx_i == 12'd512)
            $display("[%t] DXSTAT: EP[bm=%b p2=%b act=%b dbad=%0d tok=%0d tbad=%0d cplav=%0d av=%03h/%03h] STUB[act=%b cld=%b ufc=%0d]",
                     $time,
                     u_dut.u_fc.peer_fc1_bm, u_dut.u_fc.phase2, u_dut.dl_active,
                     u_dut.u_dl_rx.stat_dllp_bad, u_dut.u_dl_rx.stat_tlp_ok,
                     u_dut.u_dl_rx.stat_tlp_bad, u_dut.u_dl_tx.cpl_avail,
                     u_dut.u_fc.cpl_lim_h, u_dut.u_fc.cpl_lim_d,
                     u_stub.dll_active, u_stub.dll_cfgrd, u_stub.ufc_cnt);
    end

    // ---- [v1.1] ld_rdy 诊断 (仅 +LDRDY_DBG) ----
    reg        ld_dbg_on = 1'b0;
    integer    ld_dbg_cnt = 0;
    initial    ld_dbg_on = $test$plusargs("LDRDY_DBG");
    always @(posedge clk) begin
        if (ld_dbg_on) begin
            if (rx_tlp_vld)         ld_dbg_cnt <= 0;
            else if (ld_dbg_cnt < 24) ld_dbg_cnt <= ld_dbg_cnt + 1;
            if (ld_dbg_cnt < 24)
                $display("[%t] LDRDY: rdy=%b ir=%b lu=%b cpl=%0d np=%0d p=%0d typ=%0d sel=%0d req=%0d rpb=%b frmb=%b unack=%0d lst=%0d ldv=%b",
                         $time, u_dut.u_dl_tx.ld_rdy, u_dut.in_recovery, u_dut.link_up_int,
                         u_dut.u_dl_tx.cpl_avail, u_dut.u_dl_tx.np_avail, u_dut.u_dl_tx.p_avail,
                         u_dut.tl_ld_type, u_dut.u_dl_tx.cred_sel, u_dut.u_dl_tx.req_cred,
                         u_dut.u_dl_tx.rp_busy, u_dut.u_dl_tx.frame_busy,
                         u_dut.u_dl_tx.unack_cnt, u_dut.u_dl_tx.lstate, u_dut.tl_ld_vld);
        end
    end

    // LTSSM 轨迹
    reg [5:0] lt_d = 6'hFF;    always @(posedge clk) begin
        if (ep_ltssm !== lt_d) begin
            $display("[%t] EP_LTSSM: %02h link_up=%b", $time, ep_ltssm, ep_link_up);
            lt_d = ep_ltssm;
        end
    end

    // ---- 场景判定 ----
    initial begin
        #1_000_000;                            // 1 ms 保护
        $display("[%t] SIM_RESULT: FAIL timeout (pass=%b cfgd=%b memrd=%b msi=%b cfgwrcpl=%b step=%0d dlact=%b)",
                 $time, stub_pass, u_stub.cfgd_ok, u_stub.memrd_ok, u_stub.msi_ok,
                 u_stub.cfgwr_ok, u_stub.tx_step, ep_dl_active);
        $finish;
    end

    always @(posedge clk) begin
        if (stub_pass) begin
            $display("[%t] SIM_RESULT: PASS P4x (CfgRd CplD + CfgWr Cpl + BAR0 读回 + MSI posted MemWr 全验证)", $time);
            $finish;
        end
    end

endmodule
