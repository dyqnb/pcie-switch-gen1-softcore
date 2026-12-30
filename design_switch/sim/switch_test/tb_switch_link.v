`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// tb_switch_link.v -- 交换机全栈链路训练 + 端到端配置访问 (无 GT)
//
//   行为 mini-RC (rc_dll_stub) <==PIPE 1 拍延迟==> switch_core
//   switch_core 内部: up 端口 <-> 矩阵 <-> down0/down1 <==PIPE 直连==> EP0/EP1
//
// 判据:
//   L1: up 链路 + d0/d1 链路 + EP0/EP1 链路全部 L0 (link_up)
//   L2: RC 的 CfgRd0 (Type0, bus=基址, dev0) 由 up 端口本地 Type1 应答,
//       并顺带学习 Primary Bus (E53)。demo/solo 用基址 1 (真实主机拓扑),
//       iso 用基址 0 (旧拓扑) -> bus{b}=up, bus{b+1}=down0/1, bus{b+2}=EP0,
//       bus{b+3}=EP1
//   L3: RC 读 bus{b+2} dev0 (EP0) 与 bus{b+3} dev0 (EP1) 的 VID/DID, 经
//       Type1->Type0 改写 + EP 应答 + 反向转发, 数据回到 RC
//   L4: RC 读 bus{b+1} dev0 (down0 自身 Type1), bus{b+1} dev1 (down1 自身 Type1)
//
// 用法: xsim tb_switch_link -testplusarg SW_ALL
//-----------------------------------------------------------------------------
module tb_switch_link;
`ifdef SW_RT
    parameter FAST_SIM = 0;               // 上板同款超时 (xvlog -d SW_RT)
`else
    parameter FAST_SIM = 1;               // 1=仿真缩短超时 (默认)
`endif
`ifdef SW_SOLO
    // 只有交换机: 不带 EP, 下行也没有对端 (等价 switch_only 上板镜像)
    parameter WITH_EP = 0;
    parameter EXT_EP  = 0;
`elsif SW_NO_EP
    // 只有交换机: DUT 不带 EP, 2 个 EP 作为"外部器件"挂在 TB 侧
    parameter WITH_EP = 0;
    parameter EXT_EP  = 1;
`else
    // 片内集成 2 个 EP (上板 demo 镜像)
    parameter WITH_EP = 1;
    parameter EXT_EP  = 1;
`endif
    localparam SOLO = (!WITH_EP) && (!EXT_EP);
    reg clk = 1'b0;
    always #4 clk = ~clk;                 // 125 MHz

    reg rst_n = 1'b0;
    initial begin #400 rst_n = 1'b1; end

    // =============================================================
    // 上行 PIPE: 行为 PHY (TxDetectRx -> PhyStatus 脉冲)
    // =============================================================
    reg        phy_status = 1'b0;
    reg [7:0]  det_cnt = 8'd0;
    reg        det_d   = 1'b0;
    wire       up_tx_detect_rx;
    wire       det_start = up_tx_detect_rx & ~det_d;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            det_d <= 1'b0; det_cnt <= 8'd0; phy_status <= 1'b0;
        end else begin
            det_d <= up_tx_detect_rx;
            phy_status <= 1'b0;
            if (det_start) begin
                det_cnt <= 8'd1; phy_status <= 1'b1;
            end else if (det_cnt != 8'd0) begin
                if (det_cnt == 8'd5) begin
                    det_cnt <= 8'd0; phy_status <= 1'b1;
                end else det_cnt <= det_cnt + 8'd1;
            end
        end
    end

    // =============================================================
    // switch_core
    // =============================================================
    wire [15:0] up_tx_data, up_rx_data;
    wire [1:0]  up_tx_ki, up_rx_ki;
    wire        up_tx_ei, up_tx_compliance, up_tx_detect_rx_w;
    wire [1:0]  up_powerdown;
    wire        up_rx_polarity, up_rx_valid, up_rx_ei, up_phy_status;

    wire [5:0]  lt_up, lt_d0, lt_d1, lt_ep0, lt_ep1;
    wire        lk_up, lk_d0, lk_d1, lk_ep0, lk_ep1;
    wire [15:0] ur_up, fw_up, ur_d0, fw_d0, ur_d1, fw_d1;

    assign up_tx_detect_rx = up_tx_detect_rx_w;

    // ---- 下行 PIPE (DUT 外露口 <-> 外部 EP 或悬空) ----
    wire [15:0] d0p_tx_data, d1p_tx_data;
    wire [1:0]  d0p_tx_ki,   d1p_tx_ki;
    wire        d0p_tx_ei,   d1p_tx_ei;
    wire        d0p_tx_comp, d1p_tx_comp, d0p_tx_drx, d1p_tx_drx;
    wire [1:0]  d0p_pd,      d1p_pd;
    // 外部 EP (只有 WITH_EP=0 时有驱动)
    wire [15:0] ep0_tx_data, ep1_tx_data;
    wire [1:0]  ep0_tx_ki,   ep1_tx_ki;
    wire        ep0_tx_ei,   ep1_tx_ei;
    wire        ep0_t_link,  ep1_t_link;
    wire [5:0]  ep0_t_ltssm, ep1_t_ltssm;
    wire        ep0_t_act,   ep1_t_act;

    wire [15:0] d0_peer_tx_data = EXT_EP ? ep0_tx_data : 16'h0000;
    wire [1:0]  d0_peer_tx_ki   = EXT_EP ? ep0_tx_ki   : 2'b00;
    wire        d0_peer_tx_ei   = EXT_EP ? ep0_tx_ei   : 1'b1;
    wire [15:0] d1_peer_tx_data = EXT_EP ? ep1_tx_data : 16'h0000;
    wire [1:0]  d1_peer_tx_ki   = EXT_EP ? ep1_tx_ki   : 2'b00;
    wire        d1_peer_tx_ei   = EXT_EP ? ep1_tx_ei   : 1'b1;

    // 链路状态: demo 用 DUT 内部 EP, iso 用 TB 外部 EP
    wire [5:0]  lt_ep0_c = WITH_EP ? lt_ep0 : ep0_t_ltssm;
    wire [5:0]  lt_ep1_c = WITH_EP ? lt_ep1 : ep1_t_ltssm;
    wire        lk_ep0_c = WITH_EP ? lk_ep0 : ep0_t_link;
    wire        lk_ep1_c = WITH_EP ? lk_ep1 : ep1_t_link;

    switch_core #(.FAST_SIM(FAST_SIM), .WITH_EP(WITH_EP),
                  .LINK_NUM_D0(8'd1), .LINK_NUM_D1(8'd1)) u_dut (
        .pipe_clk        (clk),
        .pipe_rst_n      (rst_n),
        .up_tx_data      (up_tx_data),
        .up_tx_ki        (up_tx_ki),
        .up_tx_ei        (up_tx_ei),
        .up_tx_compliance(up_tx_compliance),
        .up_tx_detect_rx (up_tx_detect_rx_w),
        .up_powerdown    (up_powerdown),
        .up_rx_data      (up_rx_data),
        .up_rx_ki        (up_rx_ki),
        .up_rx_valid     (up_rx_valid),
        .up_rx_ei        (up_rx_ei),
        .up_rx_status    (3'b011),
        .up_phy_status   (phy_status),
        .up_rx_polarity  (up_rx_polarity),
        .led_link        (),
        .led_active      (),
        .o_up_ltssm      (lt_up), .o_d0_ltssm(lt_d0), .o_d1_ltssm(lt_d1),
        .o_ep0_ltssm     (lt_ep0), .o_ep1_ltssm(lt_ep1),
        .o_up_link       (lk_up), .o_d0_link(lk_d0), .o_d1_link(lk_d1),
        .o_ep0_link      (lk_ep0), .o_ep1_link(lk_ep1),
        .o_up_ur(ur_up), .o_up_fw(fw_up), .o_d0_ur(ur_d0), .o_d0_fw(fw_d0),
        .o_d1_ur(ur_d1), .o_d1_fw(fw_d1),
        .d0_pipe_tx_data(d0p_tx_data), .d0_pipe_tx_ki(d0p_tx_ki),
        .d0_pipe_tx_ei(d0p_tx_ei),
        .d0_pipe_tx_compliance(d0p_tx_comp), .d0_pipe_tx_detect_rx(d0p_tx_drx),
        .d0_pipe_powerdown(d0p_pd),
        .d0_pipe_rx_data(d0_peer_tx_data), .d0_pipe_rx_ki(d0_peer_tx_ki),
        .d0_pipe_rx_ei(d0_peer_tx_ei),
        .d1_pipe_tx_data(d1p_tx_data), .d1_pipe_tx_ki(d1p_tx_ki),
        .d1_pipe_tx_ei(d1p_tx_ei),
        .d1_pipe_tx_compliance(d1p_tx_comp), .d1_pipe_tx_detect_rx(d1p_tx_drx),
        .d1_pipe_powerdown(d1p_pd),
        .d1_pipe_rx_data(d1_peer_tx_data), .d1_pipe_rx_ki(d1_peer_tx_ki),
        .d1_pipe_rx_ei(d1_peer_tx_ei)
    );

    // =============================================================
    // 外部 EP (只有 SW_NO_EP 模式): 作为下行链路的真实对端
    // 与片内 EP 用的是同一份 ep_softcore.v, 只是例化位置不同
    // =============================================================
    generate if (!WITH_EP && EXT_EP) begin : g_ext_ep
        ep_softcore #(.FAST_SIM(FAST_SIM), .DEVICE_ID(16'h8010)) u_ep0_t (
            .clk           (clk),
            .rst_n         (rst_n),
            .tx_data       (ep0_tx_data),
            .tx_ki         (ep0_tx_ki),
            .tx_elec_idle  (ep0_tx_ei),
            .tx_compliance (),
            .tx_detect_rx  (),
            .powerdown     (),
            .rx_data       (d0p_tx_data),
            .rx_ki         (d0p_tx_ki),
            .rx_elec_idle  (d0p_tx_ei),
            .link_up       (ep0_t_link),
            .ltssm         (ep0_t_ltssm),
            .tl_active     (ep0_t_act)
        );
        ep_softcore #(.FAST_SIM(FAST_SIM), .DEVICE_ID(16'h8011)) u_ep1_t (
            .clk           (clk),
            .rst_n         (rst_n),
            .tx_data       (ep1_tx_data),
            .tx_ki         (ep1_tx_ki),
            .tx_elec_idle  (ep1_tx_ei),
            .tx_compliance (),
            .tx_detect_rx  (),
            .powerdown     (),
            .rx_data       (d1p_tx_data),
            .rx_ki         (d1p_tx_ki),
            .rx_elec_idle  (d1p_tx_ei),
            .link_up       (ep1_t_link),
            .ltssm         (ep1_t_ltssm),
            .tl_active     (ep1_t_act)
        );
    end endgenerate

    // =============================================================
    // RC 桩 <-> switch 上行 PIPE (双向各 1 拍延迟)
    // =============================================================
    wire [15:0] stub_tx_data;
    wire [1:0]  stub_tx_ki;
    wire        stub_tx_ei;
    wire        stub_pass, stub_cfgrd_sent, stub_dl_active;

    reg [15:0] s2e_data = 16'h0;
    reg [1:0]  s2e_isk  = 2'b00;
    reg        s2e_vld  = 1'b0;
    reg        s2e_ei   = 1'b1;
    always @(posedge clk) begin
        s2e_data <= stub_tx_data;
        s2e_isk  <= stub_tx_ki;
        s2e_vld  <= ~stub_tx_ei;
        s2e_ei   <= stub_tx_ei;
    end
    assign up_rx_data = s2e_data;
    assign up_rx_ki   = s2e_isk;
    assign up_rx_valid= s2e_vld;
    assign up_rx_ei   = s2e_ei;

    reg [15:0] e2s_data = 16'h0;
    reg [1:0]  e2s_isk  = 2'b00;
    reg        e2s_vld  = 1'b0;
    always @(posedge clk) begin
        e2s_data <= up_tx_data;
        e2s_isk  <= up_tx_ki;
        e2s_vld  <= ~up_tx_ei;
    end

    rc_dll_stub #(.SCRAM(1), .VENDOR_ID(16'h10EE), .DEVICE_ID(16'h8010)) u_stub (
        .pipe_clk         (clk),
        .pipe_rst_n       (rst_n),
        .pipe_tx_data     (stub_tx_data),
        .pipe_tx_charisk  (stub_tx_ki),
        .pipe_tx_elec_idle(stub_tx_ei),
        .pipe_tx_compliance(),
        .pipe_tx_detect_rx(),
        .pipe_powerdown   (),
        .pipe_rx_data     (e2s_data),
        .pipe_rx_charisk  (e2s_isk),
        .pipe_rx_valid    (e2s_vld),
        .pipe_rx_elec_idle(up_tx_ei),
        .pipe_rx_status   (3'b011),
        .pipe_phy_status  (1'b1),
        .pipe_rx_polarity (),
        .link_up          (),
        .ltssm_state      (),
        .stub_pass        (stub_pass),
        .stub_cfgrd_sent  (stub_cfgrd_sent),
        .stub_dl_active   (stub_dl_active)
    );

    // =============================================================
    // 监控
    // =============================================================
    reg [5:0] l_up_d = 6'h3F, l_d0_d = 6'h3F, l_d1_d = 6'h3F;
    reg [5:0] l_e0_d = 6'h3F, l_e1_d = 6'h3F;
    always @(posedge clk) begin
        if (lt_up !== l_up_d)  begin $display("[%0t] LT up  = %02h", $time, lt_up);  l_up_d = lt_up;  end
        if (lt_d0 !== l_d0_d)  begin $display("[%0t] LT d0  = %02h", $time, lt_d0);  l_d0_d = lt_d0;  end
        if (lt_d1 !== l_d1_d)  begin $display("[%0t] LT d1  = %02h", $time, lt_d1);  l_d1_d = lt_d1;  end
        if (lt_ep0_c !== l_e0_d) begin if (!SOLO) $display("[%0t] LT ep0 = %02h", $time, lt_ep0_c); l_e0_d = lt_ep0_c; end
        if (lt_ep1_c !== l_e1_d) begin if (!SOLO) $display("[%0t] LT ep1 = %02h", $time, lt_ep1_c); l_e1_d = lt_ep1_c; end
    end

    integer t0;
    localparam integer TMO_LINK = FAST_SIM ? 250_000 : 4_000_000;   // 2ms / 32ms
    localparam integer TMO_E2E  = FAST_SIM ? 500_000 : 2_000_000;   // 4ms / 16ms
    initial begin
        t0 = 0;
        wait (rst_n);
        @(posedge clk);
        // ---- L1: 链路 ----
        if (SOLO) begin
            // 只有交换机: 上行必须 L0; 下行没有对端, 必须保持 Detect (不能"假 link up")
            while (!lk_up && (t0 < TMO_LINK)) begin
                @(posedge clk);
                t0 = t0 + 1;
            end
            if (!lk_up) begin
                $display("[%0t] SW_SOLO_LINK: FAIL (up link timeout, lt=%02h)", $time, lt_up);
                $finish;
            end
            repeat (20_000) @(posedge clk);
            if (lk_d0 || lk_d1) begin
                $display("[%0t] SW_SOLO_LINK: FAIL (down link up without partner: d0=%b d1=%b)",
                         $time, lk_d0, lk_d1);
                $finish;
            end
            $display("[%0t] SW_SOLO_LINK: PASS (up L0 @%0d clk, down stays Detect)", $time, t0);
        end else begin
            while (!(lk_up && lk_d0 && lk_d1 && lk_ep0_c && lk_ep1_c) && (t0 < TMO_LINK)) begin
                @(posedge clk);
                t0 = t0 + 1;
            end
            if (!(lk_up && lk_d0 && lk_d1 && lk_ep0_c && lk_ep1_c)) begin
                $display("[%0t] SW_LINK: FAIL (link timeout: up=%b d0=%b d1=%b ep0=%b ep1=%b lt=%02h/%02h/%02h/%02h/%02h)",
                         $time, lk_up, lk_d0, lk_d1, lk_ep0_c, lk_ep1_c,
                         lt_up, lt_d0, lt_d1, lt_ep0_c, lt_ep1_c);
                $finish;
            end

            $display("[%0t] SW_LINK: PASS (all 5 links L0, %0d clk, mode=%s)", $time, t0,
                     WITH_EP ? "demo" : "iso");
        end
        $display("         up_ur=%0d up_fw=%0d d0_ur=%0d d0_fw=%0d d1_ur=%0d d1_fw=%0d",
                 ur_up, fw_up, ur_d0, fw_d0, ur_d1, fw_d1);

        // ---- L2..L4: 交换机端到端枚举 (RC 桩 +SWITCH 序列) ----
        t0 = 0;
        while (!stub_pass && (t0 < TMO_E2E)) begin
            @(posedge clk);
            t0 = t0 + 1;
        end
        if (stub_pass) begin
            if (!SOLO)
                $display("[%0t] SW_TL_E2E: PASS (EP0/EP1 配置+内存, down0/down1 Type1, 窗口隔离, UR, MSI)", $time);
            else
                $display("[%0t] SW_SOLO_RC: PASS (up Type1 本地应答, 无下行设备)", $time);
        end else begin
            if (!SOLO)
                $display("[%0t] SW_TL_E2E: FAIL ep0=%b ep1=%b d0=%b d1=%b mem0=%b mem1=%b mem1b=%b ur=%b msi=%b step=%0d",
                         $time, u_stub.sw_ep0_ok, u_stub.sw_ep1_ok, u_stub.sw_d0_ok, u_stub.sw_d1_ok,
                         u_stub.sw_mem0_ok, u_stub.sw_mem1_ok, u_stub.sw_mem1b_ok, u_stub.sw_ur_ok,
                         u_stub.sw_msi_ok, u_stub.sw_step);
            else
                $display("[%0t] SW_SOLO_RC: FAIL step=%0d up_ok=%b",
                         $time, u_stub.sw_step, u_stub.sw_up_ok);
        end
        #200_000;
        $finish;
    end

endmodule
