`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// dl_fc.v -- 流控子层 (P3, 可综合, 严格对齐 PCIe 2.0 Spec §2.6 / §3.4.3)
//
// 发送侧:
//   * FC 初始化 (Spec 3.3 两阶段): FI1 轮播 InitFC1-P/NP/Cpl (收齐对端 P/NP/Cpl
//     的 InitFC1 或 InitFC2 且自己三件套发完 -> FI2); FI2 轮播 InitFC2 (收齐对端
//     InitFC2/UpdateFC 且自己 InitFC2 三件套发完 -> dl_active)
//   * UpdateFC 发送 (勘误 E47):
//       1) Spec §3.4.3 Fig 3-13 精确字节布局 (已由真主板 ila10 实测帧 80 0d c0 f4 验证):
//            b0 = Type (InitFC1: 40/50/60, InitFC2: C0/D0/E0, UpdateFC: 80/90/A0)
//            b1 = {2'b00, HdrFC[7:2]}
//            b2 = {HdrFC[1:0], 2'b00, DataFC[11:8]}
//            b3 = DataFC[7:0]
//       2) CREDITS_ALLOCATED 从初始通告值 OUR_HDR_*/OUR_DAT_* 起模递增, 仅在 TL
//          从 8 深入站 FIFO 弹出 TLP 时释放 (rc_rel_*) — 收到即还不算释放, 避免
//          FIFO 溢出丢包而信用已归还。P/NP/Cpl 头信用之和 == 8 (共享 FIFO 深度),
//          Data 信用均为 1 (4DW) 以在链路层强制单 TLP 载荷 <= 4DW。
//       3) DL_Active 后按 Spec §3.4.3 每 ~30us (3750 拍 @125MHz) 周期补发 UpdateFC-P/NP/Cpl
//          信用记账 (RP->US):
//   * 无限信用 (Spec §2.6.1): 仅初始化阶段 (DL_Active 前) InitFC1/InitFC2 通告的
//     HdrFC==0 或 DataFC==0 视为无限信用, 锁存 inf 标志永久放行; DL_Active 后
//     UpdateFC 不置无限标志, 按普通通告值更新限值
//   * 接收侧(RP->US)信用通过 *_hdr_ok 与 *_avail(Data 信用数) 分开给出, 允许
//     无载荷 TLP (ndw=0) 在 Data 信用耗尽时仍可发送 (只需 Header 信用)。
//-----------------------------------------------------------------------------
`include "pcie_ep_params.vh"
module dl_fc #(
    parameter SIM_INF_CPL = 0
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        link_up,
    input  wire        in_recovery,
    // 接收 DLLP (dl_rx, 已过 CRC16)
    input  wire        rx_dllp_vld,
    input  wire [47:0] rx_dllp_data,
    // 接收 TLP 信用释放 (TL 从共享 8 深入站 FIFO 弹出 TLP 时单拍脉冲)
    // 0=P 1=NP 2=Cpl; has_data=TLP Fmt[1]; ndw=载荷 DW 数
    input  wire        rc_rel_vld,
    input  wire [1:0]  rc_rel_ch,
    input  wire        rc_rel_has_data,
    input  wire [5:0]  rc_rel_ndw,
    // 我们的 CplD/Cpl 发送消耗 RP->US 的 Cpl 信用
    input  wire        cpl_drain,
    output wire [11:0] cpl_avail,
    output wire        cpl_hdr_ok,
    // 我们的 posted TLP (MSI MemWr) 发送消耗 RP->US 的 P 信用
    input  wire        drain_post,
    output wire [11:0] p_avail,
    output wire        p_hdr_ok,
    // [v1.1] 我们的 non-posted TLP (MemRd/CfgRd) 发送消耗 NP 信用
    input  wire        drain_np,
    output wire [11:0] np_avail,
    output wire        np_hdr_ok,
    // [v1.1/E68] 本次 drain 对应的数据信用数 = ceil(ndw/4), 0 表示无载荷
    input  wire [3:0]  drain_cred,
    // 发送通道 (dl_top mux)
    output reg         fc_req,
    input  wire        fc_grant,
    input  wire        fc_adv,
    output reg  [7:0]  fc_sym_a,
    output reg         fc_k_a,
    output reg  [7:0]  fc_sym_b,
    output reg         fc_k_b,
    output wire        fc_last,
    output wire        fc_tag,
    // 状态
    output reg         dl_active,
    output wire [2:0]  fc_dbg_state,
    output wire [7:0]  fc_dbg2,
    output reg  [7:0]  fc_txcnt
);
    localparam [9:0]  FC_GAP_CYC  = 10'd30;
    localparam [11:0] UFC_PER_CYC = 12'd3750; // 30us @125MHz (Spec §3.4.3 周期 UpdateFC)

`include "dl_crc.vh"
    // ---- 初始信用通告 (与 TL 共享 8 深入站 FIFO 严格匹配; 头信用和=8) ----
    //   P   : hdr=2 dat=1
    //   NP  : hdr=4 dat=1
    //   Cpl : hdr=2 dat=1
    localparam [7:0]  OUR_HDR_P   = 8'd2;
    localparam [11:0] OUR_DAT_P   = 12'd1;
    localparam [7:0]  OUR_HDR_NP  = 8'd4;
    localparam [11:0] OUR_DAT_NP  = 12'd1;
    localparam [7:0]  OUR_HDR_CPL = 8'd2;
    localparam [11:0] OUR_DAT_CPL = 12'd1;

    // ---- 帧常量 (Spec §3.4.3 Fig 3-13 精确打包 + CRC16 预计算) ----
    //   P  : hdr=2(b1=00,b2[7:6]=10), dat=1(b2[3:0]=0,b3=01)
    //   NP : hdr=4(b1=01,b2[7:6]=00), dat=1(b2[3:0]=0,b3=01)
    //   CPL: hdr=2(b1=00,b2[7:6]=10), dat=1(b2[3:0]=0,b3=01)
    localparam [47:0] FC_INIT1_P   = {8'h9B, 8'h77, 8'h01, 8'h80, 8'h00, 8'h40};
    localparam [47:0] FC_INIT1_NP  = {8'hDF, 8'hB0, 8'h01, 8'h00, 8'h01, 8'h50};
    localparam [47:0] FC_INIT1_CPL = {8'h54, 8'hA1, 8'h01, 8'h80, 8'h00, 8'h60};
    localparam [47:0] FC_INIT2_P   = {8'hE4, 8'h0D, 8'h01, 8'h80, 8'h00, 8'hC0};
    localparam [47:0] FC_INIT2_NP  = {8'hA0, 8'hCA, 8'h01, 8'h00, 8'h01, 8'hD0};
    localparam [47:0] FC_INIT2_CPL = {8'h2B, 8'hDB, 8'h01, 8'h80, 8'h00, 8'hE0};

    // ---- FC 初始化 FSM ----
    reg        phase2;
    reg [1:0]  seq;
    reg [9:0]  gap_cnt;
    reg [11:0] ufc_timer;
    reg [2:0]  peer_fc1_bm;
    reg        own_cpl_done;
    reg        own2_cpl_done;
    reg        peer_fc2_seen;            // 收齐对端 InitFC2/UpdateFC 的握手记忆
    reg [47:0] tx_frame;
    reg        fc_is_init;
    reg [1:0]  fbeat;

    // ---- 信用: RP->US (E42/E53: 仅 InitFC 阶段 0=无限信用; 有限信用按 Spec §2.6.1 模减记账) ----
    reg [7:0]  cpl_lim_h, cpl_con_h;
    reg [11:0] cpl_lim_d, cpl_con_d;
    reg        cpl_inf_h, cpl_inf_d;
    reg [7:0]  p_lim_h,   p_con_h;
    reg [11:0] p_lim_d,   p_con_d;
    reg        p_inf_h,   p_inf_d;
    reg [7:0]  np_lim_h,  np_con_h;      // [v1.1] NP 发送信用
    reg [11:0] np_lim_d,  np_con_d;
    reg        np_inf_h,  np_inf_d;
    wire [7:0]  cpl_diff_h = cpl_lim_h - cpl_con_h;
    wire [11:0] cpl_diff_d = cpl_lim_d - cpl_con_d;
    wire [7:0]  p_diff_h   = p_lim_h   - p_con_h;
    wire [11:0] p_diff_d   = p_lim_d   - p_con_d;
    wire [7:0]  np_diff_h  = np_lim_h  - np_con_h;
    wire [11:0] np_diff_d  = np_lim_d  - np_con_d;
    wire        cpl_ok_h   = cpl_inf_h || (!cpl_diff_h[7]  && (cpl_diff_h != 8'd0));
    wire        p_ok_h     = p_inf_h   || (!p_diff_h[7]    && (p_diff_h   != 8'd0));
    wire        np_ok_h    = np_inf_h  || (!np_diff_h[7]   && (np_diff_h  != 8'd0));
    // Data 信用: 0 表示不可用; FFF 表示无限; 高位为 1 (>2047) 视为非法/不可用
    wire [11:0] cpl_dat_av = cpl_inf_d ? 12'hFFF :
                             ((!cpl_diff_d[11]) ? cpl_diff_d : 12'd0);
    wire [11:0] p_dat_av   = p_inf_d   ? 12'hFFF :
                             ((!p_diff_d[11])   ? p_diff_d   : 12'd0);
    wire [11:0] np_dat_av  = np_inf_d  ? 12'hFFF :
                             ((!np_diff_d[11])  ? np_diff_d  : 12'd0);
    assign cpl_hdr_ok = SIM_INF_CPL ? 1'b1 : cpl_ok_h;
    assign p_hdr_ok   = p_ok_h;
    assign np_hdr_ok  = np_ok_h;
    assign cpl_avail  = SIM_INF_CPL ? 12'hFFF : cpl_dat_av;
    assign p_avail    = p_dat_av;
    assign np_avail   = np_dat_av;

    // ---- 信用: US->RP (E47: CREDITS_ALLOCATED 从初始通告值起模递增) ----
    reg [7:0]  alloc_p_h, alloc_n_h, alloc_c_h;
    reg [11:0] alloc_p_d, alloc_n_d, alloc_c_d;
    reg [2:0]  ufc_pend;
    reg [1:0]  ufc_rr;                   // UpdateFC 通道轮询指针
    reg [7:0]  u_hdr_alloc;              // 正在发送的 UpdateFC 帧内信用快照
    reg [11:0] u_dat_alloc;
    reg [1:0]  u_ch;                     // 正在发送/已完成 UpdateFC 的通道

    // 对端 InitFC/UpdateFC 解析 (Spec §3.4.3 Fig 3-13 精确位域)
    // rx_dllp_data = {crc_hi[47:40], crc_lo[39:32], b3[31:24], b2[23:16], b1[15:8], b0[7:0]}
    wire [7:0]  ptype     = rx_dllp_data[7:0];
    wire        p_is_ifc1 = (ptype[7:6] == 2'b01) && (ptype[2:0] == 3'b000);
    wire        p_is_ifc2 = (ptype[7:6] == 2'b11) && (ptype[2:0] == 3'b000);
    wire        p_is_ufc  = (ptype[7:6] == 2'b10) && (ptype[2:0] == 3'b000);
    wire [1:0]  p_ch      = ptype[5:4];
    wire [2:0]  p_bm      = 3'b001 << p_ch;
    wire [7:0]  p_hdr8    = {rx_dllp_data[13:8], rx_dllp_data[23:22]}; // {b1[5:0], b2[7:6]}
    wire [11:0] p_dat     = {rx_dllp_data[19:16], rx_dllp_data[31:24]};// {b2[3:0], b3[7:0]}

    // UpdateFC 通道仲裁 (round-robin, 避免持续流量饿死低优先级通道)
    wire        want_init = !dl_active;
    wire        want_ufc  = dl_active && (ufc_pend != 3'd0);
    wire [1:0]  ufc_pick  = (ufc_rr == 2'd0) ? (ufc_pend[0] ? 2'd0 : (ufc_pend[1] ? 2'd1 : 2'd2)) :
                            (ufc_rr == 2'd1) ? (ufc_pend[1] ? 2'd1 : (ufc_pend[2] ? 2'd2 : 2'd0)) :
                                               (ufc_pend[2] ? 2'd2 : (ufc_pend[0] ? 2'd0 : 2'd1));
    wire [7:0]  pick_hdr_alloc = (ufc_pick == 2'd0) ? alloc_p_h :
                                 (ufc_pick == 2'd1) ? alloc_n_h : alloc_c_h;
    wire [11:0] pick_dat_alloc = (ufc_pick == 2'd0) ? alloc_p_d :
                                 (ufc_pick == 2'd1) ? alloc_n_d : alloc_c_d;

    // UpdateFC 帧组装 (Spec §3.4.3 Fig 3-13 精确打包)
    wire [7:0]  u_type  = {2'b10, ufc_pick, 4'b0000};
    wire [7:0]  u_b1    = {2'b00, pick_hdr_alloc[7:2]};
    wire [7:0]  u_b2    = {pick_hdr_alloc[1:0], 2'b00, pick_dat_alloc[11:8]};
    wire [7:0]  u_b3    = pick_dat_alloc[7:0];
    wire [47:0] ufc_frame = {crc16_dllp({u_b3, u_b2, u_b1, u_type}),
                             u_b3, u_b2, u_b1, u_type};

    // InitFC 帧选择
    wire [47:0] init_frame =
        (seq == 2'd0) ? (phase2 ? FC_INIT2_P   : FC_INIT1_P) :
        (seq == 2'd1) ? (phase2 ? FC_INIT2_NP  : FC_INIT1_NP) :
                        (phase2 ? FC_INIT2_CPL : FC_INIT1_CPL);

    // ---- TL 信用释放事件 ----
    wire [6:0]  rel_ndw_p3 = {1'b0, rc_rel_ndw} + 7'd3;
    wire [5:0]  rel_cred   = rc_rel_has_data ? rel_ndw_p3[6:2] : 6'd0;
    wire        rel_p      = rc_rel_vld && (rc_rel_ch == 2'd0);
    wire        rel_np     = rc_rel_vld && (rc_rel_ch == 2'd1);
    wire        rel_cpl    = rc_rel_vld && (rc_rel_ch == 2'd2);
    wire [2:0]  rel_set    = rel_p ? 3'b001 : (rel_np ? 3'b010 : (rel_cpl ? 3'b100 : 3'b000));

    // ---- UpdateFC 完成清理 (保留发送期间/同拍新产生的 pending) ----
    wire        ufc_done   = fc_req && fc_grant && fc_adv &&
                             (fbeat == 2'd3) && !fc_is_init;
    wire [7:0]  cur_u_h    = (u_ch == 2'd0) ? alloc_p_h :
                             (u_ch == 2'd1) ? alloc_n_h : alloc_c_h;
    wire [11:0] cur_u_d    = (u_ch == 2'd0) ? alloc_p_d :
                             (u_ch == 2'd1) ? alloc_n_d : alloc_c_d;
    wire        rel_same_u = ((u_ch == 2'd0) && rel_p) ||
                             ((u_ch == 2'd1) && rel_np) ||
                             ((u_ch == 2'd2) && rel_cpl);
    wire        ufc_stale  = rel_same_u || (u_hdr_alloc != cur_u_h) ||
                             (u_dat_alloc != cur_u_d);
    wire [2:0]  ufc_clr    = (ufc_done && !ufc_stale) ? (3'b001 << u_ch) : 3'b000;
    wire        ufc_periodic = dl_active && (ufc_timer >= UFC_PER_CYC);
    wire [2:0]  ufc_pend_nxt = (ufc_pend & ~ufc_clr) | rel_set |
                               (ufc_periodic ? 3'b111 : 3'b000);

    wire phase2_go = !phase2 && (peer_fc1_bm == 3'b111) && own_cpl_done;

    wire [1:0] fbeat_eff = fc_adv ? (fbeat + 2'd1) : fbeat;
    always @(*) begin
        case (fbeat_eff)
            2'd0: begin
                fc_sym_a = 8'h5C;         fc_k_a = 1'b1;
                fc_sym_b = tx_frame[7:0]; fc_k_b = 1'b0;
            end
            2'd1: begin
                fc_sym_a = tx_frame[15:8];  fc_k_a = 1'b0;
                fc_sym_b = tx_frame[23:16]; fc_k_b = 1'b0;
            end
            2'd2: begin
                fc_sym_a = tx_frame[31:24]; fc_k_a = 1'b0;
                fc_sym_b = tx_frame[39:32]; fc_k_b = 1'b0;
            end
            default: begin
                fc_sym_a = tx_frame[47:40]; fc_k_a = 1'b0;
                fc_sym_b = 8'hFD;           fc_k_b = 1'b1;
            end
        endcase
    end

    assign fc_last      = (fbeat == 2'd3);
    assign fc_tag       = fbeat[0];
    assign fc_dbg_state = {fc_req, phase2, seq};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            phase2 <= 1'b0; seq <= 2'd0; gap_cnt <= 10'd0; ufc_timer <= 12'd0;
            peer_fc1_bm <= 3'b000; own_cpl_done <= 1'b0; own2_cpl_done <= 1'b0;
            peer_fc2_seen <= 1'b0;
            dl_active <= 1'b0;
            cpl_lim_h <= 8'd0;  cpl_con_h <= 8'd0;
            cpl_lim_d <= 12'd0; cpl_con_d <= 12'd0;
            cpl_inf_h <= 1'b0;  cpl_inf_d <= 1'b0;
            p_lim_h   <= 8'd0;  p_con_h   <= 8'd0;
            p_lim_d   <= 12'd0; p_con_d   <= 12'd0;
            p_inf_h   <= 1'b0;  p_inf_d   <= 1'b0;
            np_lim_h  <= 8'd0;  np_con_h  <= 8'd0;
            np_lim_d  <= 12'd0; np_con_d  <= 12'd0;
            np_inf_h  <= 1'b0;  np_inf_d  <= 1'b0;
            alloc_p_h <= OUR_HDR_P;   alloc_p_d <= OUR_DAT_P;
            alloc_n_h <= OUR_HDR_NP;  alloc_n_d <= OUR_DAT_NP;
            alloc_c_h <= OUR_HDR_CPL; alloc_c_d <= OUR_DAT_CPL;
            ufc_pend <= 3'd0; ufc_rr <= 2'd0; u_ch <= 2'd0;
            fc_req <= 1'b0; fbeat <= 2'd0;
            tx_frame <= FC_INIT1_P; fc_is_init <= 1'b1;
            u_hdr_alloc <= OUR_HDR_P; u_dat_alloc <= OUR_DAT_P;
            fc_txcnt <= 8'd0;
        end else begin
            if (!link_up) begin
                phase2 <= 1'b0; seq <= 2'd0; gap_cnt <= 10'd0; ufc_timer <= 12'd0;
                peer_fc1_bm <= 3'b000; own_cpl_done <= 1'b0; own2_cpl_done <= 1'b0;
                peer_fc2_seen <= 1'b0;
                dl_active <= 1'b0;
                cpl_lim_h <= 8'd0;  cpl_con_h <= 8'd0;
                cpl_lim_d <= 12'd0; cpl_con_d <= 12'd0;
                cpl_inf_h <= 1'b0;  cpl_inf_d <= 1'b0;
                p_lim_h   <= 8'd0;  p_con_h   <= 8'd0;
                p_lim_d   <= 12'd0; p_con_d   <= 12'd0;
                p_inf_h   <= 1'b0;  p_inf_d   <= 1'b0;
                np_lim_h  <= 8'd0;  np_con_h  <= 8'd0;
                np_lim_d  <= 12'd0; np_con_d  <= 12'd0;
                np_inf_h  <= 1'b0;  np_inf_d  <= 1'b0;
                alloc_p_h <= OUR_HDR_P;   alloc_p_d <= OUR_DAT_P;
                alloc_n_h <= OUR_HDR_NP;  alloc_n_d <= OUR_DAT_NP;
                alloc_c_h <= OUR_HDR_CPL; alloc_c_d <= OUR_DAT_CPL;
                ufc_pend <= 3'd0; ufc_rr <= 2'd0; u_ch <= 2'd0;
                fc_req <= 1'b0; fbeat <= 2'd0;
                tx_frame <= FC_INIT1_P; fc_is_init <= 1'b1;
                u_hdr_alloc <= OUR_HDR_P; u_dat_alloc <= OUR_DAT_P;
            end else if (in_recovery) begin
                // E37: Recovery 暂停发帧, 保留 dl_active/信用/FI 进度; 仍接收 TL 释放
                fc_req <= 1'b0; fbeat <= 2'd0; gap_cnt <= 10'd0;
                // 加载时已消耗的发送信用必须继续记账: 若 load 的 drain 脉冲恰好
                // 落在进入 Recovery 的同一拍, 漏记会让可用信用虚高 1, 恢复后可能
                // 超过对端通告值 (协议违规)。
                if (cpl_drain) begin
                    if (!cpl_inf_h) cpl_con_h <= cpl_con_h + 8'd1;
                    if (!cpl_inf_d) cpl_con_d <= cpl_con_d + {8'd0, drain_cred};
                end
                if (drain_post) begin
                    if (!p_inf_h) p_con_h <= p_con_h + 8'd1;
                    if (!p_inf_d) p_con_d <= p_con_d + {8'd0, drain_cred};
                end
                if (drain_np) begin
                    if (!np_inf_h) np_con_h <= np_con_h + 8'd1;
                    if (!np_inf_d) np_con_d <= np_con_d + {8'd0, drain_cred};
                end
                if (rel_p) begin
                    alloc_p_h <= alloc_p_h + 8'd1;
                    if (rc_rel_has_data) alloc_p_d <= alloc_p_d + {6'd0, rel_cred};
                end
                if (rel_np) begin
                    alloc_n_h <= alloc_n_h + 8'd1;
                    if (rc_rel_has_data) alloc_n_d <= alloc_n_d + {6'd0, rel_cred};
                end
                if (rel_cpl) begin
                    alloc_c_h <= alloc_c_h + 8'd1;
                    if (rc_rel_has_data) alloc_c_d <= alloc_c_d + {6'd0, rel_cred};
                end
                ufc_pend <= ufc_pend | rel_set;
            end else begin
                // ---- 接收 DLLP 事件 ----
                if (rx_dllp_vld) begin
                    if ((p_is_ifc1 || p_is_ifc2) && !phase2)
                        peer_fc1_bm <= peer_fc1_bm | p_bm;
                    if (p_is_ifc2 || p_is_ufc)
                        peer_fc2_seen <= 1'b1;
                    if (p_is_ifc1 || p_is_ifc2 || p_is_ufc) begin
                        if (p_ch == 2'd2) begin
                            if (!dl_active && (p_is_ifc1 || p_is_ifc2) && p_hdr8 == 8'd0)
                                cpl_inf_h <= 1'b1;
                            else if (!cpl_inf_h)
                                cpl_lim_h <= p_hdr8;
                            if (!dl_active && (p_is_ifc1 || p_is_ifc2) && p_dat == 12'd0)
                                cpl_inf_d <= 1'b1;
                            else if (!cpl_inf_d)
                                cpl_lim_d <= p_dat;
                        end else if (p_ch == 2'd1) begin
                            // [v1.1] NP 信用 (对端 InitFC1/2-NP 通告)
                            if (!dl_active && (p_is_ifc1 || p_is_ifc2) && p_hdr8 == 8'd0)
                                np_inf_h <= 1'b1;
                            else if (!np_inf_h)
                                np_lim_h <= p_hdr8;
                            if (!dl_active && (p_is_ifc1 || p_is_ifc2) && p_dat == 12'd0)
                                np_inf_d <= 1'b1;
                            else if (!np_inf_d)
                                np_lim_d <= p_dat;
                        end else if (p_ch == 2'd0) begin
                            if (!dl_active && (p_is_ifc1 || p_is_ifc2) && p_hdr8 == 8'd0)
                                p_inf_h <= 1'b1;
                            else if (!p_inf_h)
                                p_lim_h <= p_hdr8;
                            if (!dl_active && (p_is_ifc1 || p_is_ifc2) && p_dat == 12'd0)
                                p_inf_d <= 1'b1;
                            else if (!p_inf_d)
                                p_lim_d <= p_dat;
                        end
                    end
                end

                // ---- 初始信用消耗 (E53: 模递增 CREDITS_CONSUMED; inf 模式不计) ----
                // [v1.1/E68] 数据信用按 ceil(ndw/4) 消耗, ndw=0 不消耗;
                //            否则 header-only TLP 会把对端 Data 信用漏光 -> 永久阻塞
                if (cpl_drain) begin
                    if (!cpl_inf_h) cpl_con_h <= cpl_con_h + 8'd1;
                    if (!cpl_inf_d) cpl_con_d <= cpl_con_d + {8'd0, drain_cred};
                end
                if (drain_post) begin
                    if (!p_inf_h) p_con_h <= p_con_h + 8'd1;
                    if (!p_inf_d) p_con_d <= p_con_d + {8'd0, drain_cred};
                end
                if (drain_np) begin
                    if (!np_inf_h) np_con_h <= np_con_h + 8'd1;
                    if (!np_inf_d) np_con_d <= np_con_d + {8'd0, drain_cred};
                end

                // ---- TL 弹出 TLP 时释放 US->RP 信用 (累计 CREDITS_ALLOCATED) ----
                if (rel_p) begin
                    alloc_p_h <= alloc_p_h + 8'd1;
                    if (rc_rel_has_data) alloc_p_d <= alloc_p_d + {6'd0, rel_cred};
                end
                if (rel_np) begin
                    alloc_n_h <= alloc_n_h + 8'd1;
                    if (rc_rel_has_data) alloc_n_d <= alloc_n_d + {6'd0, rel_cred};
                end
                if (rel_cpl) begin
                    alloc_c_h <= alloc_c_h + 8'd1;
                    if (rc_rel_has_data) alloc_c_d <= alloc_c_d + {6'd0, rel_cred};
                end

                // ---- UpdateFC pending 更新 + 周期刷新 (Spec §3.4.3: 独立每 ~30us) ----
                ufc_pend <= ufc_pend_nxt;
                if (dl_active) begin
                    if (ufc_timer >= UFC_PER_CYC) ufc_timer <= 12'd0;
                    else                           ufc_timer <= ufc_timer + 12'd1;
                end else begin
                    ufc_timer <= 12'd0;
                end

                // ---- DL_Active: 自己 InitFC2 三件套发完且收到对端 InitFC2/UpdateFC ----
                if (phase2 && own2_cpl_done && peer_fc2_seen)
                    dl_active <= 1'b1;

                // ---- 帧发送状态机 ----
                if (!fc_req) begin
                    if (want_init) begin
                        if (phase2_go) begin
                            phase2  <= 1'b1;
                            seq     <= 2'd0;
                            gap_cnt <= 10'd0;
                        end else if (gap_cnt >= FC_GAP_CYC) begin
                            fc_req     <= 1'b1;
                            fc_is_init <= 1'b1;
                            tx_frame   <= init_frame;
                            fbeat      <= 2'd0;
                            gap_cnt    <= 10'd0;
                        end else begin
                            gap_cnt <= gap_cnt + 10'd1;
                        end
                    end else if (want_ufc) begin
                        if (gap_cnt >= FC_GAP_CYC) begin
                            fc_req      <= 1'b1;
                            fc_is_init  <= 1'b0;
                            tx_frame    <= ufc_frame;
                            u_hdr_alloc <= pick_hdr_alloc;
                            u_dat_alloc <= pick_dat_alloc;
                            u_ch        <= ufc_pick;
                            ufc_rr      <= (ufc_pick == 2'd2) ? 2'd0 : (ufc_pick + 2'd1);
                            fbeat       <= 2'd0;
                            gap_cnt     <= 10'd0;
                        end else begin
                            gap_cnt <= gap_cnt + 10'd1;
                        end
                    end
                end else if (fc_grant && fc_adv) begin
                    if (fbeat == 2'd3) begin
                        if (fc_txcnt != 8'hFF) fc_txcnt <= fc_txcnt + 8'd1;
                        fc_req  <= 1'b0;
                        gap_cnt <= 10'd0;
                        if (fc_is_init) begin
                            if (seq == 2'd2) begin
                                seq <= 2'd0;
                                if (!phase2) own_cpl_done  <= 1'b1;
                                else         own2_cpl_done <= 1'b1;
                            end else begin
                                seq <= seq + 2'd1;
                            end
                        end
                    end else begin
                        fbeat <= fbeat + 2'd1;
                    end
                end
            end
        end
    end

    assign fc_dbg2 = {phase2, peer_fc1_bm, own_cpl_done, own2_cpl_done,
                      peer_fc2_seen, (ufc_pend != 3'd0)};

endmodule
