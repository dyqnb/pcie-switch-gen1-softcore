`timescale 1ns/1ps

//-----------------------------------------------------------------------------
// frame_enc.v -- 发送组帧引擎 (可综合)
//
// 职责:
//   1. 按 ltssm 给出的发送模式产生符号流 (TS / 逻辑空闲 / 电气空闲)
//   2. SKP 有序集调度: 非 SKP 符号计数 >= 1350 时, 在 TS 边界或空闲中
//      插入 COM+SKP+SKP+SKP (Spec 4.2.7: 间隔 1180~1538 符号; EI 期间不计时)
//   3. 扰码 (Spec 4.2.3 / Appendix C): COM 复位 LFSR, SKP 不推进,
//      K 码与 TS 符号推进不异或, 数据异或+推进
//
// 模式 (mode, 由 ltssm 驱动):
//   M_EI        电气空闲 (Detect.Quiet/Active)
//   M_TS1_PAD   TS1(Link=PAD, Lane=PAD)   -- Polling.Active / Cfg.LW.Start
//   M_TS2_PAD   TS2(Link=PAD, Lane=PAD)   -- Polling.Config
//   M_TS1_LP    TS1(Link, Lane=PAD)       -- Cfg.Linkwidth.Accept
//   M_TS1_L0    TS1(Link, Lane=0)         -- Cfg.Lanenum.Wait/Accept
//   M_TS2_L0    TS2(Link, Lane=0)         -- Cfg.Complete
//   M_IDLE      逻辑空闲 (扰码 00h) + SKP -- L0
//
// ts_sent: 每完成一个 TS 序列脉冲一次, 供 ltssm 统计 "已发送 TS 数"
//-----------------------------------------------------------------------------
`include "pcie_ep_params.vh"
module frame_enc #(
    // 1: fabric 扰码 (真实 GT 若关闭硬件扰码); 0: 发送原始数据
    // (RP ext-pipe 模型 RX 无解扰器 -- PIPE 仿真必须用 0, 真实 GTP PCIe 模式
    //  硬件扰码时也应为 0, 扰码由 GT 完成; 本参数仅保留 fabric 扰码的实现)
    parameter TX_SCRAM = 1
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        enc_rst,          // 模式切换时清序号状态 (ltssm 驱动)
    input  wire [3:0]  mode,
    input  wire [7:0]  ts_link,
    input  wire [7:0]  ts_nfts,
    output reg  [15:0] tx_data,
    output reg  [1:0]  tx_charisk,
    output reg         tx_elec_idle,
    output reg         tx_compliance,
    output reg         ts_sent,
    output wire        enc_idle_out,    // 当前拍输出 M_IDLE_TRN 逻辑空闲 (非 SKP/非尾拍 TS)
    output wire [13:0] skp_cnt_dbg,
    // DLL 帧通道: DLL 提供双符号流 (DLLP 4 拍 / TLP N 拍),
    // frame_enc 每消费一拍脉冲 dl_adv, DLL 以 dl_vld 撤销表示帧结束
    input  wire        dl_vld,
    input  wire        dl_tag,          // 节拍奇偶 (握手: 变化才消费)
    input  wire [7:0]  dl_sym_a,
    input  wire        dl_k_a,
    input  wire [7:0]  dl_sym_b,
    input  wire        dl_k_b,
    output reg         dl_adv
);

    localparam [3:0] M_EI=4'd0, M_TS1_PAD=4'd1, M_TS2_PAD=4'd2, M_TS1_LP=4'd3,
                     M_TS1_L0=4'd4, M_TS2_L0=4'd5, M_IDLE=4'd6, M_IDLE_TRN=4'd7;

    reg  [15:0] lfsr;
    reg  [3:0]  mode_act;      // 正在发送的模式 (TS 边界外锁定, 绝不截断 TS 有序集)
    reg  [4:0]  ts_idx;        // 当前 TS 内符号序号 (偶数, 0..14)
    reg         skp_phase;     // 正在发送 SKP 有序集 (2 拍 4 符号)
    reg  [1:0]  skp_idx;
    reg  [13:0] skp_cnt;       // 非 SKP 符号计数

    assign skp_cnt_dbg = skp_cnt;

    // ---- TS 边界保护 (E36): 正在发 TS 中途不切换模式, 完整发完 16 符号后再切 ----
    wire        is_ts_act = (mode_act >= M_TS1_PAD) && (mode_act <= M_TS2_L0);
    wire [3:0]  cur_mode  = (is_ts_act && (ts_idx != 5'd0) && (mode != M_EI)) ? mode_act : mode;
    wire        is_ts_cur = (cur_mode >= M_TS1_PAD) && (cur_mode <= M_TS2_L0);
    assign      enc_idle_out = (cur_mode == M_IDLE_TRN) && !skp_phase;

    // ---- TS 场选择 (用 cur_mode 保证尾拍完整) ----
    wire       ts1_sel = (cur_mode == M_TS1_PAD) || (cur_mode == M_TS1_LP) || (cur_mode == M_TS1_L0);
    wire [7:0] f_link  = (cur_mode == M_TS1_PAD || cur_mode == M_TS2_PAD) ? `PCIE_PAD : ts_link;
    wire [7:0] f_lane  = (cur_mode == M_TS1_PAD || cur_mode == M_TS2_PAD ||
                         cur_mode == M_TS1_LP)               ? `PCIE_PAD : 8'h00;

    // ---- PCIe 8 步并行 LFSR 推进函数 (Spec Appendix C) ----
    function [15:0] lfsr_adv8;
        input [15:0] s;
        begin
            lfsr_adv8 = {
                s[7], s[6], s[5],
                s[4] ^ s[15],
                s[3] ^ s[15] ^ s[14],
                s[2] ^ s[15] ^ s[14] ^ s[13],
                s[1] ^ s[14] ^ s[13] ^ s[12],
                s[0] ^ s[13] ^ s[12] ^ s[11],
                s[15] ^ s[12] ^ s[11] ^ s[10],
                s[14] ^ s[11] ^ s[10] ^ s[9],
                s[13] ^ s[10] ^ s[9] ^ s[8],
                s[12] ^ s[9] ^ s[8],
                s[11] ^ s[8],
                s[10], s[9], s[8]
            };
        end
    endfunction

    wire       tsg_k,  tsg_noscr;
    wire [7:0] tsg_sym;
    ts_gen u_tsg (
        .ts1_sel (ts1_sel), .idx (ts_idx),
        .link (f_link), .lane (f_lane), .nfts (ts_nfts),
        .sym (tsg_sym), .k (tsg_k), .noscr (tsg_noscr)
    );

    wire       tsg2_k,  tsg2_noscr;
    wire [7:0] tsg2_sym;
    ts_gen u_tsg2 (
        .ts1_sel (ts1_sel), .idx (ts_idx + 4'd1),
        .link (f_link), .lane (f_lane), .nfts (ts_nfts),
        .sym (tsg2_sym), .k (tsg2_k), .noscr (tsg2_noscr)
    );

    // ---- 发送引擎 (候选计算 + 顺序扰码, 时序块内 blocking 求值) ----
    // 符号动作语义: scr=异或掩码; adv=推进 LFSR; rst=复位 LFSR (优先级最高)
    reg  [15:0] lfsr_c;
    reg  [7:0]  a_val, b_val;
    reg         a_k,  b_k;
    reg         a_scr, b_scr, a_adv, b_adv, a_rst, b_rst;
    reg  [7:0]  o_a, o_b;
    reg         k_a, k_b;
    reg  [7:0]  mask_a, mask_b;
    reg         last_tag;              // 上次消费节拍的 tag (复位 1, 首拍 tag=0)

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lfsr <= 16'hFFFF; mode_act <= M_EI; ts_idx <= 5'd0; skp_cnt <= 14'd0;
            skp_phase <= 1'b0; skp_idx <= 2'd0;
            tx_data <= 16'h0000; tx_charisk <= 2'b00;
            tx_elec_idle <= 1'b1; tx_compliance <= 1'b0;
            ts_sent <= 1'b0; dl_adv <= 1'b0; last_tag <= 1'b1;
        end else begin
            ts_sent  <= 1'b0;
            dl_adv   <= 1'b0;
            mode_act <= cur_mode;

            if (cur_mode == M_EI) begin
                ts_idx <= 5'd0; skp_phase <= 1'b0; skp_idx <= 2'd0;
                // 注意: LFSR 不在此复位 -- 自同步扰码相位必须跨状态连续,
                // 复位只由链路上的 COM 符号承担 (Spec 4.2.3)
                skp_cnt <= 14'd0;
            end else if (skp_phase) begin
                skp_idx <= skp_idx + 2'd1;
                if (skp_idx == 2'd1) skp_phase <= 1'b0;
            end else if (skp_cnt >= 14'd1350 &&
                         ((is_ts_cur && ts_idx == 5'd0) ||
                          (cur_mode == M_IDLE && !dl_vld) ||
                          (cur_mode == M_IDLE_TRN))) begin
                skp_phase <= 1'b1;
                skp_idx   <= 2'd0;
                skp_cnt   <= 14'd0;
            end else begin
                if (is_ts_cur) begin
                    ts_idx <= (ts_idx >= 5'd14) ? 5'd0 : (ts_idx + 5'd2);
                    if (ts_idx >= 5'd14 && cur_mode == mode) ts_sent <= 1'b1;
                end else begin
                    ts_idx <= 5'd0;
                end
                skp_cnt <= skp_cnt + 14'd2;
            end

            // ---- 符号候选 (blocking) ----
            a_val = 8'h00; a_k = 1'b0; a_scr = 1'b1; a_adv = 1'b1; a_rst = 1'b0;
            b_val = 8'h00; b_k = 1'b0; b_scr = 1'b1; b_adv = 1'b1; b_rst = 1'b0;
            if (skp_phase) begin
                case (skp_idx)
                    2'd0: begin
                        a_val = `PCIE_COM; a_k = 1'b1; a_scr = 1'b0; a_adv = 1'b0; a_rst = 1'b1;
                        b_val = `PCIE_SKP; b_k = 1'b1; b_scr = 1'b0; b_adv = 1'b0;
                    end
                    default: begin
                        a_val = `PCIE_SKP; a_k = 1'b1; a_scr = 1'b0; a_adv = 1'b0;
                        b_val = `PCIE_SKP; b_k = 1'b1; b_scr = 1'b0; b_adv = 1'b0;
                    end
                endcase
            end else if (is_ts_cur) begin
                a_val = tsg_sym; a_k = tsg_k;
                a_scr = 1'b0; a_adv = 1'b1; a_rst = tsg_k & (tsg_sym == `PCIE_COM);
                b_val = tsg2_sym; b_k = tsg2_k;
                b_scr = 1'b0; b_adv = 1'b1; b_rst = tsg2_k & (tsg2_sym == `PCIE_COM);
            end else if (cur_mode == M_IDLE && dl_vld) begin
                // DLL 帧 (DLLP/TLP): K 码不异或, 全部推进 LFSR (Spec 4.2.3)
                a_val = dl_sym_a; a_k = dl_k_a;
                a_scr = !dl_k_a; a_adv = 1'b1;
                b_val = dl_sym_b; b_k = dl_k_b;
                b_scr = !dl_k_b; b_adv = 1'b1;
            end
            // cur_mode==M_IDLE / M_IDLE_TRN: 保持默认 (扰码 00h)

            // ---- 顺序扰码: 符号 A ----
            mask_a = {lfsr[8], lfsr[9], lfsr[10], lfsr[11], lfsr[12], lfsr[13], lfsr[14], lfsr[15]};
            o_a = (a_scr && TX_SCRAM) ? (a_val ^ mask_a) : a_val;
            k_a = a_k;
            lfsr_c = a_rst ? 16'hFFFF : (a_adv ? lfsr_adv8(lfsr) : lfsr);
            // ---- 顺序扰码: 符号 B (勘误 E35-真: 必须基于符号 A 处理后的 lfsr_c,
            //      不可基于旧 lfsr; 否则 ts_idx==0 时 COM 复位被 next_b 覆盖,
            //      导致离开 Complete 后 5.4us 内 TX 扰码器与主机完全失步) ----
            mask_b = {lfsr_c[8], lfsr_c[9], lfsr_c[10], lfsr_c[11], lfsr_c[12], lfsr_c[13], lfsr_c[14], lfsr_c[15]};
            o_b = (b_scr && TX_SCRAM) ? (b_val ^ mask_b) : b_val;
            k_b = b_k;
            lfsr_c = b_rst ? 16'hFFFF : (b_adv ? lfsr_adv8(lfsr_c) : lfsr_c);

            // ---- DLL 帧消费脉冲 (仅 M_IDLE 允许, M_IDLE_TRN 禁止) ----
            if (cur_mode == M_IDLE && dl_vld && !skp_phase) begin
                dl_adv <= 1'b1;
            end

            // ---- 输出 ----
            lfsr <= lfsr_c;
            if (cur_mode == M_EI) begin
                tx_data      <= 16'h0000;
                tx_charisk   <= 2'b00;
                tx_elec_idle <= 1'b1;
            end else begin
                tx_data      <= {o_b, o_a};
                tx_charisk   <= {k_b, k_a};
                tx_elec_idle <= 1'b0;
            end
            tx_compliance <= 1'b0;
        end
    end


endmodule
