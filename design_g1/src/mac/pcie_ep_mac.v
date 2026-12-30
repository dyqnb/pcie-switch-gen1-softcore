`timescale 1ns/1ps

//-----------------------------------------------------------------------------
// pcie_ep_mac.v -- PCIe 软核 MAC 顶层 (P3 范围: LTSSM + PHY 层 + DLL)
//
// 层次: ltssm + frame_enc + frame_dec + ts_chk + dl (dl_fc/dl_rx/dl_tx/dl_top)
// PIPE 仿真 TB 对接; DLL 信用/ACK/重放见 dl_* 模块头注释。
// TL (P4) 通过 dl_rx 递交接口与 dl_tx 加载接口接入。
//-----------------------------------------------------------------------------
`include "pcie_ep_params.vh"
module pcie_ep_mac #(
    parameter SCRAM_EN = 1,            // 1: 扰码 (对 Xilinx RP); 0: 直通 (行为桩)
    // FAST_SIM: 1=仿真加速 (LTSSM 超时 /2000, 仅仿真 TB 用)
    //           0=真实超时 (12ms/24ms/48ms), 综合/上板必须为 0
    //   P5 勘误 E19: 此前硬编码 1 被打包进硬件, 所有 LTSSM 超时短 2000 倍
    parameter FAST_SIM = 0,
    // [switch] DOWNSTREAM=1: 以"下行端口"角色训练 (交换机 down port 侧)
    parameter DOWNSTREAM = 0,
    parameter [7:0] LINK_NUM = 8'h10
) (
    input  wire        pipe_clk,
    input  wire        pipe_rst_n,

    // PIPE TX (MAC -> PHY)
    output wire [15:0] pipe_tx_data,
    output wire [1:0]  pipe_tx_charisk,
    output wire        pipe_tx_elec_idle,
    output wire        pipe_tx_compliance,
    output wire        pipe_tx_detect_rx,
    output wire [1:0]  pipe_powerdown,

    // PIPE RX (PHY -> MAC)
    input  wire [15:0] pipe_rx_data,
    input  wire [1:0]  pipe_rx_charisk,
    input  wire        pipe_rx_valid,
    input  wire        pipe_rx_elec_idle,
    input  wire [2:0]  pipe_rx_status,
    input  wire        pipe_phy_status,
    output wire        pipe_rx_polarity,

    // 状态
    output wire        link_up,
    output wire [5:0]  ltssm_state,
    output wire        dl_active,
    // TLP 递交 (TL/P4): 3DW 头 + 头后 4DW 数据
    output wire        rx_tlp_vld,
    output wire [11:0] rx_tlp_seq,
    output wire [95:0] rx_tlp_hdr,
    output wire [127:0] rx_tlp_dw,
    // TLP 加载 (TL/P4): 3DW 头 + <=4DW 数据; ld_type 0=Cpl 1=Posted
    input  wire        tl_ld_vld,
    input  wire [95:0] tl_ld_hdr,
    input  wire [127:0] tl_ld_data,
    input  wire [2:0]  tl_ld_ndw,
    input  wire [1:0]  tl_ld_type,      // 0=Cpl 1=Posted 2=NP [v1.1 扩宽]
    output wire        tl_ld_rdy,
    // TL 弹出接收 TLP 时释放信用 (0=P 1=NP 2=Cpl; 共享入站 FIFO 槽位归还)
    input  wire        tl_rc_rel_vld,
    input  wire [1:0]  tl_rc_rel_ch,
    input  wire        tl_rc_rel_has_data,
    input  wire [5:0]  tl_rc_rel_ndw,
    // 调试状态 (ILA): {fc.dl_active, fc.phase2, fc.peer_fc1_bm[2:0],
    //                 fc.own_cpl_done, fc.own2_cpl_done, |fc.ufc_pend, dllp_cnt[7:0]}
    output wire [15:0] dbg_stat,
    output wire [7:0]  fc_txcnt_out    // dl_fc 已发出的 FC 帧数 (调试)
);

    wire link_up_int;
    wire in_recovery;

    // ---- ltssm <-> frame_enc / ts_chk ----
    wire [3:0]  enc_mode;
    wire [7:0]  enc_link, enc_nfts;
    wire        enc_rst, ts_sent, enc_idle_out;

    wire        chk_clr;
    wire        ev_poll, ev_pcfg, ev_lw1, ev_lw2, ev_ln, ev_cpl8;
    wire        ev_rec_ts1, ev_rec2, ev_rec8;
    wire [7:0]  lw_link, lw_lane, peer_nfts;

    wire        fd_ts_done, fd_ts_is_ts1, fd_skp_os, fd_eios_os;
    wire [7:0]  fd_ts_link, fd_ts_lane, fd_ts_nfts, fd_ts_rate, fd_ts_tc;
    wire        fd_sym_idle, fd_sym_err;
    wire [1:0]  fd_idle_syms;
    wire        fd_non_idle_sym;

    ltssm #(.FAST_SIM(FAST_SIM), .DOWNSTREAM(DOWNSTREAM), .LINK_NUM(LINK_NUM)) u_ltssm (
        .clk          (pipe_clk),
        .rst_n        (pipe_rst_n),
        .rx_elec_idle (pipe_rx_elec_idle),
        .rx_status    (pipe_rx_status),
        .phy_status   (pipe_phy_status),
        .ev_poll      (ev_poll),
        .ev_pcfg      (ev_pcfg),
        .ev_lw1       (ev_lw1),
        .ev_lw2       (ev_lw2),
        .ev_ln        (ev_ln),
        .ev_cpl8      (ev_cpl8),
        .ev_rec_ts1   (ev_rec_ts1),
        .ev_rec2      (ev_rec2),
        .ev_rec8      (ev_rec8),
        .lw_link      (lw_link),
        .peer_nfts    (peer_nfts),
        .idle_syms    (fd_idle_syms),
        .non_idle_sym (fd_non_idle_sym),
        .ltssm_state  (ltssm_state),
        .link_up      (link_up_int),
        .in_recovery  (in_recovery),
        .chk_clr      (chk_clr),
        .tx_detect_rx (pipe_tx_detect_rx),
        .powerdown    (pipe_powerdown),
        .enc_mode     (enc_mode),
        .enc_link     (enc_link),
        .enc_nfts     (enc_nfts),
        .enc_rst      (enc_rst),
        .ts_sent      (ts_sent),
        .enc_idle_out (enc_idle_out)
    );

    // ---- DLL 发送通道 ----
    wire        dl_vld, dl_adv, dl_tag;
    wire [7:0]  dl_sym_a, dl_sym_b;
    wire        dl_k_a, dl_k_b;

    frame_enc #(.TX_SCRAM(SCRAM_EN)) u_enc (
        .clk          (pipe_clk),
        .rst_n        (pipe_rst_n),
        .enc_rst      (enc_rst),
        .mode         (enc_mode),
        .ts_link      (enc_link),
        .ts_nfts      (enc_nfts),
        .tx_data      (pipe_tx_data),
        .tx_charisk   (pipe_tx_charisk),
        .tx_elec_idle (pipe_tx_elec_idle),
        .tx_compliance(pipe_tx_compliance),
        .ts_sent      (ts_sent),
        .enc_idle_out (enc_idle_out),
        .skp_cnt_dbg  (),
        // DLL 帧通道
        .dl_vld       (dl_vld),
        .dl_tag       (dl_tag),
        .dl_sym_a     (dl_sym_a),
        .dl_k_a       (dl_k_a),
        .dl_sym_b     (dl_sym_b),
        .dl_k_b       (dl_k_b),
        .dl_adv       (dl_adv)
    );

    // ---- frame_dec ----
    wire        fd_dllp_vld;
    wire [7:0]  fd_dllp_type;
    wire [47:0] fd_dllp_data;
    wire [7:0]  fd_dec_a, fd_dec_b;
    wire        fd_dec_ka, fd_dec_kb;

    frame_dec #(.RX_DESCRAM(SCRAM_EN)) u_dec (
        .clk         (pipe_clk),
        .rst_n       (pipe_rst_n),
        .rx_valid    (pipe_rx_valid),
        .rx_data     (pipe_rx_data),
        .rx_charisk  (pipe_rx_charisk),
        .rx_elec_idle(pipe_rx_elec_idle),
        .ts_done     (fd_ts_done),
        .ts_is_ts1   (fd_ts_is_ts1),
        .ts_link     (fd_ts_link),
        .ts_lane     (fd_ts_lane),
        .ts_nfts     (fd_ts_nfts),
        .ts_rate     (fd_ts_rate),
        .ts_tc       (fd_ts_tc),
        .skp_os      (fd_skp_os),
        .eios_os     (fd_eios_os),
        .sym_idle    (fd_sym_idle),
        .sym_err     (fd_sym_err),
        .idle_syms   (fd_idle_syms),
        .non_idle_sym(fd_non_idle_sym),
        .dllp_vld    (fd_dllp_vld),
        .dllp_type   (fd_dllp_type),
        .dllp_data   (fd_dllp_data),
        .dec_sym_a   (fd_dec_a),
        .dec_k_a     (fd_dec_ka),
        .dec_sym_b   (fd_dec_b),
        .dec_k_b     (fd_dec_kb)
    );

    // ---- dl_fc: 流控 ----
    wire        fc_req, fc_grant, fc_adv, fc_last, fc_tag_w;
    wire [7:0]  fc_sym_a, fc_sym_b;
    wire        fc_k_a, fc_k_b;
    wire        cpl_drain;
    wire [11:0] cpl_avail;
    wire        cpl_hdr_ok;
    wire        post_drain;
    wire [11:0] p_avail;
    wire        p_hdr_ok;
    wire        np_drain;               // [v1.1] NP 发送信用消耗
    wire [11:0] np_avail;
    wire        np_hdr_ok;
    wire [3:0]  drain_cred;             // [v1.1/E68] 本次加载 Data 信用数
    wire [2:0]  fc_dbg;
    wire [7:0]  fc_dbg2;
    wire [7:0]  fc_txcnt;

    // ---- dl_rx: 接收子层 ----
    wire        dlrx_dllp_ok;
    wire [47:0] dlrx_dllp_field;
    wire        ack_req, ack_grant, ack_adv, ack_last;
    wire [7:0]  ack_sym_a, ack_sym_b;
    wire        ack_k_a, ack_k_b;
    wire [11:0] ackd_seq, nakd_seq;
    wire        rcvd_ack, rcvd_nak;
    wire [11:0] rcvd_ackd, rcvd_nakd;   // 收到的 ACK/NAK DLLP -> dl_tx 释放判定
    wire        ack_tag_w;
    wire        rx_tlp_vld_i;
    wire [11:0] rx_tlp_seq_i;
    wire [95:0] rx_tlp_hdr_i;
    wire [127:0] rx_tlp_dw_i;

    dl_rx u_dl_rx (
        .clk         (pipe_clk),
        .rst_n       (pipe_rst_n),
        .link_up     (link_up_int),
        .in_recovery (in_recovery),
        .dec_sym_a   (fd_dec_a),
        .dec_k_a     (fd_dec_ka),
        .dec_sym_b   (fd_dec_b),
        .dec_k_b     (fd_dec_kb),
        .dllp_ok     (dlrx_dllp_ok),
        .dllp_field  (dlrx_dllp_field),
        .ack_req     (ack_req),
        .ack_grant   (ack_grant),
        .ack_adv     (ack_adv),
        .ack_sym_a   (ack_sym_a),
        .ack_k_a     (ack_k_a),
        .ack_sym_b   (ack_sym_b),
        .ack_k_b     (ack_k_b),
        .ack_last    (ack_last),
        .ack_tag     (ack_tag_w),
        .rx_tlp_vld  (rx_tlp_vld_i),
        .rx_tlp_seq  (rx_tlp_seq_i),
        .rx_tlp_hdr  (rx_tlp_hdr_i),
        .rx_tlp_dw   (rx_tlp_dw_i),
        .ackd_seq    (ackd_seq),
        .nakd_seq    (nakd_seq),
        .rcvd_ack    (rcvd_ack),
        .rcvd_ackd   (rcvd_ackd),
        .rcvd_nak    (rcvd_nak),
        .rcvd_nakd   (rcvd_nakd),
        .stat_tlp_ok (),
        .stat_tlp_bad(),
        .stat_dllp_bad()
    );

    assign rx_tlp_vld = rx_tlp_vld_i;
    assign rx_tlp_seq = rx_tlp_seq_i;
    assign rx_tlp_hdr = rx_tlp_hdr_i;
    assign rx_tlp_dw  = rx_tlp_dw_i;

    // ---- dl_tx: 发送子层 ----
    wire        tlp_req, tlp_grant, tlp_adv, tlp_last, tlp_tag_w;
    wire [7:0]  tlp_sym_a, tlp_sym_b;
    wire        tlp_k_a, tlp_k_b;

    dl_tx u_dl_tx (
        .clk         (pipe_clk),
        .rst_n       (pipe_rst_n),
        .link_up     (link_up_int),
        .in_recovery (in_recovery),
        .ld_vld      (tl_ld_vld),
        .ld_hdr      (tl_ld_hdr),
        .ld_data     (tl_ld_data),
        .ld_ndw      (tl_ld_ndw),
        .ld_type     (tl_ld_type),
        .ld_rdy      (tl_ld_rdy),
        .cpl_avail   (cpl_avail),
        .cpl_hdr_ok  (cpl_hdr_ok),
        .p_avail     (p_avail),
        .p_hdr_ok    (p_hdr_ok),
        .np_avail    (np_avail),
        .np_hdr_ok   (np_hdr_ok),
        .cpl_drain   (cpl_drain),
        .post_drain  (post_drain),
        .np_drain    (np_drain),
        .drain_cred  (drain_cred),
        .rcvd_ack    (rcvd_ack),
        .rcvd_ackd   (rcvd_ackd),
        .rcvd_nak    (rcvd_nak),
        .rcvd_nakd   (rcvd_nakd),
        .tlp_req     (tlp_req),
        .tlp_grant   (tlp_grant),
        .tlp_adv     (tlp_adv),
        .tlp_sym_a   (tlp_sym_a),
        .tlp_k_a     (tlp_k_a),
        .tlp_sym_b   (tlp_sym_b),
        .tlp_k_b     (tlp_k_b),
        .tlp_last    (tlp_last),
        .tlp_tag     (tlp_tag_w),
        .stat_tx_tlp (),
        .stat_tx_replay()
    );

    // ---- dl_fc: 流控 ----
    dl_fc u_fc (
        .clk          (pipe_clk),
        .rst_n        (pipe_rst_n),
        .link_up      (link_up_int),
        .in_recovery  (in_recovery),
        .rx_dllp_vld  (dlrx_dllp_ok),
        .rx_dllp_data (dlrx_dllp_field),
        .rc_rel_vld   (tl_rc_rel_vld),
        .rc_rel_ch    (tl_rc_rel_ch),
        .rc_rel_has_data(tl_rc_rel_has_data),
        .rc_rel_ndw   (tl_rc_rel_ndw),
        .cpl_drain    (cpl_drain),
        .cpl_avail    (cpl_avail),
        .cpl_hdr_ok   (cpl_hdr_ok),
        .drain_post   (post_drain),
        .p_avail      (p_avail),
        .p_hdr_ok     (p_hdr_ok),
        .drain_np     (np_drain),
        .np_avail     (np_avail),
        .np_hdr_ok    (np_hdr_ok),
        .drain_cred   (drain_cred),
        .fc_req       (fc_req),
        .fc_grant     (fc_grant),
        .fc_adv       (fc_adv),
        .fc_sym_a     (fc_sym_a),
        .fc_k_a       (fc_k_a),
        .fc_sym_b     (fc_sym_b),
        .fc_k_b       (fc_k_b),
        .fc_last      (fc_last),
        .fc_tag       (fc_tag_w),
        .dl_active    (dl_active),
        .fc_dbg_state (fc_dbg),
        .fc_dbg2      (fc_dbg2),
        .fc_txcnt     (fc_txcnt)
    );

    // ---- dl_top: 发送复用 ----
    dl_top u_dl_top (
        .clk         (pipe_clk),
        .rst_n       (pipe_rst_n),
        .link_up     (link_up_int),
        .in_recovery (in_recovery),
        .dl_vld      (dl_vld),
        .dl_sym_a  (dl_sym_a),
        .dl_k_a    (dl_k_a),
        .dl_sym_b  (dl_sym_b),
        .dl_k_b    (dl_k_b),
        .dl_tag    (dl_tag),
        .dl_adv    (dl_adv),
        .fc_req    (fc_req),
        .fc_sym_a  (fc_sym_a),
        .fc_k_a    (fc_k_a),
        .fc_sym_b  (fc_sym_b),
        .fc_k_b    (fc_k_b),
        .fc_last   (fc_last),
        .fc_tag    (fc_tag_w),
        .fc_grant  (fc_grant),
        .fc_adv    (fc_adv),
        .ack_req   (ack_req),
        .ack_sym_a (ack_sym_a),
        .ack_k_a   (ack_k_a),
        .ack_sym_b (ack_sym_b),
        .ack_k_b   (ack_k_b),
        .ack_last  (ack_last),
        .ack_tag   (ack_tag_w),
        .ack_grant (ack_grant),
        .ack_adv   (ack_adv),
        .tlp_req   (tlp_req),
        .tlp_sym_a (tlp_sym_a),
        .tlp_k_a   (tlp_k_a),
        .tlp_sym_b (tlp_sym_b),
        .tlp_k_b   (tlp_k_b),
        .tlp_last  (tlp_last),
        .tlp_tag   (tlp_tag_w),
        .tlp_grant (tlp_grant),
        .tlp_adv   (tlp_adv)
    );

    ts_chk u_chk (
        .clk      (pipe_clk),
        .rst_n    (pipe_rst_n),
        .ts_done  (fd_ts_done),
        .ts_is_ts1(fd_ts_is_ts1),
        .ts_link  (fd_ts_link),
        .ts_lane  (fd_ts_lane),
        .ts_nfts  (fd_ts_nfts),
        .ts_rate  (fd_ts_rate),
        .ts_tc    (fd_ts_tc),
        .chk_clr  (chk_clr),
        .ev_poll  (ev_poll),
        .ev_pcfg  (ev_pcfg),
        .ev_lw1   (ev_lw1),
        .ev_lw2   (ev_lw2),
        .ev_ln      (ev_ln),
        .ev_cpl8    (ev_cpl8),
        .ev_rec_ts1 (ev_rec_ts1),
        .ev_rec2    (ev_rec2),
        .ev_rec8    (ev_rec8),
        .lw_link    (lw_link),
        .lw_lane  (lw_lane),
        .peer_nfts(peer_nfts)
    );

    assign link_up = link_up_int;

    // ---- 调试: 收到的合法 DLLP 计数 + dl_fc 内部状态 ----
    reg [7:0] dbg_dllp_cnt;
    always @(posedge pipe_clk or negedge pipe_rst_n) begin
        if (!pipe_rst_n)                          dbg_dllp_cnt <= 8'd0;
        else if (dlrx_dllp_ok && dbg_dllp_cnt != 8'hFF) dbg_dllp_cnt <= dbg_dllp_cnt + 8'd1;
    end

    // fc_dbg2 = {phase2, peer_fc1_bm[2:0], own_cpl_done, own2_cpl_done, |ufc_pend}
    // dbg_stat[15:8] = dl_fc 内部状态, [7:0] = 收到的合法 DLLP 计数
    // (dl_active 在 dbg_link[11], 不重复放在这里, 避免超出 16bit 被截断)
    assign dbg_stat = {fc_dbg2, dbg_dllp_cnt};
    assign fc_txcnt_out = fc_txcnt;

    // 极性反转处理 (P2: 固定不反转; Polling 极性检测在后续版本加入)
    assign pipe_rx_polarity = 1'b0;

endmodule
