`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// dl_tx.v -- 发送子层 (P3/P5, 可综合)
//
// 职责:
//   * TL 加载 TLP (3DW 头 + <=4DW 数据), 组装链路帧存入重放缓冲
//     帧格式: FB + {4'b0,seq[11:0]}(2B) + TLP(头+数据) + LCRC32(4B) + END
//     LCRC 覆盖 序号前缀+TLP (增量 CRC32, spec 3.5.2)
//   * 发送流 (2 符号/拍, FB/END 为 K 码)
//   * 重放缓冲 (4 项, 项序号 = seq[1:0]): ACKD 释放, NAK/超时重放
//   * CplD 发送消耗 Cpl 信用, posted (MSI) 消耗 P 信用, NP (MemRd/CfgRd) 消耗 NP 信用
//     [v1.1] ld_type 扩为 2 bit (0=Cpl 1=Posted 2=NP), 数据信用按 ceil(ndw/4) 消耗
//
// 存储实现 (P5 时序整改 C, 标准 RAM 写法):
//   * rep_mem: **16bit 宽 BRAM** (72 字 × 16bit = 4 帧 × 36B), 同步写/同步读
//   * 帧窗口 win[0:17]: 每帧 18 个 16bit 字。加载时与 BRAM 同步写入;
//     重放时用 18 拍从 BRAM 重载。流发送从窗口组合读出 (18:1 mux), 因此发送
//     节拍语义与早期全 FF 实现完全一致, 不受 BRAM 读延迟影响。
//   * 加载为多周期 (每拍 1 字/2 字节, 逐字节推进 CRC), 原先 30 字节单拍
//     CRC 组合链被打散。
// 注: 信用在加载时消耗 (而非首次发送), 重放不重复消耗 (简化, 记入文档)
//-----------------------------------------------------------------------------
module dl_tx #(
    // Spec 2.0 §3.5.2.2 Table 3-4: 2.5GT/s x1 MPS=128B REPLAY_TIMER 窗口
    // 711..1422 ST (-0/+100%); 125MHz 下 1 拍 = 8ns = 2 ST。
    // 默认 512 拍 = 1024 ST, 处于窗口内并预留 W_LD 19 拍与仲裁余量。
    parameter REPLAY_TO = 16'd512     // 重放超时 (拍, 2 ST/拍)
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        link_up,
    input  wire        in_recovery,
    // TL 加载接口
    input  wire        ld_vld,
    input  wire [95:0] ld_hdr,
    input  wire [127:0] ld_data,
    input  wire [2:0]  ld_ndw,          // 数据 DW 数 0..4
    input  wire [1:0]  ld_type,         // 0=Cpl(消耗 Cpl 信用) 1=Posted(消耗 P 信用) 2=NP(消耗 NP 信用)
    output wire        ld_rdy,
    // Cpl/P/NP 信用门控 (dl_fc): hdr_ok=Header 信用可用, *_avail=Data 信用数(0/FFF=无限)
    input  wire [11:0] cpl_avail,
    input  wire        cpl_hdr_ok,
    input  wire [11:0] p_avail,
    input  wire        p_hdr_ok,
    input  wire [11:0] np_avail,        // [v1.1] NP 发送信用
    input  wire        np_hdr_ok,
    output reg         cpl_drain,
    output reg         post_drain,
    output reg         np_drain,        // [v1.1] NP 发送信用消耗脉冲
    output reg  [3:0]  drain_cred,      // [v1.1/E68] 本次加载的 Data 信用数 ceil(ndw/4)
    // 收到的 ACK/NAK DLLP (dl_rx 解析, 单拍脉冲 + 值)
    input  wire        rcvd_ack,
    input  wire [11:0] rcvd_ackd,
    input  wire        rcvd_nak,
    input  wire [11:0] rcvd_nakd,
    // 发送通道 (dl_top mux)
    output reg         tlp_req,
    input  wire        tlp_grant,
    input  wire        tlp_adv,
    output wire [7:0]  tlp_sym_a,
    output wire        tlp_k_a,
    output wire [7:0]  tlp_sym_b,
    output wire        tlp_k_b,
    output wire        tlp_last,
    output wire        tlp_tag,
    // 统计
    output reg  [15:0] stat_tx_tlp,
    output reg  [15:0] stat_tx_replay
);
`include "dl_crc.vh"
    localparam WORDS_PER_SLOT = 7'd18;   // 每槽 18 个 16bit 字 = 36 字节

    // ---- 重放缓冲: 标准 BRAM 模板 (72 字 × 16bit, 同步写 + 同步读) ----
    (* ram_style = "block" *) reg [15:0] rep_mem [0:71];
    reg [6:0]  rm_wa; reg [15:0] rm_wd; reg rm_we;
    reg [6:0]  rm_ra; reg [15:0] rm_rd;

    always @(posedge clk) begin
        if (rm_we) rep_mem[rm_wa] <= rm_wd;
        rm_rd <= rep_mem[rm_ra];
    end

    // ---- 帧窗口 (每帧 18 字): 发送路径从这里组合读, 与 BRAM 延迟解耦 ----
    reg [15:0] win [0:17];

    reg [5:0]  rep_len [0:3];           // 每槽帧字节数 (20 + 4*ndw)
    reg [3:0]  rep_vld;                 // bit[seq[1:0]]
    reg [11:0] nxt_seq;
    reg [11:0] last_ackd;
    reg [1:0]  unack_cnt;
    reg        nak_pend;                // 已收到但尚未开始重放的 NAK
    reg [11:0] nakd_q;                  // 该 NAK 的 NAKD 值
    reg        rp_run;                  // REPLAY_TIMER 计数运行标志
    reg        rp_first;                // 本次重放首条 TLP 尚未发完末符号
    reg        recov_q;                 // 上一拍处于 Recovery/Configuration

    // ---- 加载 FSM (时序优化: 单拍 1 字节单次 CRC32, 消除双级级联) ----
    localparam [1:0] L_IDLE = 2'd0, L_WR = 2'd1, L_FLUSH = 2'd2;
    reg [1:0]  lstate;
    reg [5:0]  lb_idx;                  // 当前字节号 0..35
    reg [7:0]  b0_q;                    // 偶数拍暂存低字节
    reg [31:0] lc;
    reg [11:0] lseq_l;
    reg [2:0]  ndw_l;
    reg [1:0]  type_l;
    reg [7:0]  len_data;                // 15 + 4*ndw
    reg [7:0]  total_b;                 // 20 + 4*ndw
    reg [6:0]  wbase_l;
    reg [95:0] hdr_l;
    reg [127:0] data_l;

    // ---- 重放窗口装载 FSM ----
    localparam W_IDLE = 1'b0, W_LD = 1'b1;
    reg        wst;
    reg [4:0]  wk;
    reg [6:0]  wld_base;

    // ---- 发送/重放流 ----
    reg        streaming;
    reg        replaying;
    reg [11:0] cur_seq;
    reg [1:0]  cur_idx;
    reg [5:0]  slen;
    reg [5:0]  bidx;
    reg [6:0]  wbase;
    reg [15:0] rp_timer;
    integer    n;

    // 组合超前: adv 当拍即呈现下一拍 (与早期 FF 实现语义一致)
    wire [4:0]  bidx_eff = tlp_adv ? (bidx[4:0] + 5'd1) : bidx[4:0];
    wire [15:0] cur_w  = win[bidx_eff];
    wire [7:0]  bpos0  = cur_w[7:0];
    wire [7:0]  bpos1  = cur_w[15:8];
    wire        kpos0  = (bidx_eff == 5'd0);
    wire [5:0]  last_byte = slen - 6'd1;
    wire        kpos1  = ({bidx_eff, 1'b1} == last_byte);
    wire [5:0]  last_beat = (slen >> 1) - 6'd1;

    // ---- 信用/重放判定 ----
    wire rp_busy     = replaying || (wst == W_LD);
    wire frame_busy  = tlp_req || streaming || (lstate != L_IDLE);
    wire [11:0] cred_sel = (ld_type == 2'd2) ? np_avail :
                           (ld_type == 2'd1) ? p_avail  : cpl_avail;
    wire        hdr_ok_sel = (ld_type == 2'd2) ? np_hdr_ok :
                             (ld_type == 2'd1) ? p_hdr_ok  : cpl_hdr_ok;
    // [v1.1/E68] 数据信用以 4DW 为单位向上取整; 只按载荷 DW 计:
    //   4DW 头时 ld_ndw 含第 4 头 DW (无载荷时 ld_ndw=1), 须扣除后再算信用,
    //   否则 4DW 无载荷 TLP 会多扣 1 个 Data 信用 (接收侧按载荷 0 释放, 信用不平)
    wire [2:0]  pay_ndw  = (ld_hdr[5] && (ld_ndw != 3'd0)) ? (ld_ndw - 3'd1) : ld_ndw;
    wire [3:0]  req_cred = ({1'b0, pay_ndw} + 4'd3) >> 2;
    wire        dat_ok = (req_cred == 4'd0) ||
                         (cred_sel == 12'hFFF) ||
                         (cred_sel >= {8'd0, req_cred});

    // ---- ACK/NAK 与重放触发 (累计 ACK 只接受 1..unack_cnt 的前进量) ----
    wire [11:0] ack_dist = rcvd_ackd - last_ackd;
    wire        ack_ok   = rcvd_ack && (ack_dist != 12'd0) &&
                           (ack_dist <= {10'd0, unack_cnt});
    wire [1:0]  ack_n    = ack_dist[1:0];
    wire        has_unacked = (unack_cnt != 2'd0);
    wire        rp_timeout  = has_unacked && (rp_timer >= REPLAY_TO);
    // 本拍为某帧最后一个符号被消费 (末符号发送完成事件)
    wire        xfer_last   = tlp_req && tlp_grant && tlp_adv &&
                              (bidx >= last_beat);

    // NAKD 指向最后一个正确接收的序号, 重放起点 = NAKD+1. 仅当该序号落在
    // 当前未确认窗口 [last_ackd+1, last_ackd+unack_cnt] 且槽位有效时才接受,
    // 防止迟到的旧 NAK 在槽位复用后误触发重放.
    wire [11:0] nak_rcvd_start = rcvd_nakd + 12'd1;
    wire [11:0] nak_rcvd_off   = nak_rcvd_start - last_ackd;
    wire        nak_rcvd_ok    = rep_vld[nak_rcvd_start[1:0]] &&
                                 (nak_rcvd_start != nxt_seq) &&
                                 (nak_rcvd_off != 12'd0) &&
                                 (nak_rcvd_off <= {10'd0, unack_cnt});
    wire        nak_new        = rcvd_nak && has_unacked && nak_rcvd_ok;

    wire [11:0] nak_q_start    = nakd_q + 12'd1;
    wire [11:0] nak_q_off      = nak_q_start - last_ackd;
    wire        nak_q_ok       = rep_vld[nak_q_start[1:0]] &&
                                 (nak_q_start != nxt_seq) &&
                                 (nak_q_off != 12'd0) &&
                                 (nak_q_off <= {10'd0, unack_cnt});
    wire        choose_nak     = nak_new || (nak_pend && nak_q_ok);
    wire        want_replay    = !rcvd_ack && (choose_nak || rp_timeout);

    wire [11:0] to_start       = last_ackd + 12'd1;
    wire        to_start_ok    = rep_vld[to_start[1:0]] && (to_start != nxt_seq);
    wire [11:0] rp_begin       = choose_nak ? (nak_new ? nak_rcvd_start : nak_q_start)
                                            : to_start;
    wire        rp_begin_ok    = choose_nak ? 1'b1 : to_start_ok;
    // 重放开始: 仅当发送/加载均空闲; 同一拍不接收新加载 (ld_rdy 含 !rp_go)
    wire        rp_go        = want_replay && rp_begin_ok && !rp_busy &&
                               (lstate == L_IDLE) && !frame_busy;

    assign ld_rdy = link_up && !in_recovery && hdr_ok_sel && dat_ok &&
                    !rp_busy && !frame_busy && (unack_cnt < 2'd2) &&
                    !ack_ok && !rp_go;
    wire load_ok = ld_vld && ld_rdy;

    // ---- 帧字节访问 (加载 FSM 用) ----
    function [7:0] dbyte;               // 帧内第 j 字节 (j < len_data)
        input [5:0] j;
        begin
            if (j == 6'd0)       dbyte = 8'hFB;
            else if (j == 6'd1)  dbyte = {4'h0, lseq_l[11:8]};
            else if (j == 6'd2)  dbyte = lseq_l[7:0];
            else if (j <= 6'd14) dbyte = hdr_l[(j - 6'd3)*8 +: 8];
            else                 dbyte = data_l[(j - 6'd15)*8 +: 8];
        end
    endfunction

    reg  [7:0]  b_cur;
    reg  [31:0] lc_next;
    wire [31:0] lc_inv = ~lc;           // (表达式位选非法, 先取反到 wire)

    always @(*) begin
        if ({2'd0, lb_idx} < len_data)               b_cur = dbyte(lb_idx);
        else if ({2'd0, lb_idx} < len_data + 8'd4)   b_cur = lc_inv[({2'd0, lb_idx} - len_data)*8 +: 8];
        else                                         b_cur = 8'hFD;
        if (lb_idx >= 6'd1 && {2'd0, lb_idx} < len_data)
            lc_next = crc32_byte(lc, b_cur);
        else
            lc_next = lc;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rep_vld <= 4'd0; nxt_seq <= 12'd0; last_ackd <= 12'hFFF;  // -1 mod 4096
            unack_cnt <= 2'd0; nak_pend <= 1'b0; nakd_q <= 12'd0;
            rp_run <= 1'b0; rp_first <= 1'b0; recov_q <= 1'b0;
            streaming <= 1'b0; replaying <= 1'b0;
            cur_seq <= 12'd0; cur_idx <= 2'd0; slen <= 6'd0; bidx <= 6'd0;
            wbase <= 7'd0; rp_timer <= 16'd0;
            rm_we <= 1'b0; rm_wa <= 7'd0; rm_wd <= 16'd0; rm_ra <= 7'd0;
            lstate <= L_IDLE; lb_idx <= 6'd0; b0_q <= 8'd0; lc <= 32'hFFFFFFFF;
            lseq_l <= 12'd0; ndw_l <= 3'd0; type_l <= 2'd0;
            len_data <= 8'd15; total_b <= 8'd20; wbase_l <= 7'd0;
            hdr_l <= 96'd0; data_l <= 128'd0;
            wst <= W_IDLE; wk <= 5'd0; wld_base <= 7'd0;
            tlp_req <= 1'b0; cpl_drain <= 1'b0; post_drain <= 1'b0;
            np_drain <= 1'b0; drain_cred <= 4'd0;
            stat_tx_tlp <= 16'd0; stat_tx_replay <= 16'd0;
            for (n = 0; n < 18; n = n + 1) win[n] <= 16'd0;
        end else begin
            cpl_drain  <= 1'b0;
            post_drain <= 1'b0;
            np_drain   <= 1'b0;
            rm_we      <= 1'b0;

            if (!link_up) begin
                rep_vld <= 4'd0; nxt_seq <= 12'd0; last_ackd <= 12'hFFF;
                unack_cnt <= 2'd0; nak_pend <= 1'b0;
                streaming <= 1'b0; replaying <= 1'b0; tlp_req <= 1'b0;
                lstate <= L_IDLE; wst <= W_IDLE; rp_timer <= 16'd0;
                rp_run <= 1'b0; rp_first <= 1'b0; recov_q <= 1'b0;
                wk <= 5'd0; rm_ra <= 7'd0;
            end else if (in_recovery) begin
                // E37: Recovery 暂停发流, 保留重放缓冲与序号 (回 L0 后自动重放未确认帧)
                // B3: Recovery/Configuration 期间 REPLAY_TIMER 冻结保持 (不清零)
                streaming <= 1'b0; replaying <= 1'b0; tlp_req <= 1'b0;
                wst <= W_IDLE; rp_first <= 1'b0; recov_q <= 1'b1;
            end else begin
                recov_q <= 1'b0;
                // ---- ACKD 释放 (仅接受前进 1..unack_cnt 的累计 ACK) ----
                if (ack_ok) begin
                    for (n = 1; n <= 3; n = n + 1) begin
                        if (n[11:0] <= ack_dist)
                            rep_vld[(last_ackd + n[11:0]) & 12'h003] <= 1'b0;
                    end
                    unack_cnt <= unack_cnt - ack_n;
                    last_ackd <= rcvd_ackd;
                end

                // ---- NAK 锁存 (仅接收当前窗口内合法 NAK; 发送忙时也保持, 直到真正开始重放) ----
                if (nak_new && !ack_ok) begin
                    nak_pend <= 1'b1;
                    nakd_q   <= rcvd_nakd;
                end else if (!has_unacked || ack_ok) begin
                    nak_pend <= 1'b0;
                end

                // ---- 重放触发 ----
                if (rp_go) begin
                    replaying <= 1'b1;
                    cur_seq   <= rp_begin;
                    cur_idx   <= rp_begin[1:0];
                    slen      <= rep_len[rp_begin[1:0]];
                    bidx      <= 6'd0;
                    wbase     <= {5'd0, rp_begin[1:0]} * WORDS_PER_SLOT;
                    wld_base  <= {5'd0, rp_begin[1:0]} * WORDS_PER_SLOT;
                    rm_ra     <= {5'd0, rp_begin[1:0]} * WORDS_PER_SLOT;
                    wst       <= W_LD;
                    wk        <= 5'd0;
                    tlp_req   <= 1'b0;
                    nak_pend  <= 1'b0;          // 本次重放已消费该 NAK
                    stat_tx_replay <= stat_tx_replay + 16'd1;
                end

                // ---- REPLAY_TIMER (B2/B3, Spec §3.5.2.2) ----
                // 从末符号开始计时 (非加载/发送中即计时):
                //   * 普通 TLP 末符号: 未运行时启动
                //   * 每次重放: 首条重传 TLP 末符号复位并重启
                //   * ACK 确认重放缓冲内 TLP: 复位, 仍有未确认则重启否则保持
                //   * NAK (非重放期间)/超时触发重放: 复位并保持至重放首帧末符号
                //   * 无未确认 TLP: 复位保持; Recovery/Config 期间冻结保持 (上分支)
                if (ack_ok) begin
                    rp_timer <= 16'd0;
                    rp_run   <= (unack_cnt > ack_dist[1:0]);
                end else if (rp_go) begin
                    rp_timer <= 16'd0;
                    rp_run   <= 1'b0;
                end else if (nak_new && !rp_busy) begin
                    rp_timer <= 16'd0;
                    rp_run   <= 1'b0;
                end else if (!has_unacked) begin
                    rp_timer <= 16'd0;
                    rp_run   <= 1'b0;
                end else if (xfer_last && rp_first) begin
                    rp_timer <= 16'd0;
                    rp_run   <= 1'b1;
                end else if (xfer_last && !rp_run && !rp_busy) begin
                    rp_timer <= 16'd0;
                    rp_run   <= 1'b1;
                end else if (rp_run) begin
                    if (rp_timer < REPLAY_TO)
                        rp_timer <= rp_timer + 16'd1;
                end else if (recov_q && !rp_busy) begin
                    // Recovery 退出且仍有未确认 TLP: 从冻结值恢复计时
                    rp_run <= 1'b1;
                end

                if (rp_go)
                    rp_first <= 1'b1;
                else if (xfer_last && rp_first)
                    rp_first <= 1'b0;

                // ---- 重放窗口装载: BRAM 同步读需首拍等待, 19 拍 (wk 0..18) ----
                // wk=0 仅预取 base; wk=1..18 依次捕获 win[wk-1] = mem[base+wk-1]
                if (wst == W_LD) begin
                    if (wk != 5'd0)
                        win[wk - 5'd1] <= rm_rd;
                    if (wk < 5'd17)
                        rm_ra <= wld_base + {2'b00, wk} + 7'd1;
                    if (wk == 5'd18) begin
                        wst       <= W_IDLE;
                        streaming <= 1'b1;
                        tlp_req   <= 1'b1;
                    end else begin
                        wk <= wk + 5'd1;
                    end
                end

                // ---- 加载: 接收 TL 请求, 多周期写 RAM (同时写窗口) ----
                if (lstate == L_IDLE) begin
                    if (load_ok && !frame_busy) begin
                        lseq_l   <= nxt_seq;
                        ndw_l    <= ld_ndw;
                        type_l   <= ld_type;
                        hdr_l    <= ld_hdr;
                        data_l   <= ld_data;
                        len_data <= 8'd15 + {ld_ndw, 2'b00};
                        total_b  <= 8'd20 + {ld_ndw, 2'b00};
                        wbase_l  <= {5'd0, nxt_seq[1:0]} * WORDS_PER_SLOT;
                        lc       <= 32'hFFFFFFFF;
                        lb_idx   <= 6'd0;
                        rep_len[nxt_seq[1:0]] <= 6'd20 + {ld_ndw, 2'b00};
                        rep_vld[nxt_seq[1:0]] <= 1'b1;
                        nxt_seq  <= nxt_seq + 12'd1;
                        unack_cnt <= unack_cnt + 2'd1;
                        if (ld_type == 2'd2)      np_drain   <= 1'b1;
                        else if (ld_type == 2'd1) post_drain <= 1'b1;
                        else                      cpl_drain  <= 1'b1;
                        drain_cred <= req_cred;     // E68: 按 DW 数记账, 0=无载荷
                        lstate   <= L_WR;
                    end
                end else if (lstate == L_WR) begin
                    lc <= lc_next;
                    if (!lb_idx[0]) begin
                        b0_q <= b_cur;
                    end else begin
                        rm_we            <= 1'b1;
                        rm_wa            <= wbase_l + {2'b00, lb_idx[5:1]};
                        rm_wd            <= {b_cur, b0_q};
                        win[lb_idx[5:1]] <= {b_cur, b0_q};  // 同步写窗口
                    end
                    if ({2'd0, lb_idx} == total_b - 8'd1)
                        lstate <= L_FLUSH;                  // rm_* 为寄存输出, 需 1 拍落盘
                    else
                        lb_idx <= lb_idx + 6'd1;
                end else if (lstate == L_FLUSH) begin
                    // 窗口已就绪 -> 直接开始发送
                    lstate    <= L_IDLE;
                    cur_seq   <= lseq_l;
                    cur_idx   <= lseq_l[1:0];
                    slen      <= {2'b00, total_b[5:0]};
                    bidx      <= 6'd0;
                    wbase     <= wbase_l;
                    streaming <= 1'b1;
                    tlp_req   <= 1'b1;
                end

                // ---- 流发送 ----
                if (tlp_req && tlp_grant && tlp_adv) begin
                    if (bidx >= last_beat) begin
                        tlp_req   <= 1'b0;
                        streaming <= 1'b0;
                        if (!replaying) stat_tx_tlp <= stat_tx_tlp + 16'd1;
                        if (replaying) begin
                            // 以 rep_vld (ACK 清除) 与 nxt_seq 判定剩余未确认项,
                            // 不再依赖可能被重放中 ACK 改变的 unack_cnt。
                            if (rep_vld[cur_idx + 2'd1] &&
                                ((cur_seq + 12'd1) != nxt_seq)) begin
                                cur_seq  <= cur_seq + 12'd1;
                                cur_idx  <= cur_idx + 2'd1;
                                slen     <= rep_len[cur_idx + 2'd1];
                                bidx     <= 6'd0;
                                wbase    <= {5'd0, (cur_idx + 2'd1)} * WORDS_PER_SLOT;
                                wld_base <= {5'd0, (cur_idx + 2'd1)} * WORDS_PER_SLOT;
                                rm_ra    <= {5'd0, (cur_idx + 2'd1)} * WORDS_PER_SLOT;
                                wst      <= W_LD;
                                wk       <= 5'd0;
                            end else begin
                                replaying <= 1'b0;
                            end
                        end
                    end else begin
                        bidx <= bidx + 6'd1;
                    end
                end
            end
        end
    end

    // ---- 流符号输出 (组合: 当前拍字节, K 码标记) ----
    assign tlp_sym_a = bpos0;
    assign tlp_sym_b = bpos1;
    assign tlp_k_a   = kpos0;
    assign tlp_k_b   = kpos1;
    assign tlp_last  = (bidx == last_beat);
    assign tlp_tag   = bidx[0];

endmodule
