`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// dl_rx.v -- 接收子层 (P3, 可综合)
//
// 输入 frame_dec 的解扰符号流 (每拍 2 符号, do_sym 顺序处理), 完成:
//   DLLP: SDP + 6B + END, CRC16 校验 -> dllp_ok 脉冲 + 完整字段 (送 dl_fc)
//   TLP : STP + {4'b0,seq[11:0]}(2B) + TLP(头+数据) + LCRC32(4B) + END
//         LCRC: poly 04C11DB7(位反转 0xEDB88320), seed/fin=FFFF, 覆盖前缀+TLP
//         序号: =NEXT_RCV_SEQ 接受; 重复 -> 重发 ACK; 超前/LCRC错 -> NAK
// 接受的 TLP: 信用消耗 (P/NP -> dl_fc), 递交 TL (3DW 头), ACK 调度
// (简化: 每个接受 TLP 一个 ACK; NAK 后保持 NAK 态直到 dl_tx 重放修复)
//-----------------------------------------------------------------------------
module dl_rx (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        link_up,
    input  wire        in_recovery,
    // frame_dec 解扰符号流
    input  wire [7:0]  dec_sym_a,
    input  wire        dec_k_a,
    input  wire [7:0]  dec_sym_b,
    input  wire        dec_k_b,
    // DLLP 结果 -> dl_fc (已过 CRC)
    output reg         dllp_ok,
    output reg  [47:0] dllp_field,       // {crc_hi,crc_lo,b3,b2,b1,b0}
    // ACK/NAK DLLP 发送 (经 dl_top mux)
    output reg         ack_req,
    input  wire        ack_grant,
    input  wire        ack_adv,          // mux 转发的 frame_enc 消费脉冲
    output reg  [7:0]  ack_sym_a,
    output reg         ack_k_a,
    output reg  [7:0]  ack_sym_b,
    output reg         ack_k_b,
    output wire        ack_last,
    output wire        ack_tag,
    // TLP 递交 -> TL (P4)
    output reg         rx_tlp_vld,
    output reg  [11:0] rx_tlp_seq,
    output reg  [95:0] rx_tlp_hdr,
    output reg  [127:0] rx_tlp_dw,           // 头后数据 4DW (MemWr/CfgWr/带数据 Cpl)
    // ACK/NAK 进度 (我们调度的 ACKD 值, 供 debug)
    output wire [11:0] ackd_seq,
    output wire [11:0] nakd_seq,
    // 收到的 ACK/NAK DLLP 解析 (对端确认我们的发送 -> dl_tx 重放缓冲释放)
    output reg         rcvd_ack,
    output reg  [11:0] rcvd_ackd,
    output reg         rcvd_nak,
    output reg  [11:0] rcvd_nakd,
    // 统计
    output reg  [15:0] stat_tlp_ok,
    output reg  [15:0] stat_tlp_bad,
    output reg  [15:0] stat_dllp_bad
);
`include "dl_crc.vh"
    localparam [1:0] F_IDLE = 2'd0, F_DLLP = 2'd1, F_TLP = 2'd2;

    // ---- 帧内状态 (do_sym 内 blocking 维护) ----
    reg [1:0]  fstate;
    reg [2:0]  dcnt;
    reg [7:0]  dmem  [0:5];
    reg [7:0]  tmem  [0:63];
    reg [7:0]  tcnt;
    reg [31:0] crc_a;                   // LCRC: 覆盖全部已收字节
    reg [31:0] crc_b;                   // LCRC: 延迟 4 字节 (末 4B 是 LCRC 字段)
    reg [7:0]  lag0, lag1, lag2, lag3;
    reg [11:0] next_rcv_seq;
    reg [7:0]  cap_to;                  // 捕获看门狗

    // ---- 接收判定 (组合) ----
    wire [11:0] rseq = {tmem[0][3:0], tmem[1]};
    wire [95:0] rhdr = {tmem[13],tmem[12],tmem[11],tmem[10],
                        tmem[9], tmem[8], tmem[7], tmem[6],
                        tmem[5], tmem[4], tmem[3], tmem[2]};
    wire [7:0]  dw0 = tmem[2];                         // TLP 首字节 = DW0[31:24] (Fmt/Type)
    wire        rx_has_data  = tmem[2][6];   // Fmt[1]=1 表示带数据载荷
    // [v1.1/E48] TLP Length[9:0] = DW0[9:0] = {byte2[1:0], byte3}
    wire [9:0]  rx_len_dw    = {tmem[4][1:0], tmem[5]};
    wire        rx_is_4dw    = tmem[2][5];   // bit5=4DW 头 (16B), 否则 3DW 头 (12B)
    // [v1.1] 帧长一致性: 线帧 = 2B seq + (12/16)B 头 + 载荷(仅带数据 TLP) + 4B LCRC.
    // 只支持 <=4DW 载荷 (4DW 头时载荷捕获窗口只剩 3DW); 长度/载荷不符或超界
    // 判为坏帧 NAK (判决内联在 do_sym 的 END 分支中, 避免 tcnt 同拍阻塞更新
    // 使连续赋值 wire 采样到旧值), 禁止静默截断或把 Length 截位后交给 TL.
    wire [7:0]  tcnt_m1 = tmem[tcnt - 8'd1];
    wire [7:0]  tcnt_m2 = tmem[tcnt - 8'd2];
    wire [7:0]  tcnt_m3 = tmem[tcnt - 8'd3];
    wire [7:0]  tcnt_m4 = tmem[tcnt - 8'd4];
    wire [31:0] lcrc_field  = {tcnt_m1, tcnt_m2, tcnt_m3, tcnt_m4};  // 传输序 lo..hi
    wire [31:0] lcrc_expect = ~crc_b;
    // 序号比较 (模 4096): a 旧于 b (a != b 且差 < 2048)
    function rseq_lt;
        input [11:0] a;
        input [11:0] b;
        begin
            rseq_lt = ((b - a) < 12'h800) && (b != a);
        end
    endfunction

    // ---- ACK/NAK 帧 (动态 CRC16) ----
    // 勘误 E30: Seq_Num 字段位置经 RP 实测帧对齐 -- RP 的 ACK(1)=
    // {00,00,00,01,crc}, NAK={10,00,00,01,crc}: seq[11:8] 在 b2[3:0],
    // seq[7:0] 在 b3 (旧实现按 {b1[3:0],b2} 放置, RP 读到的 ackd 恒 0,
    // 重放风暴)。CRC16 覆盖 {b3,b2,b1,b0} (反序, 已对 RP NAK 的 CRC 手工验证)。
    reg [1:0]  ack_beat;
    reg [11:0] ackd_r, nakd_r;
    // 勘误 E33v2 (时序): 帧判决三级流水 -- END 只锁存判决材料 (全部短路径:
    // tmem/lag -> concat/等值比较), 下一拍结算, 再下一拍装载 ACK/NAK。
    // 原单拍路径 tmem->rseq->模减比较->ackd_r 达 9.7ns (布线 62%)。
    // TLP 递交/信用消耗/ACK 延迟 +1~2 拍, 协议无影响。
    reg        chk_pend;               // 第一拍: 判决材料已锁存
    reg [11:0] chk_seq;                // 锁存的帧序号 (rseq 直通)
    reg        chk_ok;                 // LCRC+长度判决
    reg [95:0] chk_hdr;                // 头快照 (tmem 覆盖安全)
    reg [127:0] chk_dw;                // 数据快照
    reg        arm_vld;                // 第二拍: 结算完成, 待装载
    reg        arm_isnak;
    reg        arm_isnew;
    reg [11:0] arm_rseq;               // 本帧序号
    reg [11:0] arm_n1;                 // next_rcv_seq - 1
    // [v1.1/B5] 第二判决槽: ACK/NAK 发送阻塞期间保留旧判决, 防覆盖丢失
    reg        arm2_vld;
    reg        arm2_isnak;
    reg        arm2_isnew;
    reg [11:0] arm2_rseq;
    reg [11:0] arm2_n1;
    // (时序优化) DLLP CRC16 判决 1 拍流水: END 只锁存 6 字节, 下一拍纯寄存器算 CRC16
    reg        dchk_pend;
    reg [47:0] dchk_buf;
    // 组合超前节拍 (adv 当拍呈现下一拍)
    wire [1:0] ack_beat_eff = ack_adv ? (ack_beat + 2'd1) : ack_beat;
    reg        nak_pend;
    wire [47:0] ackd_field = {crc16_dllp({ackd_r[7:0], {4'h0, ackd_r[11:8]}, 8'h00, 8'h00}),
                              ackd_r[7:0], {4'h0, ackd_r[11:8]}, 8'h00, 8'h00};
    wire [47:0] nakd_field = {crc16_dllp({nakd_r[7:0], {4'h0, nakd_r[11:8]}, 8'h00, 8'h10}),
                              nakd_r[7:0], {4'h0, nakd_r[11:8]}, 8'h00, 8'h10};
    wire [47:0] ack_frame = nak_pend ? nakd_field : ackd_field;

    // B5: 2 槽判决队列 — 新判决 (chk_pend 结算) 入队尾, 队首在 !ack_req && !nak_pend
    // 时装载为 ackd_r/nakd_r; 保持 ACK/NAK 抵达顺序与累计语义
    wire [11:0] dq_rseq  = chk_seq;
    wire [11:0] dq_n1    = next_rcv_seq - 12'd1;
    wire        dq_isnew = (chk_seq == next_rcv_seq);
    wire        dq_isnak = (~chk_ok) ||
                           ((chk_seq != next_rcv_seq) && !rseq_lt(chk_seq, next_rcv_seq));
    wire        arm_pop  = arm_vld && !ack_req && !nak_pend;

    // ------------------------------------------------------------------
    // 单符号处理 (blocking 状态, 输出脉冲 NBA)
    // E44: SKP (K1c) 可因弹性缓冲删除而残留在任意帧的数据流中, 视其不存在
    // (Spec 4.2.7): F_DLLP/F_TLP 内直接跳过, F_IDLE 忽略
    // ------------------------------------------------------------------
    task do_sym;
        input [7:0] sym;
        input       k;
        reg         is_new, is_dup, is_ahead;
        begin
            if (k && sym == 8'h1C) begin
                // SKP: 不参与任何帧状态 (所有状态均跳过)
                if (fstate == F_TLP) begin
                    // 帧内 SKP 不计入 LCRC 与 tmem (与发送端删除语义一致)
                end
            end else case (fstate)
                F_IDLE: begin
                    if (k && sym == 8'h5C) begin          // SDP
                        fstate = F_DLLP; dcnt = 3'd0;
                    end else if (k && sym == 8'hFB) begin // STP
                        fstate = F_TLP;  tcnt = 8'd0;
                        crc_a = 32'hFFFFFFFF; crc_b = 32'hFFFFFFFF;
                        lag0 = 8'h00; lag1 = 8'h00; lag2 = 8'h00; lag3 = 8'h00;
                    end
                end
                F_DLLP: begin
                    // PCIe 2.0 8b/10b (Spec 4.2.2): DLLP = SDP(5C) + 6 字节 + END(FD)
                    // (时序优化) END 仅锁存 6 字节到 dchk_buf, 下一拍纯寄存器算 CRC16 判决
                    if (k && sym == 8'hFD) begin
                        fstate = F_IDLE;
                        if (dcnt == 3'd6) begin
                            dchk_pend <= 1'b1;
                            dchk_buf  <= {dmem[5], dmem[4], dmem[3], dmem[2], dmem[1], dmem[0]};
                        end else begin
                            stat_dllp_bad <= stat_dllp_bad + 16'd1;
                        end
                    end else if (k && sym == 8'h5C) begin
                        // 异常: 帧未结束即见新 SDP, 重新同步
                        dcnt = 3'd0;
                        stat_dllp_bad <= stat_dllp_bad + 16'd1;
                    end else if (k && sym == 8'hFB) begin
                        fstate = F_TLP; tcnt = 8'd0;
                        crc_a = 32'hFFFFFFFF; crc_b = 32'hFFFFFFFF;
                        lag0 = 8'h00; lag1 = 8'h00; lag2 = 8'h00; lag3 = 8'h00;
                        stat_dllp_bad <= stat_dllp_bad + 16'd1;
                    end else if (!k && dcnt < 3'd6) begin
                        dmem[dcnt[2:0]] = sym;
                        dcnt = dcnt + 3'd1;
                    end else begin
                        fstate = F_IDLE;
                        stat_dllp_bad <= stat_dllp_bad + 16'd1;
                    end
                end
                default: begin                            // F_TLP
                    if (k && sym == 8'hFD) begin
                        fstate = F_IDLE;
                        // (E33v2) 第一拍: 只锁存判决材料, 全部短路径
                        // Note: inline tcnt check (do not use wire rx_len_ok here:
                        // tcnt may be blocking-updated by the preceding symbol in
                        // the same 2-symbol beat, continuous assign would be stale).
                        chk_pend <= 1'b1;
                        chk_seq  <= rseq;
                        chk_ok   <= (tcnt >= 8'd18 && tcnt <= 8'd34 &&
                                     {lag3, lag2, lag1, lag0} == ~crc_b &&
                                     (rx_has_data ?
                                      ((rx_len_dw >= 10'd1) &&
                                       (rx_len_dw <= (rx_is_4dw ? 10'd3 : 10'd4)) &&
                                       ({2'b00, tcnt} ==
                                        (10'd18 + (rx_is_4dw ? 10'd4 : 10'd0) +
                                         {rx_len_dw[7:0], 2'b00}))) :
                                      ({2'b00, tcnt} ==
                                       (rx_is_4dw ? 10'd22 : 10'd18))));
                        chk_hdr  <= rhdr;
                        chk_dw   <= {tmem[29], tmem[28], tmem[27], tmem[26],
                                     tmem[25], tmem[24], tmem[23], tmem[22],
                                     tmem[21], tmem[20], tmem[19], tmem[18],
                                     tmem[17], tmem[16], tmem[15], tmem[14]};
                    end else if (k && sym == 8'hFE) begin
                        // EDB (Nullified TLP): 丢弃本帧并立即回到 F_IDLE (Spec §3.5.2.2)
                        fstate = F_IDLE;
                        stat_tlp_bad <= stat_tlp_bad + 16'd1;
                    end else if (tcnt < 8'd64) begin
                        tmem[tcnt] = sym;
                        tcnt = tcnt + 8'd1;
                        if (!k) begin
                            crc_a = crc32_byte(crc_a, sym);
                            // crc_b 覆盖 bytes[0..n-5]: 延迟 4 字节, 前 4 拍不喂
                            if (tcnt >= 8'd5) crc_b = crc32_byte(crc_b, lag0);
                            lag0 = lag1; lag1 = lag2; lag2 = lag3; lag3 = sym;
                        end
                    end
                end
            endcase
        end
    endtask

    // ACK/NAK 帧符号 (组合)
    always @(*) begin
        case (ack_beat_eff)
            2'd0: begin
                ack_sym_a = 8'h5C;            ack_k_a = 1'b1;
                ack_sym_b = ack_frame[7:0];   ack_k_b = 1'b0;
            end
            2'd1: begin
                ack_sym_a = ack_frame[15:8];  ack_k_a = 1'b0;
                ack_sym_b = ack_frame[23:16]; ack_k_b = 1'b0;
            end
            2'd2: begin
                ack_sym_a = ack_frame[31:24]; ack_k_a = 1'b0;
                ack_sym_b = ack_frame[39:32]; ack_k_b = 1'b0;
            end
            default: begin
                ack_sym_a = ack_frame[47:40]; ack_k_a = 1'b0;
                ack_sym_b = 8'hFD;            ack_k_b = 1'b1;   // Spec 4.2.2: 8b/10b DLLP END
            end
        endcase
    end

    // ------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fstate = F_IDLE; dcnt = 3'd0; tcnt = 8'd0;
            crc_a = 32'hFFFFFFFF; crc_b = 32'hFFFFFFFF;
            lag0 = 8'h00; lag1 = 8'h00; lag2 = 8'h00; lag3 = 8'h00;
            next_rcv_seq = 12'd0;
            dllp_ok <= 1'b0; dllp_field <= 48'd0;
            rx_tlp_vld <= 1'b0; rx_tlp_seq <= 12'd0; rx_tlp_hdr <= 96'd0;
            rx_tlp_dw <= 128'd0;
            ack_req <= 1'b0; ackd_r <= 12'd0; nakd_r <= 12'd0;
            chk_pend <= 1'b0; chk_seq <= 12'd0; chk_ok <= 1'b0;
            chk_hdr <= 96'd0; chk_dw <= 128'd0;
            arm_vld <= 1'b0; arm_isnak <= 1'b0; arm_isnew <= 1'b0;
            arm_rseq <= 12'd0; arm_n1 <= 12'd0;
            arm2_vld <= 1'b0; arm2_isnak <= 1'b0; arm2_isnew <= 1'b0;
            arm2_rseq <= 12'd0; arm2_n1 <= 12'd0;
            dchk_pend <= 1'b0; dchk_buf <= 48'd0;
            rcvd_ack <= 1'b0; rcvd_ackd <= 12'd0;
            rcvd_nak <= 1'b0; rcvd_nakd <= 12'd0;
            ack_beat = 2'd0; nak_pend = 1'b0;
            cap_to <= 8'd0;
            stat_tlp_ok <= 16'd0; stat_tlp_bad <= 16'd0; stat_dllp_bad <= 16'd0;
        end else begin
            dllp_ok    <= 1'b0;
            rx_tlp_vld <= 1'b0;
            rcvd_ack   <= 1'b0;
            rcvd_nak   <= 1'b0;

            if (!link_up) begin
                fstate = F_IDLE; dcnt = 3'd0; tcnt = 8'd0; cap_to = 8'd0;
                next_rcv_seq = 12'd0;
                ack_req = 1'b0; nak_pend = 1'b0; ack_beat = 2'd0;
                chk_pend <= 1'b0; arm_vld <= 1'b0; arm2_vld <= 1'b0; dchk_pend <= 1'b0;
            end else if (in_recovery) begin
                // E37: Recovery 清在途帧捕获/发包, 保留 next_rcv_seq 与 ACK 状态
                fstate = F_IDLE; dcnt = 3'd0; tcnt = 8'd0; cap_to = 8'd0;
                ack_req <= 1'b0; nak_pend <= 1'b0; ack_beat = 2'd0;
                chk_pend <= 1'b0; arm_vld <= 1'b0; arm2_vld <= 1'b0; dchk_pend <= 1'b0;
            end else begin
                do_sym(dec_sym_a, dec_k_a);
                do_sym(dec_sym_b, dec_k_b);

                // 捕获看门狗后置于 do_sym (时序: 不阻塞 do_sym/CRC 组合链)
                if (fstate != F_IDLE) begin
                    if (cap_to >= 8'd80) begin
                        fstate = F_IDLE;
                        dcnt = 3'd0; tcnt = 8'd0;
                        cap_to = 8'd0;
                        stat_tlp_bad <= stat_tlp_bad + 16'd1;
                    end else begin
                        cap_to = cap_to + 8'd1;
                    end
                end else begin
                    cap_to = 8'd0;
                end

                // DLLP CRC16 判决第二拍 (纯寄存器出发, 彻底切断 do_sym -> CRC16 长链)
                if (dchk_pend) begin
                    dchk_pend <= 1'b0;
                    if (dchk_buf[47:32] == crc16_dllp(dchk_buf[31:0])) begin
                        dllp_ok    <= 1'b1;
                        dllp_field <= dchk_buf;
                        // 收到的 ACK/NAK: Seq_Num = {b2[3:0], b3} (勘误 E30)
                        if (dchk_buf[7:4] == 4'h0) begin
                            rcvd_ack  <= 1'b1;
                            rcvd_ackd <= {dchk_buf[19:16], dchk_buf[31:24]};
                        end else if (dchk_buf[7:4] == 4'h1) begin
                            rcvd_nak  <= 1'b1;
                            rcvd_nakd <= {dchk_buf[19:16], dchk_buf[31:24]};
                        end
                    end else begin
                        stat_dllp_bad <= stat_dllp_bad + 16'd1;
                    end
                end

                // (E33v2) 第二拍: 结算 (全部由寄存器出发); 判决材料入 2 槽队列
                if (chk_pend) begin
                    chk_pend  <= 1'b0;
                    // 仅新序号帧递交 TL + 消耗信用
                    if (chk_ok && chk_seq == next_rcv_seq) begin
                        next_rcv_seq <= next_rcv_seq + 12'd1;
                        stat_tlp_ok  <= stat_tlp_ok + 16'd1;
                        rx_tlp_vld   <= 1'b1;
                        rx_tlp_seq   <= chk_seq;
                        rx_tlp_hdr   <= chk_hdr;
                        rx_tlp_dw    <= chk_dw;
                    end
                    if (~chk_ok || (chk_seq != next_rcv_seq && !rseq_lt(chk_seq, next_rcv_seq)))
                        stat_tlp_bad <= stat_tlp_bad + 16'd1;
                end

                // (E33c) 第三拍: 队首装载 ackd_r/nakd_r + 置 ack_req;
                // ack_beat 必须在此复位 (v2 重写时丢了复位, 残留值 3 使新 ACK 帧
                // 首拍直接输出尾拍 {crc_hi,FD} 且立即清 ack_req — GT 全栈仿真根因)
                if (arm_pop) begin
                    if (arm_isnak) begin
                        nakd_r   <= arm_n1;
                        nak_pend <= 1'b1;
                    end else begin
                        ackd_r <= arm_isnew ? arm_rseq : arm_n1;
                    end
                    ack_req  <= 1'b1;
                    ack_beat = 2'd0;
                end

                // B5: 入队/弹出 (可同拍发生); 弹出旧队首时新判决依次补位
                if (chk_pend) begin
                    if (arm_pop) begin
                        if (arm2_vld) begin
                            arm_isnak  <= arm2_isnak; arm_isnew <= arm2_isnew;
                            arm_rseq   <= arm2_rseq;  arm_n1    <= arm2_n1;
                            arm_vld    <= 1'b1;
                            arm2_isnak <= dq_isnak;   arm2_isnew <= dq_isnew;
                            arm2_rseq  <= dq_rseq;    arm2_n1    <= dq_n1;
                            arm2_vld   <= 1'b1;
                        end else begin
                            arm_isnak  <= dq_isnak;   arm_isnew <= dq_isnew;
                            arm_rseq   <= dq_rseq;    arm_n1    <= dq_n1;
                            arm_vld    <= 1'b1;
                            arm2_vld   <= 1'b0;
                        end
                    end else if (!arm_vld) begin
                        arm_isnak <= dq_isnak; arm_isnew <= dq_isnew;
                        arm_rseq  <= dq_rseq;  arm_n1    <= dq_n1;
                        arm_vld   <= 1'b1;
                    end else if (!arm2_vld) begin
                        arm2_isnak <= dq_isnak; arm2_isnew <= dq_isnew;
                        arm2_rseq  <= dq_rseq;  arm2_n1    <= dq_n1;
                        arm2_vld   <= 1'b1;
                    end
                    // 两槽均满且无弹出 (极端背压溢出边界): 保留已有队列
                end else if (arm_pop) begin
                    if (arm2_vld) begin
                        arm_isnak <= arm2_isnak; arm_isnew <= arm2_isnew;
                        arm_rseq  <= arm2_rseq;  arm_n1    <= arm2_n1;
                        arm_vld   <= 1'b1;
                        arm2_vld  <= 1'b0;
                    end else begin
                        arm_vld <= 1'b0;
                    end
                end

                // ACK/NAK 流发送 (符号组合输出, 此处按 adv 推进/完成)
                if (ack_req && ack_grant && ack_adv) begin
                    if (ack_beat == 2'd3) begin
                        ack_req <= 1'b0;
                        if (nak_pend) nak_pend <= 1'b0;
                    end else begin
                        ack_beat = ack_beat + 2'd1;
                    end
                end
            end
        end
    end

    assign ackd_seq = ackd_r;
    assign nakd_seq = nakd_r;
    assign ack_last = (ack_beat == 2'd3);   // 寄存器值 = dl_adv 时刚消费的拍
    assign ack_tag  = ack_beat[0];

endmodule
