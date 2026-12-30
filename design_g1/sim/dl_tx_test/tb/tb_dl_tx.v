`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// tb_dl_tx.v -- dl_tx 重放/ACK/NAK/超时/周期精确 REPLAY_TIMER 专项单测
//
// 覆盖:
//   1) 加载帧输出字节结构 (STP+seq+3DW头+数据+LCRC+END) 及 drain 信用记账
//   2) 无 ACK 超时重放: 重放帧逐字节等于首发帧, stat_tx_replay 递增
//   3) 合法 ACK 释放窗口后不再重放; 陈旧/越界 ACK 被忽略
//   4) NAK (NAKD=last_ackd) 立即重放, 不等超时
//   5) 两帧累计 ACK (ACKD 前进 2) 一次释放; unack_cnt=2 时阻止新加载
//   6) 重放过程中收到累计 ACK: 停止后续帧重放且不丢已发帧
//   7) 信用门控 & drain_cred (ndw=0/1/4)
//   8) 默认 REPLAY_TO=512 (1024 ST): 帧末符号起计时, 超时重放周期与
//      Table 3-4 2.5GT/s x1 MPS=128B 窗口 711..1422 ST 测量
//   9) Recovery 期间 REPLAY_TIMER 冻结, 退出后从冻结值恢复 (延迟=冻结拍数)
//  10) ACK 确认部分未确认帧: 计时从 ACK 重新起算, 剩余帧按新计时超时
//  11) 两帧未确认: 重放首帧末符号重置/重启计时, 后续帧 W_LD 期间继续计时,
//      重放中部分 ACK 后仅剩余帧重放, 重放中累计 ACK 停止后续重放
//-----------------------------------------------------------------------------
module tb_dl_tx;
    reg        clk = 1'b0;
    always #4 clk = ~clk;

    reg        rst_n = 1'b0;
    reg        link_up = 1'b1;
    reg        in_recovery = 1'b0;

    reg        ld_vld = 1'b0;
    reg [95:0] ld_hdr = 96'd0;
    reg [127:0] ld_data = 128'd0;
    reg [2:0]  ld_ndw = 3'd0;
    reg [1:0]  ld_type = 2'd0;
    wire       ld_rdy;

    reg [11:0] cpl_avail = 12'hFFF, p_avail = 12'hFFF, np_avail = 12'hFFF;
    reg        cpl_hdr_ok = 1'b1, p_hdr_ok = 1'b1, np_hdr_ok = 1'b1;
    wire       cpl_drain, post_drain, np_drain;
    wire [3:0] drain_cred;

    reg        rcvd_ack = 1'b0;
    reg [11:0] rcvd_ackd = 12'd0;
    reg        rcvd_nak = 1'b0;
    reg [11:0] rcvd_nakd = 12'd0;

    wire       tlp_req;
    wire       tlp_grant = tlp_req;
    reg        tlp_adv_r = 1'b0;
    always @(posedge clk) tlp_adv_r <= tlp_req && tlp_grant;
    wire       tlp_adv = tlp_adv_r;
    wire [7:0] tlp_sym_a, tlp_sym_b;
    wire       tlp_k_a, tlp_k_b, tlp_last, tlp_tag;
    wire [15:0] stat_tx_tlp, stat_tx_replay;

    // 不覆盖 REPLAY_TO: 验证默认 512 拍 (1024 ST)
    dl_tx dut (
        .clk          (clk),
        .rst_n        (rst_n),
        .link_up      (link_up),
        .in_recovery  (in_recovery),
        .ld_vld       (ld_vld),
        .ld_hdr       (ld_hdr),
        .ld_data      (ld_data),
        .ld_ndw       (ld_ndw),
        .ld_type      (ld_type),
        .ld_rdy       (ld_rdy),
        .cpl_avail    (cpl_avail),
        .cpl_hdr_ok   (cpl_hdr_ok),
        .p_avail      (p_avail),
        .p_hdr_ok     (p_hdr_ok),
        .np_avail     (np_avail),
        .np_hdr_ok    (np_hdr_ok),
        .cpl_drain    (cpl_drain),
        .post_drain   (post_drain),
        .np_drain     (np_drain),
        .drain_cred   (drain_cred),
        .rcvd_ack     (rcvd_ack),
        .rcvd_ackd    (rcvd_ackd),
        .rcvd_nak     (rcvd_nak),
        .rcvd_nakd    (rcvd_nakd),
        .tlp_req      (tlp_req),
        .tlp_grant    (tlp_grant),
        .tlp_adv      (tlp_adv),
        .tlp_sym_a    (tlp_sym_a),
        .tlp_k_a      (tlp_k_a),
        .tlp_sym_b    (tlp_sym_b),
        .tlp_k_b      (tlp_k_b),
        .tlp_last     (tlp_last),
        .tlp_tag      (tlp_tag),
        .stat_tx_tlp  (stat_tx_tlp),
        .stat_tx_replay(stat_tx_replay)
    );

    integer errors = 0;
    task fail(input [319:0] msg);
        begin
            errors = errors + 1;
            $display("[%0t] FAIL: %0s", $time, msg);
        end
    endtask

    // ---- 发送帧字节监视 (按 dl_top/frame_enc 消费语义采样) ----
    reg [7:0]  cur_f [0:35];
    reg [7:0]  last_f [0:35];
    reg [7:0]  ref_f [0:35];
    reg [7:0]  refA_f [0:35];
    integer    cur_n = 0;
    integer    last_n = 0;
    integer    ref_n = 0;
    integer    refA_n = 0;
    integer    frame_done = 0;
    integer    mi;

    always @(posedge clk) begin
        if (rst_n && tlp_req && tlp_grant && tlp_adv && tlp_last) begin
            last_n = cur_n * 2;
            for (mi = 0; mi < 36; mi = mi + 1)
                last_f[mi] = (mi < last_n) ? cur_f[mi] : 8'h00;
            cur_n = 0;
            frame_done = frame_done + 1;
        end else if (rst_n && tlp_req && tlp_grant &&
                     !(tlp_adv && tlp_last)) begin
            cur_f[2*cur_n]   = tlp_sym_a;
            cur_f[2*cur_n+1] = tlp_sym_b;
            cur_n = cur_n + 1;
        end
    end

    // ---- 周期精确事件监视 (4ns = 0.5 ST, 8ns = 1 拍 = 2 ST) ----
    time    ev_xfer_time = 0, ev_last_sym_time = 0;
    time    ev_first_sym_time = 0, ev_rpgo_time = 0;
    integer ev_xfer_cnt = 0, ev_rpgo_cnt = 0, ev_first_sym_cnt = 0;
    reg     ev_xfer_was_rpfirst = 1'b0;
    always @(posedge clk) begin
        if (rst_n) begin
            if (tlp_req && tlp_grant) begin
                if (!tlp_adv) begin
                    ev_first_sym_time = $time;
                    ev_first_sym_cnt  = ev_first_sym_cnt + 1;
                end
                if (tlp_adv && (dut.bidx_eff == dut.last_beat[4:0])) begin
                    ev_last_sym_time = $time;
                end
            end
            if (dut.xfer_last) begin
                ev_xfer_time       = $time;
                ev_xfer_cnt        = ev_xfer_cnt + 1;
                ev_xfer_was_rpfirst = dut.rp_first;
            end
            if (dut.rp_go) begin
                ev_rpgo_time = $time;
                ev_rpgo_cnt  = ev_rpgo_cnt + 1;
            end
        end
    end

    // drain 统计
    integer cpl_cnt = 0, post_cnt = 0, np_cnt = 0;
    reg [3:0] last_cred = 0;
    always @(posedge clk) begin
        if (rst_n) begin
            if (cpl_drain)  begin cpl_cnt  = cpl_cnt + 1;  last_cred = drain_cred; end
            if (post_drain) begin post_cnt = post_cnt + 1; last_cred = drain_cred; end
            if (np_drain)   begin np_cnt   = np_cnt + 1;   last_cred = drain_cred; end
        end
    end

    task wait_frame(input integer target, input integer to);
        integer kk;
        reg ok;
        begin
            ok = 1'b0;
            for (kk = 0; kk < to; kk = kk + 1) begin
                @(negedge clk);
                if (frame_done >= target) begin ok = 1'b1; kk = to; end
            end
            if (!ok) fail("timeout waiting frame_done");
        end
    endtask

    task wait_replays(input [15:0] target, input integer to);
        integer kk;
        reg ok;
        begin
            ok = 1'b0;
            for (kk = 0; kk < to; kk = kk + 1) begin
                @(negedge clk);
                if (stat_tx_replay >= target) begin ok = 1'b1; kk = to; end
            end
            if (!ok) fail("timeout waiting stat_tx_replay");
        end
    endtask

    task wait_rpgo(input integer target, input integer to);
        integer kk;
        reg ok;
        begin
            ok = 1'b0;
            for (kk = 0; kk < to; kk = kk + 1) begin
                @(negedge clk);
                if (ev_rpgo_cnt >= target) begin ok = 1'b1; kk = to; end
            end
            if (!ok) fail("timeout waiting rp_go event");
        end
    endtask

    task wait_first_sym(input integer target, input integer to);
        integer kk;
        reg ok;
        begin
            ok = 1'b0;
            for (kk = 0; kk < to; kk = kk + 1) begin
                @(negedge clk);
                if (ev_first_sym_cnt >= target) begin ok = 1'b1; kk = to; end
            end
            if (!ok) fail("timeout waiting first-symbol event");
        end
    endtask

    task send_ack(input [11:0] seq);
        begin
            @(negedge clk);
            rcvd_ack = 1'b1; rcvd_ackd = seq;
            @(negedge clk);
            rcvd_ack = 1'b0;
        end
    endtask

    time t_ack;
    task ack_now(input [11:0] seq);
        begin
            @(negedge clk);
            rcvd_ack = 1'b1; rcvd_ackd = seq;
            @(posedge clk);
            t_ack = $time;
            @(negedge clk);
            rcvd_ack = 1'b0;
        end
    endtask

    task send_nak(input [11:0] seq);
        begin
            @(negedge clk);
            rcvd_nak = 1'b1; rcvd_nakd = seq;
            @(negedge clk);
            rcvd_nak = 1'b0;
        end
    endtask

    reg [95:0] hdr_const;
    reg [127:0] data_const;
    integer i;
    integer base_frame, base_replay, base_tlp;
    integer n0, n1, n2;
    integer bx, br, bf;
    integer kk, frz;
    integer lat_cycles, lat_st;
    time t_xfer, t_last_sym, t_rpgo, t_repfirst;
    time t_XA, t_R1, t_fB, t_RB, t_R2;

    task save_ref;
        begin
            ref_n = last_n;
            for (i = 0; i < 36; i = i + 1) ref_f[i] = last_f[i];
        end
    endtask

    task check_ref;
        begin
            if (last_n != ref_n) fail("replay length differs from first tx");
            for (i = 0; i < 36; i = i + 1) begin
                if (i < ref_n && last_f[i] != ref_f[i])
                    fail("replay bytes differ from first tx");
            end
        end
    endtask

    task save_ref_a;
        begin
            refA_n = last_n;
            for (i = 0; i < 36; i = i + 1) refA_f[i] = last_f[i];
        end
    endtask

    task check_ref_a;
        begin
            if (last_n != refA_n) fail("replay length differs from refA");
            for (i = 0; i < 36; i = i + 1) begin
                if (i < refA_n && last_f[i] != refA_f[i])
                    fail("replay bytes differ from refA");
            end
        end
    endtask

    task load_tlp(input [1:0] typ, input [2:0] ndw);
        begin
            @(negedge clk);
            while (!ld_rdy) @(negedge clk);
            ld_type = typ;
            ld_ndw  = ndw;
            ld_hdr  = hdr_const;
            ld_data = data_const;
            ld_vld  = 1'b1;
            @(negedge clk);
            ld_vld  = 1'b0;
        end
    endtask

    task check_saved_frame(input [11:0] seq, input [2:0] ndw);
        integer len;
        begin
            len = 20 + 4*ndw;
            if (last_n != len) fail("frame byte length mismatch");
            if (last_f[0] != 8'hFB) fail("STP token mismatch");
            if (last_f[1] != 8'h00) fail("seq high mismatch");
            if (last_f[2] != seq[7:0]) fail("seq low mismatch");
            if (last_f[3] != 8'hCC || last_f[4] != 8'hBB ||
                last_f[5] != 8'hAA || last_f[6] != 8'h99 ||
                last_f[7] != 8'h88 || last_f[8] != 8'h77 ||
                last_f[9] != 8'h66 || last_f[10] != 8'h55 ||
                last_f[11] != 8'h44 || last_f[12] != 8'h33 ||
                last_f[13] != 8'h22 || last_f[14] != 8'h11)
                fail("header bytes mismatch");
            for (i = 0; i < 4*ndw; i = i + 1) begin
                if (last_f[15+i] != data_const[i*8 +: 8])
                    fail("data byte mismatch");
            end
            if (last_f[len-1] != 8'hFD) fail("END token mismatch");
        end
    endtask

    initial begin
        hdr_const  = 96'h11_22_33_44_55_66_77_88_99_AA_BB_CC;
        data_const = 128'hD7_D6_D5_D4_D3_D2_D1_D0_CF_CE_CD_CC_CB_CA_C9_C8;
        $display("==== tb_dl_tx: replay/ack/nak/timeout + cycle-accurate timer ====");

        repeat (4) @(negedge clk);
        rst_n = 1'b1;
        repeat (3) @(negedge clk);

        // ---- 1) 加载 seq0 Cpl ndw=1: drain_cred=1, 帧字节结构 ----
        base_frame = frame_done; base_replay = stat_tx_replay;
        n0 = cpl_cnt; base_tlp = stat_tx_tlp;
        ld_type = 2'd0; ld_ndw = 3'd1;
        // 先验证信用门控: cpl_hdr_ok=0 时 ld_rdy=0
        cpl_hdr_ok = 1'b0;
        @(negedge clk);
        if (ld_rdy !== 1'b0) fail("ld_rdy must be 0 with cpl_hdr_ok=0");
        cpl_hdr_ok = 1'b1; cpl_avail = 12'd0;
        @(negedge clk);
        if (ld_rdy !== 1'b0) fail("ld_rdy must be 0 with cpl_avail=0, ndw=1");
        cpl_avail = 12'hFFF;
        load_tlp(2'd0, 3'd1);
        @(negedge clk);
        if (cpl_cnt != n0 + 1) fail("cpl_drain pulse count != 1");
        if (last_cred != 4'd1) fail("drain_cred must be 1 for ndw=1");
        wait_frame(base_frame + 1, 100);
        if (stat_tx_tlp != base_tlp + 1) fail("stat_tx_tlp did not increment");
        check_saved_frame(12'd0, 3'd1);
        save_ref;

        // ---- 2) 不 ACK -> 超时重放, 重放帧逐字节一致 ----
        wait_replays(base_replay + 1, 650);
        wait_frame(base_frame + 2, 200);
        check_ref;
        if (stat_tx_tlp != base_tlp + 1) fail("stat_tx_tlp changed on replay");
        // 未 ACK 时继续重放 (窗口仍在), 但收到合法 ACK 后停止
        base_replay = stat_tx_replay;
        send_ack(12'd0);
        @(negedge clk);
        if (dut.unack_cnt != 2'd0) fail("unack_cnt not cleared by ACK");
        if (dut.rep_vld != 4'd0) fail("rep_vld not cleared by ACK");
        repeat (560) @(negedge clk);
        if (stat_tx_replay != base_replay) fail("unexpected replay after ACK");
        if (ld_rdy !== 1'b1) fail("ld_rdy should be 1 after ACK");

        // 陈旧/越界 ACK 应被忽略
        send_ack(12'd5);                    // 窗口为 0, 不应推进
        @(negedge clk);
        if (dut.last_ackd != 12'd0) fail("stale ACK changed last_ackd");
        if (dut.unack_cnt != 2'd0) fail("stale ACK changed unack_cnt");

        // ---- 3) seq1 NP ndw=0 : drain_cred=0; NAK 立即重放 ----
        n1 = np_cnt; base_frame = frame_done; base_tlp = stat_tx_tlp;
        base_replay = stat_tx_replay;
        load_tlp(2'd2, 3'd0);
        @(negedge clk);
        if (np_cnt != n1 + 1) fail("np_drain pulse count != 1");
        if (last_cred != 4'd0) fail("drain_cred must be 0 for ndw=0");
        wait_frame(base_frame + 1, 100);
        if (stat_tx_tlp != base_tlp + 1) fail("seq1 stat_tx_tlp mismatch");
        if (last_f[2] != 8'd1) fail("seq1 sequence byte mismatch");
        save_ref;
        // NAKD = last_ackd (0) -> 从 seq1 立即重放
        send_nak(12'd0);
        wait_replays(base_replay + 1, 30);   // 立即重放, 不等 512 拍超时
        wait_frame(base_frame + 2, 150);
        check_ref;
        send_ack(12'd1);
        @(negedge clk);
        if (dut.unack_cnt != 2'd0) fail("seq1 ACK failed");
        base_replay = stat_tx_replay;
        repeat (560) @(negedge clk);
        if (stat_tx_replay != base_replay) fail("replay after seq1 ACK");
        // 陈旧 NAK (指向已确认窗口外) 忽略
        send_nak(12'd0);
        repeat (10) @(negedge clk);
        if (stat_tx_replay != base_replay) fail("stale NAK triggered replay");

        // ---- 4) seq2/seq3 Posted: 累计 ACK(seq3) 一次释放 2 帧 ----
        base_frame = frame_done; base_tlp = stat_tx_tlp;
        n2 = post_cnt;
        load_tlp(2'd1, 3'd4);
        @(negedge clk);
        if (post_cnt != n2 + 1) fail("post_drain pulse count != 1");
        if (last_cred != 4'd1) fail("drain_cred must be 1 for ndw=4");
        wait_frame(base_frame + 1, 100);
        if (last_f[2] != 8'd2) fail("seq2 mismatch");
        // 第二帧
        load_tlp(2'd1, 3'd1);
        wait_frame(base_frame + 2, 100);
        if (last_f[2] != 8'd3) fail("seq3 mismatch");
        if (stat_tx_tlp != base_tlp + 2) fail("seq2/3 stat_tx_tlp mismatch");
        @(negedge clk);
        if (dut.unack_cnt != 2'd2) fail("unack_cnt should be 2");
        if (ld_rdy !== 1'b0) fail("ld_rdy must be 0 when unack_cnt=2");
        send_ack(12'd3);                    // 累计前进 2
        @(negedge clk);
        if (dut.unack_cnt != 2'd0) fail("cumulative ACK failed");
        if (dut.rep_vld != 4'd0) fail("cumulative ACK did not clear both slots");
        if (dut.last_ackd != 12'd3) fail("cumulative ACK last_ackd mismatch");
        base_replay = stat_tx_replay;
        repeat (560) @(negedge clk);
        if (stat_tx_replay != base_replay) fail("unexpected replay after cumulative ACK");

        // ---- 5) 重放中收到累计 ACK: 停止后续未确认帧重放 ----
        base_frame = frame_done; base_tlp = stat_tx_tlp; base_replay = stat_tx_replay;
        load_tlp(2'd1, 3'd1);               // seq4
        wait_frame(base_frame + 1, 100);
        if (last_f[2] != 8'd4) fail("seq4 mismatch");
        load_tlp(2'd1, 3'd1);               // seq5
        wait_frame(base_frame + 2, 100);
        if (last_f[2] != 8'd5) fail("seq5 mismatch");
        // NAKD=3 -> 从 seq4 开始重放
        send_nak(12'd3);
        wait_replays(base_replay + 1, 30);
        // 等第一帧重放开始传输 (streaming) 后, ACK seq5 累计确认两帧
        while (!(dut.replaying && dut.streaming)) @(negedge clk);
        send_ack(12'd5);
        @(negedge clk);
        if (dut.unack_cnt != 2'd0 || dut.rep_vld != 4'd0)
            fail("ACK during replay did not clear window");
        // 第一帧重放已启动会发完, 但不应再重放 seq5
        wait_frame(base_frame + 3, 200);    // 重放 seq4 完成
        repeat (560) @(negedge clk);
        if (frame_done != base_frame + 3)
            fail("ACK during replay did not stop remaining replay frames");
        if (stat_tx_tlp != base_tlp + 2) fail("stat_tx_tlp changed during replay");

        // ---- 6) 序号继续前进 (seq6), 并验证 ndw=0 数据信用不耗 ----
        base_frame = frame_done; base_tlp = stat_tx_tlp;
        load_tlp(2'd0, 3'd0);
        wait_frame(base_frame + 1, 100);
        if (last_f[2] != 8'd6) fail("seq6 mismatch (seq did not wrap correctly)");
        send_ack(12'd6);
        @(negedge clk);
        if (dut.unack_cnt != 2'd0) fail("seq6 ACK failed");

        // ---- 7) 4DW 无载荷头 TLP (ndw=1 含第4头DW, hdr[5]=1): 不耗 Data 信用 ----
        hdr_const  = 96'h11_22_33_44_55_66_77_88_99_AA_BB_20; // byte0=0x20: 4DW no-data
        data_const = 128'h0000_0000_0000_0000_0000_0000_DEAD_BEEF; // 第4头DW
        base_frame = frame_done; base_tlp = stat_tx_tlp;
        n0 = cpl_cnt;
        cpl_avail = 12'd0;                  // 无 Data 信用也必须可加载
        @(negedge clk);
        if (ld_rdy !== 1'b1) fail("4DW no-data: ld_rdy must be 1 with cpl_avail=0");
        load_tlp(2'd0, 3'd1);
        @(negedge clk);
        if (cpl_cnt != n0 + 1) fail("4DW no-data: cpl_drain pulse count != 1");
        if (last_cred != 4'd0) fail("4DW no-data must consume 0 Data credits");
        wait_frame(base_frame + 1, 100);
        if (stat_tx_tlp != base_tlp + 1) fail("4DW no-data stat_tx_tlp mismatch");
        if (last_f[2] != 8'd7) fail("seq7 mismatch");
        if (last_n != 24) fail("4DW no-data frame length != 24 (3DW hdr + 1 DW + LCRC)");
        send_ack(12'd7);
        @(negedge clk);
        if (dut.unack_cnt != 2'd0) fail("seq7 ACK failed");
        cpl_avail  = 12'hFFF;
        hdr_const  = 96'h11_22_33_44_55_66_77_88_99_AA_BB_CC;
        data_const = 128'hD7_D6_D5_D4_D3_D2_D1_D0_CF_CE_CD_CC_CB_CA_C9_C8;

        // ---- 8) 默认 REPLAY_TO=512: 帧末起计时, 周期精确超时与窗口 ----
        $display("==== T8 default REPLAY_TO=512 / last-symbol start / window ====");
        if (dut.REPLAY_TO !== 16'd512) fail("T8 REPLAY_TO default != 512");
        repeat (5) @(negedge clk);
        base_frame = frame_done; base_replay = stat_tx_replay; base_tlp = stat_tx_tlp;
        bx = ev_xfer_cnt; br = ev_rpgo_cnt; bf = ev_first_sym_cnt;
        load_tlp(2'd1, 3'd1);               // seq8 Posted 1DW (12 beats)
        wait_first_sym(bf + 1, 200);
        @(negedge clk);
        if (dut.rp_run !== 1'b0 || dut.rp_timer !== 16'd0)
            fail("T8 timer running before TLP last symbol");
        wait_frame(base_frame + 1, 100);
        // 在 xfer_last 拍后立即: timer=0, rp_run=1
        if (dut.rp_run !== 1'b1 || dut.rp_timer !== 16'd0)
            fail("T8 timer not started at TLP end");
        if (stat_tx_tlp != base_tlp + 1) fail("T8 stat_tx_tlp mismatch");
        if (last_f[2] != 8'd8) fail("T8 seq8 mismatch");
        save_ref;
        t_last_sym = ev_last_sym_time;
        t_xfer     = ev_xfer_time;
        wait_rpgo(br + 1, 650);
        t_rpgo = ev_rpgo_time;
        if ((t_rpgo - t_xfer) != (513*8))
            fail("T8 timeout edge not xfer_last+513");
        wait_first_sym(bf + 2, 60);
        t_repfirst = ev_first_sym_time;
        lat_cycles = (t_repfirst - t_last_sym) / 8;
        lat_st     = (t_repfirst - t_last_sym) / 4;
        $display("  [T8] xfer->rpgo=%0d cyc, last_sym->replay_first=%0d cyc = %0d ST (window 711..1422)",
                 (t_rpgo - t_xfer)/8, lat_cycles, lat_st);
        if (lat_cycles != 534) fail("T8 replay first symbol not last_sym+534");
        if (lat_st < 711 || lat_st > 1422) fail("T8 replay latency outside Table 3-4 window");
        wait_frame(base_frame + 2, 200);
        check_ref;
        if (stat_tx_replay != base_replay + 1) fail("T8 stat_tx_replay mismatch");
        if (stat_tx_tlp != base_tlp + 1) fail("T8 stat_tx_tlp changed on replay");
        send_ack(12'd8);
        @(negedge clk);
        if (dut.unack_cnt != 2'd0 || dut.rep_vld != 4'd0) fail("T8 ACK8 failed");
        base_replay = stat_tx_replay;
        repeat (560) @(negedge clk);
        if (stat_tx_replay != base_replay) fail("T8 unexpected replay after ACK8");

        // ---- 9) Recovery 冻结 / 退出恢复 ----
        $display("==== T9 REPLAY_TIMER freeze during Recovery / resume ====");
        repeat (10) @(negedge clk);
        base_frame = frame_done; base_replay = stat_tx_replay;
        bx = ev_xfer_cnt; br = ev_rpgo_cnt; bf = ev_first_sym_cnt;
        load_tlp(2'd1, 3'd1);               // seq9
        wait_frame(base_frame + 1, 100);
        t_last_sym = ev_last_sym_time;
        t_xfer     = ev_xfer_time;
        if (last_f[2] != 8'd9) fail("T9 seq9 mismatch");
        save_ref;
        for (kk = 0; kk < 700; kk = kk + 1) begin
            @(negedge clk);
            if (dut.rp_timer >= 16'd60) kk = 700;
        end
        if (dut.rp_timer !== 16'd60) fail("T9 timer did not reach 60");
        frz = dut.rp_timer;
        in_recovery = 1'b1;
        for (kk = 0; kk < 80; kk = kk + 1) begin
            @(negedge clk);
            if (dut.rp_timer !== frz[15:0]) fail("T9 timer advanced during Recovery");
            if (dut.rp_run !== 1'b1) fail("T9 rp_run not held during Recovery");
            if (dut.tlp_req !== 1'b0 || dut.streaming !== 1'b0 || dut.replaying !== 1'b0)
                fail("T9 TX not quiesced during Recovery");
        end
        in_recovery = 1'b0;
        wait_rpgo(br + 1, 650);
        t_rpgo = ev_rpgo_time;
        $display("  [T9] xfer->rpgo=%0d cyc (base 513 + freeze 80)", (t_rpgo - t_xfer)/8);
        if ((t_rpgo - t_xfer) != ((513 + 80)*8))
            fail("T9 timeout not delayed by exactly Recovery cycles");
        wait_first_sym(bf + 2, 60);
        t_repfirst = ev_first_sym_time;
        lat_st = (t_repfirst - t_last_sym) / 4;
        $display("  [T9] last_sym->replay_first=%0d ST (base 1068 + Recovery 160)",
                 lat_st);
        if ((t_repfirst - t_last_sym) != ((534 + 80)*8))
            fail("T9 replay first symbol latency wrong");
        if (lat_st > 1422) fail("T9 window exceeded with 80-cycle Recovery");
        wait_frame(base_frame + 2, 200);
        check_ref;
        if (stat_tx_replay != base_replay + 1) fail("T9 stat_tx_replay mismatch");
        send_ack(12'd9);
        @(negedge clk);
        if (dut.unack_cnt != 2'd0 || dut.rep_vld != 4'd0) fail("T9 ACK9 failed");
        base_replay = stat_tx_replay;
        repeat (560) @(negedge clk);
        if (stat_tx_replay != base_replay) fail("T9 unexpected replay after ACK9");

        // ---- 10) ACK 确认部分未确认帧: 计时从 ACK 重新起算 ----
        $display("==== T10 partial ACK restarts REPLAY_TIMER; replay remaining only ====");
        repeat (10) @(negedge clk);
        base_frame = frame_done; base_replay = stat_tx_replay;
        bx = ev_xfer_cnt; br = ev_rpgo_cnt; bf = ev_first_sym_cnt;
        load_tlp(2'd1, 3'd1);               // seq10
        wait_frame(base_frame + 1, 100);
        if (last_f[2] != 8'd10) fail("T10 seq10 mismatch");
        load_tlp(2'd1, 3'd1);               // seq11
        wait_frame(base_frame + 2, 100);
        if (last_f[2] != 8'd11) fail("T10 seq11 mismatch");
        save_ref;                           // seq11 ref
        @(negedge clk);
        if (dut.unack_cnt !== 2'd2) fail("T10 unack_cnt != 2");
        if (ld_rdy !== 1'b0) fail("T10 ld_rdy must be 0 at unack_cnt=2");
        repeat (80) @(negedge clk);
        ack_now(12'd10);
        if (dut.unack_cnt !== 2'd1) fail("T10 partial ACK unack_cnt != 1");
        if (dut.last_ackd !== 12'd10) fail("T10 last_ackd != 10");
        if (dut.rep_vld !== 4'b1000) fail("T10 partial ACK rep_vld != 1000");
        if (dut.rp_timer !== 16'd0) fail("T10 timer not reset by partial ACK");
        if (dut.rp_run !== 1'b1) fail("T10 timer not restarted by partial ACK");
        br = ev_rpgo_cnt;
        wait_rpgo(br + 1, 650);
        t_rpgo = ev_rpgo_time;
        $display("  [T10] ack->rpgo=%0d cyc", (t_rpgo - t_ack)/8);
        if ((t_rpgo - t_ack) != (513*8)) fail("T10 timeout not ACK+513");
        // 仅应重放 seq11
        wait_frame(base_frame + 3, 200);
        if (last_f[2] != 8'd11) fail("T10 replay first frame not seq11");
        check_ref;
        if (stat_tx_replay != base_replay + 1) fail("T10 stat_tx_replay mismatch");
        send_ack(12'd11);
        @(negedge clk);
        if (dut.unack_cnt !== 2'd0 || dut.rep_vld !== 4'b0000) fail("T10 ACK11 failed");
        repeat (560) @(negedge clk);
        if (frame_done != base_frame + 3) fail("T10 extra frame after seq11 ACK");
        if (stat_tx_replay != base_replay + 1) fail("T10 extra replay after seq11 ACK");

        // ---- 11) 多帧重放时序 + 重放首帧末符号重置 + 重放中 ACK ----
        $display("==== T11 multi-frame replay timing / rp_first restart / ACK during replay ====");
        repeat (10) @(negedge clk);
        base_frame = frame_done; base_replay = stat_tx_replay;
        bx = ev_xfer_cnt; br = ev_rpgo_cnt; bf = ev_first_sym_cnt;
        load_tlp(2'd1, 3'd1);               // seq12 = A
        wait_frame(base_frame + 1, 100);
        t_XA = ev_xfer_time;
        if (last_f[2] != 8'd12) fail("T11 seq12 mismatch");
        save_ref_a;
        load_tlp(2'd1, 3'd1);               // seq13 = B
        wait_frame(base_frame + 2, 100);
        if (last_f[2] != 8'd13) fail("T11 seq13 mismatch");
        save_ref;                           // B ref
        if (dut.unack_cnt !== 2'd2) fail("T11 unack_cnt != 2");
        // 首个超时应从 A 的末符号起算 (B 末符号不重置已在运行的计时)
        wait_rpgo(br + 1, 650);
        t_rpgo = ev_rpgo_time;
        $display("  [T11] first timeout from A xfer=%0d cyc", (t_rpgo - t_XA)/8);
        if ((t_rpgo - t_XA) != (513*8)) fail("T11 first timeout not from A end");
        // 重放帧1 = A, 其末符号应重置/重启计时 (rp_first)
        wait_frame(base_frame + 3, 200);
        t_R1 = ev_xfer_time;
        if (last_f[2] != 8'd12) fail("T11 replay#1 frame1 not A");
        check_ref_a;
        if (ev_xfer_was_rpfirst !== 1'b1) fail("T11 replay#1 frame1 rp_first not set");
        if (dut.rp_timer !== 16'd0 || dut.rp_run !== 1'b1)
            fail("T11 timer not reset/restarted at replay first frame end");
        // 重放帧2 = B: W_LD 19 拍 + 1 拍首符号, 期间计时继续
        wait_first_sym(bf + 4, 60);
        t_fB = ev_first_sym_time;
        $display("  [T11] replay frame A end -> frame B first sym=%0d cyc (W_LD=19+1)",
                 (t_fB - t_R1)/8);
        if ((t_fB - t_R1) != (20*8)) fail("T11 W_LD gap not 20 cycles");
        if (dut.rp_timer !== 16'd20) fail("T11 timer not counting through W_LD");
        wait_frame(base_frame + 4, 200);
        t_RB = ev_xfer_time;
        if (last_f[2] != 8'd13) fail("T11 replay#1 frame2 not B");
        check_ref;
        if (ev_xfer_was_rpfirst !== 1'b0) fail("T11 second replay frame flagged rp_first");
        if (dut.replaying !== 1'b0) fail("T11 replaying not cleared after replay#1");
        if (dut.rp_timer == 16'd0) fail("T11 timer reset at second replay frame end");
        // 下一超时应从 R1 起算, 而非从 B 末符号
        br = ev_rpgo_cnt;
        wait_rpgo(br + 1, 650);
        t_rpgo = ev_rpgo_time;
        $display("  [T11] replay#2 timeout from R1=%0d cyc (B end=%0d cyc)",
                 (t_rpgo - t_R1)/8, (t_RB - t_R1)/8);
        if ((t_rpgo - t_R1) != (513*8)) fail("T11 replay#2 timeout not R1+513");
        // 重放#2 中 A 正在发送时部分 ACK seq12: 计时重启, 当前 A 发完后继续 B
        while (!(dut.replaying && dut.streaming && (dut.cur_seq == 12'd12)))
            @(negedge clk);
        ack_now(12'd12);
        if (dut.unack_cnt !== 2'd1) fail("T11 ACK12 during replay unack_cnt != 1");
        if (dut.last_ackd !== 12'd12) fail("T11 ACK12 during replay last_ackd != 12");
        if (dut.rep_vld !== 4'b0010) fail("T11 ACK12 rep_vld != 0010");
        if (dut.rp_timer !== 16'd0) fail("T11 timer not reset by partial ACK in replay");
        if (dut.rp_run !== 1'b1) fail("T11 timer not restarted by partial ACK in replay");
        wait_frame(base_frame + 5, 200);
        t_R2 = ev_xfer_time;
        if (last_f[2] != 8'd12) fail("T11 replay#2 frame1 not A");
        check_ref_a;
        if (ev_xfer_was_rpfirst !== 1'b1) fail("T11 replay#2 frame1 rp_first not set");
        if (dut.rp_timer !== 16'd0 || dut.rp_run !== 1'b1)
            fail("T11 timer not reset at replay#2 frame1 end");
        wait_frame(base_frame + 6, 200);
        if (last_f[2] != 8'd13) fail("T11 replay#2 frame2 not B");
        check_ref;
        if (ev_xfer_was_rpfirst !== 1'b0) fail("T11 replay#2 frame2 flagged rp_first");
        // 重放#3 应从 R2+513 超时, 且仅重放 B (seq13)
        br = ev_rpgo_cnt;
        wait_rpgo(br + 1, 650);
        t_rpgo = ev_rpgo_time;
        $display("  [T11] replay#3 timeout from R2=%0d cyc", (t_rpgo - t_R2)/8);
        if ((t_rpgo - t_R2) != (513*8)) fail("T11 replay#3 timeout not R2+513");
        wait_frame(base_frame + 7, 200);
        if (last_f[2] != 8'd13) fail("T11 replay#3 frame not B only");
        check_ref;
        if (dut.replaying !== 1'b0) fail("T11 replay#3 did not end after B");
        repeat (30) @(negedge clk);
        if (frame_done != base_frame + 7) fail("T11 replay#3 replayed extra frame");
        if (stat_tx_replay != base_replay + 3) fail("T11 total replay count != 3");
        send_ack(12'd13);
        @(negedge clk);
        if (dut.unack_cnt !== 2'd0 || dut.rep_vld !== 4'b0000) fail("T11 ACK13 failed");
        base_replay = stat_tx_replay;
        repeat (560) @(negedge clk);
        if (frame_done != base_frame + 7) fail("T11 extra frame after ACK13");
        if (stat_tx_replay != base_replay) fail("T11 extra replay after ACK13");

        repeat (5) @(negedge clk);
        if (errors == 0)
            $display("SIM_RESULT: PASS dl_tx_replay (timeout/NAK/cumulative-ACK/mid-replay-ACK/REPLAY_TIMER)");
        else
            $display("SIM_RESULT: FAIL dl_tx_replay (%0d errors)", errors);
        $finish;
    end

    initial begin
        #800_000;
        $display("SIM_RESULT: FAIL dl_tx_replay timeout");
        $finish;
    end
endmodule
