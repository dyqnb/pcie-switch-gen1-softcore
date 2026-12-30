`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// tb_dl_fc.v -- dl_fc 模块级单元测试
//
// 覆盖:
//   1) InitFC1 轮播 P/NP/Cpl 帧精确匹配 (CRC 预计算常量)
//   2) 收齐对端 InitFC1 -> InitFC2 轮播精确匹配
//   3) 收齐对端 InitFC2/UpdateFC -> dl_active=1
//   4) 对端有限信用解析: hdr_ok / data_avail
//   5) RP->US 信用消耗: cpl/post/np drain + drain_cred (ceil(ndw/4), 0 不耗)
//   6) TL 释放 rc_rel_* -> alloc 计数 + UpdateFC 帧编码校验 (P/NP/Cpl)
//   7) 三通道 UpdateFC 轮询 (不饿死低优先级通道)
//   8) in_recovery 期间 drain/release 仍记账, 恢复后补发 UpdateFC
//   9) 对端通告 0 = 无限信用 (hdr_ok 恒 1, avail=FFF), 连续消耗不阻塞
//  10) DL_Active 后周期 UpdateFC (~30us @125MHz) 自动补发
//-----------------------------------------------------------------------------
module tb_dl_fc;
    reg        clk = 1'b0;
    always #4 clk = ~clk;

    reg        rst_n = 1'b0;
    reg        link_up = 1'b0;
    reg        in_recovery = 1'b0;

    reg        rx_dllp_vld = 1'b0;
    reg [47:0] rx_dllp_data = 48'd0;

    reg        rc_rel_vld = 1'b0;
    reg [1:0]  rc_rel_ch = 2'd0;
    reg        rc_rel_has_data = 1'b0;
    reg [5:0]  rc_rel_ndw = 6'd0;

    reg        cpl_drain = 1'b0, drain_post = 1'b0, drain_np = 1'b0;
    reg [3:0]  drain_cred = 4'd0;
    wire [11:0] cpl_avail, p_avail, np_avail;
    wire        cpl_hdr_ok, p_hdr_ok, np_hdr_ok;

    wire        fc_req;
    wire        fc_grant = fc_req;
    reg         adv_m = 1'b0;
    wire        fc_adv = adv_m && fc_req;
    wire [7:0]  fc_sym_a, fc_sym_b;
    wire        fc_k_a, fc_k_b;
    wire        fc_last, fc_tag;

    wire        dl_active;
    wire [2:0]  fc_dbg_state;
    wire [7:0]  fc_dbg2;
    wire [7:0]  fc_txcnt;

    // ---- 模拟 dl_top + frame_enc 的单帧消费握手 ----
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) adv_m <= 1'b0;
        else        adv_m <= fc_req && !(adv_m && fc_last);
    end

    dl_fc dut (
        .clk          (clk),
        .rst_n        (rst_n),
        .link_up      (link_up),
        .in_recovery  (in_recovery),
        .rx_dllp_vld  (rx_dllp_vld),
        .rx_dllp_data (rx_dllp_data),
        .rc_rel_vld   (rc_rel_vld),
        .rc_rel_ch    (rc_rel_ch),
        .rc_rel_has_data(rc_rel_has_data),
        .rc_rel_ndw   (rc_rel_ndw),
        .cpl_drain    (cpl_drain),
        .cpl_avail    (cpl_avail),
        .cpl_hdr_ok   (cpl_hdr_ok),
        .drain_post   (drain_post),
        .p_avail      (p_avail),
        .p_hdr_ok     (p_hdr_ok),
        .drain_np     (drain_np),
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
        .fc_tag       (fc_tag),
        .dl_active    (dl_active),
        .fc_dbg_state (fc_dbg_state),
        .fc_dbg2      (fc_dbg2),
        .fc_txcnt     (fc_txcnt)
    );

    `include "dl_crc.vh"

    integer errors = 0;
    task fail(input [511:0] msg);
        begin
            errors = errors + 1;
            $display("[%0t] FAIL: %0s", $time, msg);
        end
    endtask

    function [47:0] mk_fc;
        input [7:0]  typ;
        input [7:0]  hdr;
        input [11:0] dat;
        reg [7:0] b1, b2, b3;
        begin
            b1 = {2'b00, hdr[7:2]};
            b2 = {hdr[1:0], 2'b00, dat[11:8]};
            b3 = dat[7:0];
            mk_fc = {crc16_dllp({b3, b2, b1, typ}), b3, b2, b1, typ};
        end
    endfunction

    task send_dllp(input [7:0] typ, input [7:0] hdr, input [11:0] dat);
        reg [47:0] fr;
        begin
            fr = mk_fc(typ, hdr, dat);
            @(negedge clk);
            rx_dllp_vld = 1'b1; rx_dllp_data = fr;
            @(negedge clk);
            rx_dllp_vld = 1'b0;
        end
    endtask

    // ---- 捕获发送 FC 帧 (按 4 拍符号组帧) ----
    reg [47:0] cap [0:511];
    integer    cap_cnt = 0;
    integer    bphase = 0;
    reg [7:0]  mb0, mb1, mb2, mb3, mb4, mb5;

    always @(posedge clk) begin
        if (!rst_n) begin
            bphase = 0;
        end else if (fc_req && !fc_adv && bphase == 0) begin
            if (fc_sym_a !== 8'h5C || fc_k_a !== 1'b1) fail("SDP token mismatch");
            mb0 = fc_sym_b;
            bphase = 1;
        end else if (fc_req && fc_adv && !fc_last) begin
            if (bphase == 1) begin
                mb1 = fc_sym_a; mb2 = fc_sym_b; bphase = 2;
            end else if (bphase == 2) begin
                mb3 = fc_sym_a; mb4 = fc_sym_b; bphase = 3;
            end else if (bphase == 3) begin
                mb5 = fc_sym_a;
                if (fc_sym_b !== 8'hFD || fc_k_b !== 1'b1) fail("END token mismatch");
                cap[cap_cnt] = {mb5, mb4, mb3, mb2, mb1, mb0};
                cap_cnt = cap_cnt + 1;
                bphase = 0;
            end else begin
                fail("capture phase desync");
            end
        end
    end

    task wait_cap(input integer target, input integer to);
        integer k;
        reg ok;
        begin
            ok = 1'b0;
            for (k = 0; k < to; k = k + 1) begin
                @(negedge clk);
                if (cap_cnt >= target) begin ok = 1'b1; k = to; end
            end
            if (!ok) fail("timeout waiting captured FC frame");
        end
    endtask

    task check_frame(input integer idx, input [47:0] exp, input [255:0] nm);
        begin
            if (cap[idx] !== exp) begin
                errors = errors + 1;
                $display("[%0t] FAIL %0s: got %012h exp %012h",
                         $time, nm, cap[idx], exp);
            end else begin
                $display("  ok %0s frame=%012h", nm, cap[idx]);
            end
        end
    endtask

    task pulse_drain(input [1:0] ch, input [3:0] cred);
        begin
            @(negedge clk);
            // ch 编码: 0=P 1=NP 2=Cpl
            cpl_drain  = (ch == 2'd2);
            drain_post = (ch == 2'd0);
            drain_np   = (ch == 2'd1);
            drain_cred = cred;
            @(negedge clk);
            cpl_drain = 1'b0; drain_post = 1'b0; drain_np = 1'b0; drain_cred = 4'd0;
        end
    endtask

    task pulse_rel(input [1:0] ch, input [5:0] ndw);
        begin
            @(negedge clk);
            rc_rel_vld = 1'b1;
            rc_rel_ch = ch;
            rc_rel_has_data = (ndw != 6'd0);
            rc_rel_ndw = ndw;
            @(negedge clk);
            rc_rel_vld = 1'b0; rc_rel_has_data = 1'b0; rc_rel_ndw = 6'd0;
        end
    endtask

    // 解析 UpdateFC 帧
    function [7:0] f_hdr8(input [47:0] f);
        begin f_hdr8 = {f[13:8], f[23:22]}; end
    endfunction
    function [11:0] f_dat(input [47:0] f);
        begin f_dat = {f[19:16], f[31:24]}; end
    endfunction

    task check_ufc(input integer idx, input [7:0] typ,
                   input [7:0] eh, input [11:0] ed, input [255:0] nm);
        begin
            if (cap[idx][7:0] !== typ) begin
                errors = errors + 1;
                $display("[%0t] FAIL %0s type got %02x exp %02x", $time, nm, cap[idx][7:0], typ);
            end else if (f_hdr8(cap[idx]) !== eh || f_dat(cap[idx]) !== ed) begin
                errors = errors + 1;
                $display("[%0t] FAIL %0s hdr/dat got %02x/%03x exp %02x/%03x",
                         $time, nm, f_hdr8(cap[idx]), f_dat(cap[idx]), eh, ed);
            end else begin
                $display("  ok %0s UpdateFC type=%02x hdr=%02x dat=%03x", nm, typ, eh, ed);
            end
        end
    endtask

    task do_reset;
        begin
            @(negedge clk);
            rst_n = 1'b0; link_up = 1'b0; in_recovery = 1'b0;
            rx_dllp_vld = 1'b0; rc_rel_vld = 1'b0;
            cpl_drain = 0; drain_post = 0; drain_np = 0; drain_cred = 0;
            cap_cnt = 0;
            repeat (6) @(negedge clk);
            rst_n = 1'b1;
            repeat (2) @(negedge clk);
        end
    endtask

    integer base, k, n0;
    reg [47:0] exp_fc;

    initial begin
        $display("==== tb_dl_fc: init/credit/updatefc/recovery/infinite ====");
        do_reset;

        // ---------------- 1) InitFC1 轮播 ----------------
        $display("[1] InitFC1 P/NP/Cpl 轮播帧");
        link_up = 1'b1;
        wait_cap(3, 2000);
        check_frame(0, 48'h9B77_0180_0040, "InitFC1-P");
        check_frame(1, 48'hDFB0_0100_0150, "InitFC1-NP");
        check_frame(2, 48'h54A1_0180_0060, "InitFC1-Cpl");
        if (dl_active !== 1'b0) fail("dl_active before InitFC2");

        // ---------------- 2) 对端 InitFC1 -> InitFC2 ----------------
        $display("[2] 收齐对端 InitFC1 -> InitFC2 轮播");
        base = cap_cnt;
        send_dllp(8'h40, 8'd4, 12'd4);   // P
        send_dllp(8'h50, 8'd4, 12'd4);   // NP
        send_dllp(8'h60, 8'd4, 12'd4);   // Cpl
        wait_cap(base + 3, 3000);
        check_frame(base + 0, 48'hE40D_0180_00C0, "InitFC2-P");
        check_frame(base + 1, 48'hA0CA_0100_01D0, "InitFC2-NP");
        check_frame(base + 2, 48'h2BDB_0180_00E0, "InitFC2-Cpl");
        if (dl_active !== 1'b0) fail("dl_active before peer InitFC2");

        // ---------------- 3) 对端 InitFC2 -> dl_active ----------------
        $display("[3] 收齐对端 InitFC2 -> dl_active");
        send_dllp(8'hC0, 8'd4, 12'd4);
        send_dllp(8'hD0, 8'd4, 12'd4);
        send_dllp(8'hE0, 8'd4, 12'd4);
        repeat (5) @(posedge clk);
        if (dl_active !== 1'b1) fail("dl_active not set after InitFC2 exchange");
        if (p_hdr_ok !== 1 || cpl_hdr_ok !== 1 || np_hdr_ok !== 1)
            fail("finite credits should be available after init");
        if (p_avail !== 12'd4 || cpl_avail !== 12'd4 || np_avail !== 12'd4)
            fail("advertised data credit mismatch (exp 4)");

        // ---------------- 4) 信用消耗 (含 drain_cred) ----------------
        $display("[4] RP->US 信用消耗: drain_cred 与 0 边界");
        pulse_drain(2'd2, 4'd1);         // Cpl: hdr-1, dat-1
        @(negedge clk);
        if (cpl_hdr_ok !== 1 || cpl_avail !== 12'd3) fail("cpl drain cred=1 mismatch");
        pulse_drain(2'd1, 4'd0);         // NP: hdr-1, dat-0
        @(negedge clk);
        if (np_hdr_ok !== 1 || np_avail !== 12'd4) fail("np drain cred=0 should not consume data");
        pulse_drain(2'd0, 4'd2);         // P: hdr-1, dat-2
        @(negedge clk);
        if (p_hdr_ok !== 1 || p_avail !== 12'd2) fail("p drain cred=2 mismatch");
        // Cpl 剩余 3 hdr / 3 dat -> 耗尽
        pulse_drain(2'd2, 4'd1);
        pulse_drain(2'd2, 4'd1);
        pulse_drain(2'd2, 4'd1);
        @(negedge clk);
        if (cpl_hdr_ok !== 0 || cpl_avail !== 12'd0)
            fail("cpl credits should be exhausted (hdr_ok=0, avail=0)");

        // ---------------- 5) TL 释放 -> UpdateFC 帧 ----------------
        $display("[5] rc_rel 释放 -> UpdateFC 编码 (P/NP/Cpl)");
        // 新复位重置 alloc 计数到初始通告值 P 2/1, NP 4/1, Cpl 2/1
        do_reset;
        link_up = 1'b1;
        wait_cap(3, 2000);
        send_dllp(8'h40, 8'd4, 12'd4);
        send_dllp(8'h50, 8'd4, 12'd4);
        send_dllp(8'h60, 8'd4, 12'd4);
        base = cap_cnt;
        wait_cap(base + 3, 3000);
        send_dllp(8'hC0, 8'd4, 12'd4);
        send_dllp(8'hD0, 8'd4, 12'd4);
        send_dllp(8'hE0, 8'd4, 12'd4);
        repeat (5) @(posedge clk);
        if (dl_active !== 1'b1) fail("re-init dl_active failed");

        base = cap_cnt;
        pulse_rel(2'd0, 6'd4);           // P: hdr+1 ->3, dat+ceil(4/4)=1 ->2
        wait_cap(base + 1, 2000);
        check_ufc(base, 8'h80, 8'd3, 12'd2, "UFC-P(ndw4)");

        base = cap_cnt;
        pulse_rel(2'd1, 6'd0);           // NP: hdr+1 ->5, dat 不变 1
        wait_cap(base + 1, 2000);
        check_ufc(base, 8'h90, 8'd5, 12'd1, "UFC-NP(no data)");

        base = cap_cnt;
        pulse_rel(2'd2, 6'd3);           // Cpl: hdr+1 ->3, dat+ceil(3/4)=1 ->2
        wait_cap(base + 1, 2000);
        check_ufc(base, 8'hA0, 8'd3, 12'd2, "UFC-Cpl(ndw3)");

        // ---------------- 6) 三通道轮询 ----------------
        $display("[6] 三通道同时 pending -> round-robin 顺序 P/NP/Cpl");
        base = cap_cnt;
        pulse_rel(2'd0, 6'd0);           // P hdr 4
        pulse_rel(2'd1, 6'd0);           // NP hdr 6
        pulse_rel(2'd2, 6'd0);           // Cpl hdr 4
        wait_cap(base + 3, 4000);
        check_ufc(base + 0, 8'h80, 8'd4, 12'd2, "RR step1 P");
        check_ufc(base + 1, 8'h90, 8'd6, 12'd1, "RR step2 NP");
        check_ufc(base + 2, 8'hA0, 8'd4, 12'd2, "RR step3 Cpl");

        // ---------------- 7) in_recovery 记账 ----------------
        $display("[7] in_recovery 期间 drain/release 记账, 恢复后补发");
        @(negedge clk); in_recovery = 1'b1;
        // 记录当前信用
        k = dut.p_con_h; n0 = dut.p_con_d;
        @(negedge clk);
        cpl_drain = 1'b0; drain_post = 1'b1; drain_cred = 4'd1;
        @(negedge clk);
        drain_post = 1'b0; drain_cred = 4'd0;
        rc_rel_vld = 1'b1; rc_rel_ch = 2'd0; rc_rel_has_data = 1'b0; rc_rel_ndw = 6'd0;
        @(negedge clk);
        rc_rel_vld = 1'b0;
        repeat (10) @(negedge clk);
        if (fc_req !== 1'b0) fail("fc_req asserted during in_recovery");
        if (dut.p_con_h !== k + 1) fail("drain_post not counted during in_recovery");
        if (dut.alloc_p_h !== 8'd5) fail("rc_rel P not counted during in_recovery");
        base = cap_cnt;
        @(negedge clk); in_recovery = 1'b0;
        wait_cap(base + 1, 2000);
        check_ufc(base, 8'h80, 8'd5, 12'd2, "UFC-P after recovery");

        // ---------------- 8) 周期 UpdateFC ----------------
        $display("[8] DL_Active 周期 UpdateFC (~30us)");
        // 等所有 pending 发完
        repeat (200) @(negedge clk);
        base = cap_cnt;
        wait_cap(base + 3, 10000);
        // 不要求严格顺序, 检查手上至少 P/NP/Cpl 三种类型
        begin : chk_periodic
            integer j, seen_p, seen_np, seen_c;
            seen_p = 0; seen_np = 0; seen_c = 0;
            for (j = base; j < cap_cnt; j = j + 1) begin
                if (cap[j][7:0] == 8'h80) seen_p = 1;
                if (cap[j][7:0] == 8'h90) seen_np = 1;
                if (cap[j][7:0] == 8'hA0) seen_c = 1;
            end
            if (!(seen_p && seen_np && seen_c))
                fail("periodic UpdateFC did not cover all 3 channels");
            else
                $display("  ok periodic UpdateFC seen P/NP/Cpl (+%0d frames)", cap_cnt - base);
        end

        // ---------------- 9) 对端 0 = 无限信用 ----------------
        $display("[9] 对端通告 hdr=0/dat=0 => 无限信用");
        do_reset;
        link_up = 1'b1;
        wait_cap(3, 2000);
        send_dllp(8'h40, 8'd0, 12'd0);
        send_dllp(8'h50, 8'd0, 12'd0);
        send_dllp(8'h60, 8'd0, 12'd0);
        base = cap_cnt;
        wait_cap(base + 3, 3000);
        send_dllp(8'hC0, 8'd0, 12'd0);
        send_dllp(8'hD0, 8'd0, 12'd0);
        send_dllp(8'hE0, 8'd0, 12'd0);
        repeat (5) @(posedge clk);
        if (dl_active !== 1'b1) fail("infinite-credit init failed");
        if (p_hdr_ok !== 1 || np_hdr_ok !== 1 || cpl_hdr_ok !== 1 ||
            p_avail !== 12'hFFF || np_avail !== 12'hFFF || cpl_avail !== 12'hFFF)
            fail("infinite credits not reflected on outputs");
        for (k = 0; k < 10; k = k + 1) begin
            pulse_drain(2'd0, 4'd1);
            pulse_drain(2'd1, 4'd1);
            pulse_drain(2'd2, 4'd1);
        end
        @(negedge clk);
        if (p_hdr_ok !== 1 || np_hdr_ok !== 1 || cpl_hdr_ok !== 1 ||
            p_avail !== 12'hFFF || np_avail !== 12'hFFF || cpl_avail !== 12'hFFF)
            fail("infinite credits changed after drains");

        repeat (5) @(negedge clk);
        if (errors == 0)
            $display("SIM_RESULT: PASS dl_fc (init/credits/updatefc-rr/recovery/infinite)");
        else
            $display("SIM_RESULT: FAIL dl_fc (%0d errors)", errors);
        $finish;
    end

    initial begin
        #2_000_000;
        $display("SIM_RESULT: FAIL dl_fc timeout");
        $finish;
    end
endmodule
