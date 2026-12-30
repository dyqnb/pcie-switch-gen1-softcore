`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// tb_np_tx.v -- dl_tx NP 发送单元测试 (v1.1)
//
// 覆盖 v1.1 新增/修改的行为:
//   1) NP 信用门控: np_avail=0 时 ld_rdy=0, 不得加载
//   2) NP 加载: np_drain 单拍脉冲, drain_cred = ceil(ndw/4)
//   3) Posted 仍走 post_drain, Cpl 仍走 cpl_drain (回归)
//   4) 加载/发送/ACK 释放后能继续加载下一条
//
// 不验证符号 mux 的字节顺序 (该逻辑 v1.0 未改动, 由 dl_test/gt_top 全栈覆盖)。
//-----------------------------------------------------------------------------
module tb_np_tx;

    reg        clk = 1'b0;
    always #4 clk = ~clk;

    reg        rst_n = 1'b0;

    reg        ld_vld  = 1'b0;
    reg [95:0] ld_hdr  = 96'd0;
    reg [127:0] ld_data = 128'd0;
    reg [2:0]  ld_ndw  = 3'd0;
    reg [1:0]  ld_type = 2'd0;
    wire       ld_rdy;

    reg [11:0] cpl_avail = 12'd0;
    reg [11:0] p_avail   = 12'd0;
    reg [11:0] np_avail  = 12'd0;
    reg        cpl_hdr_ok = 1'b1;
    reg        p_hdr_ok   = 1'b1;
    reg        np_hdr_ok  = 1'b1;
    wire       cpl_drain, post_drain, np_drain;
    wire [3:0] drain_cred;

    reg        rcvd_ack = 1'b0;
    reg [11:0] rcvd_ackd = 12'd0;
    reg        rcvd_nak = 1'b0;
    reg [11:0] rcvd_nakd = 12'd0;

    wire       tlp_req;
    wire       tlp_grant = tlp_req;
    wire       tlp_adv   = tlp_req;
    wire [7:0] tlp_sym_a, tlp_sym_b;
    wire       tlp_k_a, tlp_k_b, tlp_last, tlp_tag;
    wire [15:0] stat_tx_tlp, stat_tx_replay;

    dl_tx #(.REPLAY_TO(16'd400)) dut (
        .clk          (clk),
        .rst_n        (rst_n),
        .link_up      (1'b1),
        .in_recovery  (1'b0),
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

    task fail;
        input [255:0] msg;
        begin
            errors = errors + 1;
            $display("[%0t] FAIL: %0s", $time, msg);
        end
    endtask

    // 统计 drain 脉冲次数, 便于断言"只脉冲一次"
    integer np_d_cnt = 0, p_d_cnt = 0, cpl_d_cnt = 0;
    reg [3:0] np_d_cred = 4'd0, p_d_cred = 4'd0, cpl_d_cred = 4'd0;
    always @(posedge clk) begin
        if (rst_n) begin
            if (np_drain)  begin np_d_cnt  = np_d_cnt  + 1; np_d_cred  = drain_cred; end
            if (post_drain)begin p_d_cnt   = p_d_cnt   + 1; p_d_cred   = drain_cred; end
            if (cpl_drain) begin cpl_d_cnt = cpl_d_cnt + 1; cpl_d_cred = drain_cred; end
        end
    end

    task wait_tx_done(input integer prev, input integer to);
        integer k;
        reg ok;
        begin
            ok = 1'b0;
            for (k = 0; k < to; k = k + 1) begin
                @(negedge clk);
                if (stat_tx_tlp == prev + 1) begin ok = 1'b1; k = to; end
            end
            if (!ok) fail("timeout waiting stat_tx_tlp increment");
        end
    endtask

    task send_ack(input [11:0] seq);
        begin
            @(negedge clk);
            rcvd_ack  = 1'b1;
            rcvd_ackd = seq;
            @(negedge clk);
            rcvd_ack  = 1'b0;
        end
    endtask

    task load_one(input [1:0] typ, input [2:0] ndw);
        begin
            @(negedge clk);
            ld_type = typ;
            ld_ndw  = ndw;
            ld_hdr  = 96'h0000_0000_0100_0004_0A00_0000;  // 任意 3DW 头
            ld_data = 128'h1111_2222_3333_4444_5555_6666_7777_8888;
            ld_vld  = 1'b1;
            @(negedge clk);
            ld_vld  = 1'b0;
        end
    endtask

    // 指定头 byte0 (含 Fmt: bit6=has_data, bit5=4DW); 4DW 头时 ndw 含第4头DW
    task load_one_hdr(input [1:0] typ, input [2:0] ndw, input [7:0] b0);
        begin
            @(negedge clk);
            ld_type = typ;
            ld_ndw  = ndw;
            ld_hdr  = {88'h0, b0};
            ld_data = 128'h1111_2222_3333_4444_5555_6666_7777_8888;
            ld_vld  = 1'b1;
            @(negedge clk);
            ld_vld  = 1'b0;
        end
    endtask

    integer base;
    integer np0, p0, cpl0;

    initial begin
        $display("==== tb_np_tx: start ====");
        repeat (4) @(negedge clk);
        rst_n = 1'b1;
        repeat (3) @(negedge clk);

        // ---------------------------------------------------------------
        // 1) NP 无 Header 信用 / 有 Header 无 Data 信用: ld_rdy=0
        // ---------------------------------------------------------------
        np_avail = 12'd1;
        np_hdr_ok = 1'b0;
        ld_type  = 2'd2;
        ld_ndw   = 3'd0;
        ld_vld   = 1'b1;
        repeat (4) begin
            @(negedge clk);
            if (ld_rdy !== 1'b0) fail("ld_rdy must be 0 when np_hdr_ok=0");
        end
        np_hdr_ok = 1'b1;
        np_avail  = 12'd0;
        ld_ndw    = 3'd1;                   // 带载荷需要 Data 信用
        repeat (4) begin
            @(negedge clk);
            if (ld_rdy !== 1'b0) fail("ld_rdy must be 0 when np_avail=0 for ndw>0");
        end
        ld_vld = 1'b0;
        @(negedge clk);
        if (np_d_cnt != 0) fail("np_drain pulsed without NP credit");

        // ---------------------------------------------------------------
        // 1b) Header-only TLP (ndw=0) 只需 Header 信用, Data=0 仍可加载
        // ---------------------------------------------------------------
        np0 = np_d_cnt;
        np_avail = 12'd0;
        base = stat_tx_tlp;
        load_one(2'd2, 3'd0);
        @(negedge clk);
        if (np_d_cnt != np0 + 1)       fail("NP header-only: expected one np_drain");
        if (np_d_cred != 4'd0)         fail("NP ndw=0 must consume 0 Data credits");
        wait_tx_done(base, 120);
        send_ack(12'd0);

        // ---------------------------------------------------------------
        // 2) NP 有信用: 加载成功, np_drain 单拍, drain_cred=0 (ndw=0)
        // ---------------------------------------------------------------
        np0 = np_d_cnt;
        np_avail = 12'd1;
        base = stat_tx_tlp;
        load_one(2'd2, 3'd0);
        @(negedge clk);
        if (np_d_cnt != np0 + 1)       fail("NP load: expected exactly one np_drain");
        if (np_d_cred != 4'd0)         fail("NP ndw=0 must consume 0 Data credits");
        if (p_d_cnt != 0 || cpl_d_cnt != 0) fail("NP load must not pulse P/Cpl drain");
        wait_tx_done(base, 120);
        send_ack(12'd1);

        // ---------------------------------------------------------------
        // 3) NP 带载荷 ndw=1: drain_cred=1
        // ---------------------------------------------------------------
        np0 = np_d_cnt;
        np_avail = 12'd2;                 // 需要 1 个数据信用 + 1 个头信用空间
        base = stat_tx_tlp;
        load_one(2'd2, 3'd1);
        @(negedge clk);
        if (np_d_cnt != np0 + 1)  fail("NP(ndw=1): expected one np_drain");
        if (np_d_cred != 4'd1)    fail("NP ndw=1 must consume 1 Data credit");
        wait_tx_done(base, 120);
        send_ack(12'd2);

        // ---------------------------------------------------------------
        // 4) Posted 回归: post_drain, ndw=1 -> drain_cred=1
        // ---------------------------------------------------------------
        p0 = p_d_cnt;
        p_avail  = 12'd2;
        np_avail = 12'd0;
        base = stat_tx_tlp;
        load_one(2'd1, 3'd1);
        @(negedge clk);
        if (p_d_cnt != p0 + 1)    fail("Posted: expected one post_drain");
        if (p_d_cred != 4'd1)     fail("Posted ndw=1 must consume 1 Data credit");
        if (np_d_cnt != np0 + 1)  fail("Posted load must not pulse np_drain");
        wait_tx_done(base, 120);
        send_ack(12'd3);

        // ---------------------------------------------------------------
        // 5) Cpl 回归: cpl_drain, ndw=0 -> drain_cred=0
        // ---------------------------------------------------------------
        cpl0 = cpl_d_cnt;
        cpl_avail = 12'hFFF;
        p_avail   = 12'd0;
        base = stat_tx_tlp;
        load_one(2'd0, 3'd0);
        @(negedge clk);
        if (cpl_d_cnt != cpl0 + 1) fail("Cpl: expected one cpl_drain");
        if (cpl_d_cred != 4'd0)    fail("Cpl ndw=0 must consume 0 Data credits");
        wait_tx_done(base, 120);
        send_ack(12'd4);

        // ---------------------------------------------------------------
        // 6) 4DW 无载荷头 (ndw=1 仅含第4头DW): 不消耗 Data 信用
        //    np_avail=0 也必须能加载, drain_cred=0
        // ---------------------------------------------------------------
        np0 = np_d_cnt;
        np_avail  = 12'd0;
        np_hdr_ok = 1'b1;
        p_avail   = 12'd0;
        @(negedge clk);
        ld_type = 2'd2; ld_ndw = 3'd1; ld_hdr = {88'h0, 8'h20}; // 4DW MemRd, no data
        ld_data = 128'h0;
        if (ld_rdy !== 1'b1) fail("4DW no-data with np_avail=0: ld_rdy must be 1");
        base = stat_tx_tlp;
        ld_vld = 1'b1;
        @(negedge clk);
        ld_vld = 1'b0;
        @(negedge clk);
        if (np_d_cnt != np0 + 1) fail("4DW no-data: expected one np_drain");
        if (np_d_cred != 4'd0)   fail("4DW no-data ndw=1 must consume 0 Data credits");
        wait_tx_done(base, 120);
        send_ack(12'd5);

        // ---------------------------------------------------------------
        // 7) 4DW 头 + 1DW 载荷 (ndw=2): 需要 1 个 Data 信用, drain_cred=1
        // ---------------------------------------------------------------
        p0 = p_d_cnt;
        p_avail = 12'd0;
        @(negedge clk);
        ld_type = 2'd1; ld_ndw = 3'd2; ld_hdr = {88'h0, 8'h60}; // 4DW MemWr, 1DW payload
        ld_data = 128'hAAAA_BBBB_CCCC_DDDD; ld_vld = 1'b1;
        repeat (3) begin
            @(negedge clk);
            if (ld_rdy !== 1'b0) fail("4DW ndw=2 must wait for Data credit when p_avail=0");
        end
        if (p_d_cnt != p0) fail("4DW ndw=2 loaded without Data credit");
        p_avail = 12'd1;
        @(negedge clk);
        ld_vld = 1'b0;
        @(negedge clk);
        if (p_d_cnt != p0 + 1) fail("4DW ndw=2: expected one post_drain");
        if (p_d_cred != 4'd1)  fail("4DW ndw=2 must consume 1 Data credit (1DW payload)");
        base = stat_tx_tlp;
        wait_tx_done(base, 120);
        send_ack(12'd6);

        // ---------------------------------------------------------------
        // 8) 4DW 头 + 3DW 载荷 (ndw=4): 仍只占 1 个 4DW 信用单位
        // ---------------------------------------------------------------
        p0 = p_d_cnt;
        p_avail = 12'd1;
        base = stat_tx_tlp;
        load_one_hdr(2'd1, 3'd4, 8'h60);
        @(negedge clk);
        if (p_d_cnt != p0 + 1) fail("4DW ndw=4: expected one post_drain");
        if (p_d_cred != 4'd1)  fail("4DW ndw=4 must consume 1 Data credit (3DW payload)");
        wait_tx_done(base, 120);
        send_ack(12'd7);

        repeat (4) @(negedge clk);
        if (errors == 0)
            $display("SIM_RESULT: PASS np_tx (credit gating + drain accounting)");
        else
            $display("SIM_RESULT: FAIL np_tx (%0d errors)", errors);
        $finish;
    end

    initial begin
        #200_000;
        $display("SIM_RESULT: FAIL np_tx timeout");
        $finish;
    end

endmodule
