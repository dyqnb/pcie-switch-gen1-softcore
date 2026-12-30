`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// tb_fabric.v -- switch_fabric 3x3 路由/反压/公平性/吞吐 单元测试
//
// 覆盖:
//   1) 3 输入 -> 3 输出 全组合路由与头/数据/ndw 保真
//   2) 输出槽满反压: 输入保持不丢包, 仅目标输出反压, 其它输出仍可通行
//   3) 单入口连续流量吞吐: 每拍 1 TLP (每 2 拍 1 个包)
//   4) 2 路/3 路持续竞争同一输出的 round-robin 公平性 (无饿死)
//-----------------------------------------------------------------------------
module tb_fabric;
    reg clk = 1'b0;
    always #4 clk = ~clk;
    reg rst_n = 1'b0;

    reg         v0, v1, v2;
    reg [95:0]  h0, h1, h2;
    reg [127:0] d0, d1, d2;
    reg [2:0]   n0, n1, n2;
    reg [1:0]   dst0, dst1, dst2;
    wire        rdy0, rdy1, rdy2;

    wire        o0_vld, o1_vld, o2_vld;
    wire [95:0] o0_hdr, o1_hdr, o2_hdr;
    wire [127:0] o0_dw, o1_dw, o2_dw;
    wire [2:0]  o0_ndw, o1_ndw, o2_ndw;
    reg         o0_rdy, o1_rdy, o2_rdy;

    switch_fabric dut (
        .clk(clk), .rst_n(rst_n),
        .i0_vld(v0), .i0_hdr(h0), .i0_dw(d0), .i0_ndw(n0), .i0_dst(dst0), .i0_rdy(rdy0),
        .i1_vld(v1), .i1_hdr(h1), .i1_dw(d1), .i1_ndw(n1), .i1_dst(dst1), .i1_rdy(rdy1),
        .i2_vld(v2), .i2_hdr(h2), .i2_dw(d2), .i2_ndw(n2), .i2_dst(dst2), .i2_rdy(rdy2),
        .o0_vld(o0_vld), .o0_hdr(o0_hdr), .o0_dw(o0_dw), .o0_ndw(o0_ndw), .o0_rdy(o0_rdy),
        .o1_vld(o1_vld), .o1_hdr(o1_hdr), .o1_dw(o1_dw), .o1_ndw(o1_ndw), .o1_rdy(o1_rdy),
        .o2_vld(o2_vld), .o2_hdr(o2_hdr), .o2_dw(o2_dw), .o2_ndw(o2_ndw), .o2_rdy(o2_rdy)
    );

    function [95:0] mk_hdr;
        input [1:0]  src;
        input [31:0] id;
        begin
            mk_hdr = {32'hFEDC0000 | {30'd0, src},
                      ~id,
                      {6'b101010, src, id[23:0]}};
        end
    endfunction
    function [127:0] mk_dw;
        input [1:0]  src;
        input [31:0] id;
        begin
            mk_dw = {32'h0, 32'h0, ~id, id ^ 32'hA5A55A5A};
        end
    endfunction
    function [2:0] mk_ndw;
        input [31:0] id;
        begin mk_ndw = id[2:0]; end
    endfunction

    integer errors = 0;
    task fail(input [511:0] msg);
        begin
            errors = errors + 1;
            $display("[%0t] FAIL: %0s", $time, msg);
        end
    endtask

    // 输出监视
    reg [95:0]  lh0, lh1, lh2;
    reg [127:0] ld0, ld1, ld2;
    reg [2:0]   ln0, ln1, ln2;
    integer     rc0, rc1, rc2;

    always @(posedge clk) begin
        if (rst_n) begin
            if (o0_vld && o0_rdy) begin
                lh0 <= o0_hdr; ld0 <= o0_dw; ln0 <= o0_ndw; rc0 <= rc0 + 1;
            end
            if (o1_vld && o1_rdy) begin
                lh1 <= o1_hdr; ld1 <= o1_dw; ln1 <= o1_ndw; rc1 <= rc1 + 1;
            end
            if (o2_vld && o2_rdy) begin
                lh2 <= o2_hdr; ld2 <= o2_dw; ln2 <= o2_ndw; rc2 <= rc2 + 1;
            end
        end
    end

    task wait_recv(input integer out, input integer target, input integer to);
        integer k;
        reg ok;
        begin
            ok = 1'b0;
            for (k = 0; k < to; k = k + 1) begin
                @(posedge clk);
                case (out)
                    0: if (rc0 >= target) ok = 1'b1;
                    1: if (rc1 >= target) ok = 1'b1;
                    default: if (rc2 >= target) ok = 1'b1;
                endcase
                if (ok) k = to;
            end
            if (!ok) fail("wait_recv timeout");
            @(negedge clk);
        end
    endtask

    task chk_out(input integer out, input [1:0] esrc, input [31:0] eid);
        reg [95:0]  gh;
        reg [127:0] gd;
        reg [2:0]   gn;
        begin
            case (out)
                0: begin gh = lh0; gd = ld0; gn = ln0; end
                1: begin gh = lh1; gd = ld1; gn = ln1; end
                default: begin gh = lh2; gd = ld2; gn = ln2; end
            endcase
            if (gh !== mk_hdr(esrc, eid)) begin
                errors = errors + 1;
                $display("[%0t] FAIL out%0d hdr=%024h exp=%024h (src=%0d id=%0d)",
                         $time, out, gh, mk_hdr(esrc, eid), esrc, eid);
            end
            if (gd !== mk_dw(esrc, eid)) begin
                errors = errors + 1;
                $display("[%0t] FAIL out%0d dw=%032h exp=%032h",
                         $time, out, gd, mk_dw(esrc, eid));
            end
            if (gn !== mk_ndw(eid)) begin
                errors = errors + 1;
                $display("[%0t] FAIL out%0d ndw=%0d exp=%0d", $time, out, gn, mk_ndw(eid));
            end
        end
    endtask

    task send_pkt(input integer src, input [1:0] dst, input [31:0] id);
        integer k;
        reg done;
        begin
            @(negedge clk);
            case (src)
                0: begin v0 = 1'b1; h0 = mk_hdr(2'd0, id); d0 = mk_dw(2'd0, id);
                         n0 = mk_ndw(id); dst0 = dst; end
                1: begin v1 = 1'b1; h1 = mk_hdr(2'd1, id); d1 = mk_dw(2'd1, id);
                         n1 = mk_ndw(id); dst1 = dst; end
                default: begin v2 = 1'b1; h2 = mk_hdr(2'd2, id); d2 = mk_dw(2'd2, id);
                         n2 = mk_ndw(id); dst2 = dst; end
            endcase
            done = 1'b0;
            k = 0;
            while (!done && k < 200) begin
                @(posedge clk);
                case (src)
                    0: if (rdy0) done = 1'b1;
                    1: if (rdy1) done = 1'b1;
                    default: if (rdy2) done = 1'b1;
                endcase
                k = k + 1;
            end
            if (!done) fail("send_pkt timeout (rdy never asserted)");
            @(negedge clk);
            case (src)
                0: v0 = 1'b0;
                1: v1 = 1'b0;
                default: v2 = 1'b0;
            endcase
        end
    endtask

    integer src, dst, base, id;
    integer g0, g1, g2, cyc;

    initial begin
        v0 = 0; v1 = 0; v2 = 0;
        h0 = 0; h1 = 0; h2 = 0; d0 = 0; d1 = 0; d2 = 0;
        n0 = 0; n1 = 0; n2 = 0; dst0 = 0; dst1 = 0; dst2 = 0;
        o0_rdy = 1; o1_rdy = 1; o2_rdy = 1;
        lh0 = 0; lh1 = 0; lh2 = 0; ld0 = 0; ld1 = 0; ld2 = 0;
        ln0 = 0; ln1 = 0; ln2 = 0;
        rc0 = 0; rc1 = 0; rc2 = 0;
        repeat (8) @(posedge clk);
        rst_n = 1'b1;
        repeat (4) @(posedge clk);

        // ---------------- 1) 全组合路由 ----------------
        $display("[1] 3x3 全组合路由与头/数据/ndw 保真");
        id = 1;
        for (src = 0; src < 3; src = src + 1) begin
            for (dst = 0; dst < 3; dst = dst + 1) begin
                case (dst)
                    0: base = rc0;
                    1: base = rc1;
                    default: base = rc2;
                endcase
                send_pkt(src, dst[1:0], id);
                wait_recv(dst, base + 1, 50);
                chk_out(dst, src[1:0], id);
                id = id + 1;
            end
        end
        $display("  ok 9/9 路由组合通过");

        // ---------------- 2) 反压 + 独立输出 ----------------
        $display("[2] 输出槽满反压: 不丢包、其它输出不受影响");
        @(negedge clk); o0_rdy = 1'b0;
        base = rc0;
        send_pkt(0, 2'd0, 32'h000100);
        @(negedge clk);
        // 槽已满: o0_vld 必须保持, 再送同输出必须反压
        if (o0_vld !== 1'b1) fail("o0 slot not full after send");
        v1 = 1'b1; h1 = mk_hdr(2'd1, 32'h000101); d1 = mk_dw(2'd1, 32'h000101);
        n1 = mk_ndw(32'h000101); dst1 = 2'd0;
        v2 = 1'b1; h2 = mk_hdr(2'd2, 32'h000102); d2 = mk_dw(2'd2, 32'h000102);
        n2 = mk_ndw(32'h000102); dst2 = 2'd0;
        repeat (4) begin
            @(posedge clk);
            if (rdy1 !== 1'b0 || rdy2 !== 1'b0)
                fail("input granted while target output slot full");
            if (o0_hdr !== mk_hdr(2'd0, 32'h000100))
                fail("stalled output payload changed");
        end
        // 另一输出应仍可通行
        @(negedge clk);
        v0 = 1'b1; h0 = mk_hdr(2'd0, 32'h000103); d0 = mk_dw(2'd0, 32'h000103);
        n0 = mk_ndw(32'h000103); dst0 = 2'd1;
        base = rc1;
        begin : wait_o1
            integer k; reg ok;
            ok = 0;
            for (k = 0; k < 20; k = k + 1) begin
                @(posedge clk);
                if (rdy0) ok = 1;
                if (ok) k = 20;
            end
            if (!ok) fail("i0->o1 blocked by o0 backpressure");
        end
        @(negedge clk); v0 = 1'b0;
        wait_recv(1, base + 1, 20);
        chk_out(1, 2'd0, 32'h000103);
        // 释放 o0, 下游两项应按 round-robin 先后被接收且不丢
        @(negedge clk); o0_rdy = 1'b1;
        begin : drain_cont
            integer k; reg got1, got2;
            got1 = 0; got2 = 0;
            k = 0;
            while ((!got1 || !got2) && k < 60) begin
                @(posedge clk);
                if (v1 && rdy1) got1 = 1;
                if (v2 && rdy2) got2 = 1;
                @(negedge clk);
                if (got1) v1 = 1'b0;
                if (got2) v2 = 1'b0;
                k = k + 1;
            end
            if (!got1 || !got2) fail("backpressured packets not drained");
        end
        repeat (5) @(posedge clk);
        @(negedge clk);
        if (rc0 != 6) begin
            errors = errors + 1;
            $display("[%0t] FAIL o0 packet count got %0d exp 6", $time, rc0);
        end
        chk_out(0, 2'd2, 32'h000102);

        // ---------------- 3) 吞吐 ----------------
        $display("[3] 单入口连续流量吞吐 (每 2 拍 1 包)");
        @(negedge clk);
        v2 = 1'b1; h2 = mk_hdr(2'd2, 32'h000200); d2 = mk_dw(2'd2, 32'h000200);
        n2 = mk_ndw(32'h000200); dst2 = 2'd1;
        g2 = 0;
        for (cyc = 0; cyc < 100; cyc = cyc + 1) begin
            @(posedge clk);
            if (rdy2) g2 = g2 + 1;
        end
        @(negedge clk); v2 = 1'b0;
        if (g2 < 49 || g2 > 51) begin
            errors = errors + 1;
            $display("[%0t] FAIL throughput grants=%0d over 100 cycles (exp 50)", $time, g2);
        end else begin
            $display("  ok throughput grants=%0d / 100 cycles", g2);
        end

        // ---------------- 4) 2 路竞争公平性 ----------------
        $display("[4] i1/i2 持续竞争 o0: round-robin 无饿死");
        // 先排空
        repeat (10) @(posedge clk);
        @(negedge clk);
        v1 = 1'b1; h1 = mk_hdr(2'd1, 32'h000300); d1 = mk_dw(2'd1, 32'h000300);
        n1 = mk_ndw(32'h000300); dst1 = 2'd0;
        v2 = 1'b1; h2 = mk_hdr(2'd2, 32'h000301); d2 = mk_dw(2'd2, 32'h000301);
        n2 = mk_ndw(32'h000301); dst2 = 2'd0;
        g1 = 0; g2 = 0;
        for (cyc = 0; cyc < 120; cyc = cyc + 1) begin
            @(posedge clk);
            if (rdy1) g1 = g1 + 1;
            if (rdy2) g2 = g2 + 1;
        end
        @(negedge clk); v1 = 1'b0; v2 = 1'b0;
        $display("  i1 grants=%0d i2 grants=%0d (120 cycles)", g1, g2);
        if (g1 < 20 || g2 < 20 || (g1 + g2) < 50)
            fail("2-way round-robin unfair or throughput lost");

        // ---------------- 5) 3 路竞争公平性 ----------------
        $display("[5] i0/i1/i2 持续竞争 o0: 3 路 round-robin 无饿死");
        repeat (10) @(posedge clk);
        @(negedge clk);
        v0 = 1'b1; h0 = mk_hdr(2'd0, 32'h000400); d0 = mk_dw(2'd0, 32'h000400);
        n0 = mk_ndw(32'h000400); dst0 = 2'd0;
        v1 = 1'b1; h1 = mk_hdr(2'd1, 32'h000401); d1 = mk_dw(2'd1, 32'h000401);
        n1 = mk_ndw(32'h000401); dst1 = 2'd0;
        v2 = 1'b1; h2 = mk_hdr(2'd2, 32'h000402); d2 = mk_dw(2'd2, 32'h000402);
        n2 = mk_ndw(32'h000402); dst2 = 2'd0;
        g0 = 0; g1 = 0; g2 = 0;
        for (cyc = 0; cyc < 150; cyc = cyc + 1) begin
            @(posedge clk);
            if (rdy0) g0 = g0 + 1;
            if (rdy1) g1 = g1 + 1;
            if (rdy2) g2 = g2 + 1;
        end
        @(negedge clk); v0 = 1'b0; v1 = 1'b0; v2 = 1'b0;
        $display("  i0=%0d i1=%0d i2=%0d (150 cycles)", g0, g1, g2);
        if (g0 < 15 || g1 < 15 || g2 < 15 || (g0 + g1 + g2) < 60)
            fail("3-way round-robin unfair or throughput lost");

        repeat (5) @(negedge clk);
        if (errors == 0)
            $display("SIM_RESULT: PASS fabric (route/backpressure/throughput/fairness)");
        else
            $display("SIM_RESULT: FAIL fabric (%0d errors)", errors);
        $finish;
    end

    initial begin
        #500_000;
        $display("SIM_RESULT: FAIL fabric timeout");
        $finish;
    end
endmodule
