`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// tb_dl_rx.v -- dl_rx frame-length / payload-limit / LCRC NAK unit test
//
// Feeds the decrypted symbol stream directly into dl_rx (dec_sym_a/b, dec_k_a/b):
//   * valid 3DW MemRd (len=1, no data) seq0 -> ACK, delivered to TL
//   * valid 3DW MemWr (len=1, 1DW)     seq1 -> ACK, payload delivered
//   * data TLP len=2 but only 1DW payload  -> NAK (length/payload mismatch)
//   * data TLP len=0 (0DW payload)         -> NAK
//   * data TLP len=5 (5DW payload, >4DW)   -> NAK (no silent truncation)
//   * 4DW hdr TLP len=4 (4DW payload)      -> NAK (>3DW for 4DW header)
//   * boundary: 3DW len=4 (4DW payload)    -> ACK
//   * boundary: 4DW hdr len=3 (3DW payload)-> ACK (DLL accepts; TL rejects)
//   * corrupted LCRC                        -> NAK
//   * extra trailing byte (len=1, 5B)       -> NAK
//   * after each NAK, retransmit valid seq  -> ACK (sequence resumes)
//   * T9-T11 (B5): ACK/NAK 发送背压期间连续 TLP 与 FC/ACK/NAK DLLP 并发输入;
//     2 槽判决队列按序保留 ACK/NAK (含 NAK 先于后续 ACK、累计语义、不丢旧判决);
//     两槽满且无弹出时为明确边界: 保留已有队列, 重发重复 TLP 可恢复 ACK
//-----------------------------------------------------------------------------
module tb_dl_rx;
    reg clk = 1'b0;
    always #4 clk = ~clk;

    reg rst_n = 1'b0;
    reg link_up = 1'b1;
    reg in_recovery = 1'b0;

    reg  [7:0] sym_a = 8'h00;
    reg        k_a = 1'b0;
    reg  [7:0] sym_b = 8'h00;
    reg        k_b = 1'b0;

    wire        dllp_ok;
    wire [47:0] dllp_field;
    wire        ack_req;
    reg         ack_grant = 1'b0;
    reg         ack_adv = 1'b0;
    wire [7:0]  ack_sym_a;
    wire        ack_k_a;
    wire [7:0]  ack_sym_b;
    wire        ack_k_b;
    wire        ack_last;
    wire        ack_tag;
    wire        rx_tlp_vld;
    wire [11:0] rx_tlp_seq;
    wire [95:0] rx_tlp_hdr;
    wire [127:0] rx_tlp_dw;
    wire [11:0] ackd_seq, nakd_seq;
    wire        rcvd_ack, rcvd_nak;
    wire [11:0] rcvd_ackd, rcvd_nakd;
    wire [15:0] stat_tlp_ok, stat_tlp_bad, stat_dllp_bad;

    dl_rx u_dut (
        .clk        (clk),
        .rst_n      (rst_n),
        .link_up    (link_up),
        .in_recovery(in_recovery),
        .dec_sym_a  (sym_a),
        .dec_k_a    (k_a),
        .dec_sym_b  (sym_b),
        .dec_k_b    (k_b),
        .dllp_ok    (dllp_ok),
        .dllp_field (dllp_field),
        .ack_req    (ack_req),
        .ack_grant  (ack_grant),
        .ack_adv    (ack_adv),
        .ack_sym_a  (ack_sym_a),
        .ack_k_a    (ack_k_a),
        .ack_sym_b  (ack_sym_b),
        .ack_k_b    (ack_k_b),
        .ack_last   (ack_last),
        .ack_tag    (ack_tag),
        .rx_tlp_vld (rx_tlp_vld),
        .rx_tlp_seq (rx_tlp_seq),
        .rx_tlp_hdr (rx_tlp_hdr),
        .rx_tlp_dw  (rx_tlp_dw),
        .ackd_seq   (ackd_seq),
        .nakd_seq   (nakd_seq),
        .rcvd_ack   (rcvd_ack),
        .rcvd_ackd  (rcvd_ackd),
        .rcvd_nak   (rcvd_nak),
        .rcvd_nakd  (rcvd_nakd),
        .stat_tlp_ok (stat_tlp_ok),
        .stat_tlp_bad(stat_tlp_bad),
        .stat_dllp_bad(stat_dllp_bad)
    );

    // ---------------- RX TLP delivery monitor ----------------------------
    integer      rx_cnt = 0;
    reg  [11:0]  last_seq;
    reg  [95:0]  last_hdr;
    reg  [127:0] last_dw;
    always @(posedge clk) begin
        if (rst_n && rx_tlp_vld) begin
            rx_cnt   <= rx_cnt + 1;
            last_seq <= rx_tlp_seq;
            last_hdr <= rx_tlp_hdr;
            last_dw  <= rx_tlp_dw;
        end
    end

    // ---------------- DLLP parse monitor (FC/ACK/NAK concurrency) --------
    integer      dllp_ok_cnt = 0, rcvd_ack_cnt = 0, rcvd_nak_cnt = 0;
    reg  [47:0]  last_dllp_field = 48'd0;
    reg  [11:0]  last_rcvd_ackd = 12'd0, last_rcvd_nakd = 12'd0;
    always @(negedge clk) begin
        if (rst_n) begin
            if (dllp_ok) begin
                dllp_ok_cnt = dllp_ok_cnt + 1;
                last_dllp_field = dllp_field;
            end
            if (rcvd_ack) begin
                rcvd_ack_cnt = rcvd_ack_cnt + 1;
                last_rcvd_ackd = rcvd_ackd;
            end
            if (rcvd_nak) begin
                rcvd_nak_cnt = rcvd_nak_cnt + 1;
                last_rcvd_nakd = rcvd_nakd;
            end
        end
    end

    // ---------------- symbol stream builder/driver -----------------------
    `include "dl_crc.vh"
    reg  [7:0] sb [0:127];
    reg        sk [0:127];
    integer    slen;

    integer    errors = 0;
    integer    ok_cnt = 0;
    integer    bad_cnt = 0;

    task fail;
        input [8*80:1] msg;
        begin
            errors = errors + 1;
            $display("FAIL %0s", msg);
        end
    endtask

    task put_byte;
        input [7:0] b;
        begin
            sb[slen] = b;
            sk[slen] = 1'b0;
            slen = slen + 1;
        end
    endtask

    task put_k;
        input [7:0] b;
        begin
            sb[slen] = b;
            sk[slen] = 1'b1;
            slen = slen + 1;
        end
    endtask

    task build_tlp;
        input [11:0] seq;
        input [7:0] b0;
        input [9:0] len;
        input integer hdr_dws;
        input integer ndw;
        input [159:0] pay;
        input integer extra_bytes;
        input integer corrupt;
        integer i;
        reg [31:0] c;
        begin
            slen = 0;
            put_k(8'hFB);                          // STP
            put_byte({4'b0, seq[11:8]});
            put_byte(seq[7:0]);
            put_byte(b0);
            put_byte(8'h00);
            put_byte({6'b0, len[9:8]});
            put_byte(len[7:0]);
            put_byte(8'h11); put_byte(8'h22); put_byte(8'h33); put_byte(8'h44);
            put_byte(8'h55); put_byte(8'h66); put_byte(8'h77); put_byte(8'h88);
            if (hdr_dws == 4) begin
                put_byte(8'h99); put_byte(8'hAA); put_byte(8'hBB); put_byte(8'hCC);
            end
            for (i = 0; i < ndw*4 + extra_bytes; i = i + 1)
                put_byte(pay[i*8 +: 8]);
            // LCRC over seq + TLP (excluding STP)
            c = 32'hFFFF_FFFF;
            for (i = 0; i < slen; i = i + 1)
                if (!sk[i]) c = crc32_byte(c, sb[i]);
            c = ~c;
            if (corrupt) c = c ^ 32'h0000_0001;
            put_byte(c[7:0]);
            put_byte(c[15:8]);
            put_byte(c[23:16]);
            put_byte(c[31:24]);
            put_k(8'hFD);                          // END
        end
    endtask

    // 构造 DLLP 符号流: SDP + 4B payload(b0..b3) + CRC16(低字节先) + END
    task build_dllp;
        input [7:0] b0, b1, b2, b3;
        reg [31:0] pl;
        reg [15:0] cc;
        begin
            slen = 0;
            pl = {b3, b2, b1, b0};
            cc = crc16_dllp(pl);
            put_k(8'h5C);
            put_byte(b0); put_byte(b1); put_byte(b2); put_byte(b3);
            put_byte(cc[7:0]); put_byte(cc[15:8]);
            put_k(8'hFD);
        end
    endtask

    task drive_stream;
        integer i;
        begin
            i = 0;
            while (i < slen) begin
                @(negedge clk);
                sym_a = sb[i];
                k_a   = sk[i];
                if (i + 1 < slen) begin
                    sym_b = sb[i+1];
                    k_b   = sk[i+1];
                end else begin
                    sym_b = 8'h00;
                    k_b   = 1'b0;
                end
                @(posedge clk);
                i = i + 2;
            end
            @(negedge clk);
            sym_a = 8'h00; k_a = 1'b0;
            sym_b = 8'h00; k_b = 1'b0;
        end
    endtask

    // Wait for ACK/NAK request, capture the 4-beat DLLP frame, drain it.
    task recv_ack;
        input [7:0] exp_type;
        input [11:0] exp_seq;
        input [8*20:1] nm;
        integer b, to;
        reg [47:0] fr;
        reg [11:0] got_seq;
        begin
            to = 0;
            while (!ack_req && to < 60) begin
                @(negedge clk);
                to = to + 1;
            end
            if (!ack_req) begin
                errors = errors + 1;
                $display("FAIL %0s: timeout waiting ack_req", nm);
            end
            fr = 48'd0;
            to = 0;
            for (b = 0; b < 4; b = b + 1) begin
                #1;
                case (b)
                    0: begin
                        if (!(ack_k_a && ack_sym_a == 8'h5C)) begin
                            errors = errors + 1;
                            $display("FAIL %0s: beat0 SDP missing k=%b sym=%02x", nm, ack_k_a, ack_sym_a);
                        end
                        fr[7:0] = ack_sym_b;
                    end
                    1: begin
                        fr[15:8]  = ack_sym_a;
                        fr[23:16] = ack_sym_b;
                    end
                    2: begin
                        fr[31:24] = ack_sym_a;
                        fr[39:32] = ack_sym_b;
                    end
                    default: begin
                        fr[47:40] = ack_sym_a;
                        if (!(ack_k_b && ack_sym_b == 8'hFD)) begin
                            errors = errors + 1;
                            $display("FAIL %0s: beat3 END missing k=%b sym=%02x", nm, ack_k_b, ack_sym_b);
                        end
                    end
                endcase
                ack_grant = 1'b1;
                ack_adv   = 1'b1;
                @(posedge clk);
                @(negedge clk);
                ack_grant = 1'b0;
                ack_adv   = 1'b0;
            end
            if (ack_req) begin
                errors = errors + 1;
                $display("FAIL %0s: ack_req not cleared after 4 beats", nm);
            end
            got_seq = {fr[23:20], fr[31:24]};
            if (fr[7:0] !== exp_type) begin
                errors = errors + 1;
                $display("FAIL %0s: DLLP type got=%02x exp=%02x", nm, fr[7:0], exp_type);
            end
            if (got_seq !== exp_seq) begin
                errors = errors + 1;
                $display("FAIL %0s: DLLP seq got=%0d exp=%0d", nm, got_seq, exp_seq);
            end
            if (fr[47:32] !== crc16_dllp(fr[31:0])) begin
                errors = errors + 1;
                $display("FAIL %0s: DLLP CRC16 bad crc=%04x exp=%04x", nm, fr[47:32], crc16_dllp(fr[31:0]));
            end
            $display("  ok %0s: type=%02x seq=%0d crc_ok", nm, fr[7:0], got_seq);
        end
    endtask

    task ck_cnt;
        input integer exp_rx;
        input integer exp_ok;
        input integer exp_bad;
        input [8*20:1] nm;
        begin
            if (rx_cnt !== exp_rx) begin
                errors = errors + 1;
                $display("FAIL %0s: rx_cnt got=%0d exp=%0d", nm, rx_cnt, exp_rx);
            end
            if (stat_tlp_ok !== exp_ok) begin
                errors = errors + 1;
                $display("FAIL %0s: stat_tlp_ok got=%0d exp=%0d", nm, stat_tlp_ok, exp_ok);
            end
            if (stat_tlp_bad !== exp_bad) begin
                errors = errors + 1;
                $display("FAIL %0s: stat_tlp_bad got=%0d exp=%0d", nm, stat_tlp_bad, exp_bad);
            end
        end
    endtask

    reg [159:0] pay;
    integer base_rx;
    integer base_dllp, base_rack, base_rnak;
    reg [47:0] exp_fc;

    initial begin
        rst_n = 1'b0;
        repeat (10) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        repeat (3) @(posedge clk);

        // ---- T1: valid 3DW MemRd seq0 len=1, no data --------------------
        $display("==== T1 valid 3DW MemRd seq0 ====");
        pay = 160'd0;
        build_tlp(12'd0, 8'h00, 10'd1, 3, 0, pay, 0, 0);
        drive_stream;
        recv_ack(8'h00, 12'd0, "ACK seq0");
        ck_cnt(1, 1, 0, "T1");
        if (last_seq !== 12'd0 || last_hdr[7:0] !== 8'h00 ||
            last_hdr[31:24] !== 8'h01 || last_hdr[39:32] !== 8'h11 ||
            last_hdr[95:88] !== 8'h88) begin
            errors = errors + 1;
            $display("FAIL T1 hdr/seq: seq=%0d hdr=%08x%08x%08x",
                     last_seq, last_hdr[95:64], last_hdr[63:32], last_hdr[31:0]);
        end

        // ---- T2: valid 3DW MemWr seq1 len=1, 1DW payload ----------------
        $display("==== T2 valid 3DW MemWr seq1 (1DW) ====");
        pay = {128'd0, 32'h1122_3344};
        build_tlp(12'd1, 8'h40, 10'd1, 3, 1, pay, 0, 0);
        drive_stream;
        recv_ack(8'h00, 12'd1, "ACK seq1");
        ck_cnt(2, 2, 0, "T2");
        if (last_seq !== 12'd1 || last_dw[31:0] !== 32'h1122_3344) begin
            errors = errors + 1;
            $display("FAIL T2 seq=%0d dw0=%08x", last_seq, last_dw[31:0]);
        end

        // ---- T3: length/payload mismatch -> NAK -------------------------
        $display("==== T3 len=2 but 1DW payload -> NAK ====");
        pay = {128'd0, 32'hAABB_CCDD};
        build_tlp(12'd2, 8'h40, 10'd2, 3, 1, pay, 0, 0);
        drive_stream;
        recv_ack(8'h10, 12'd1, "NAK seq1 len mismatch");
        ck_cnt(2, 2, 1, "T3");
        // retransmit valid seq2 with 2DW
        $display("==== T3b valid seq2 (2DW) after NAK ====");
        pay = {96'd0, 32'h5566_7788, 32'h1122_3344};
        build_tlp(12'd2, 8'h40, 10'd2, 3, 2, pay, 0, 0);
        drive_stream;
        recv_ack(8'h00, 12'd2, "ACK seq2");
        ck_cnt(3, 3, 1, "T3b");
        if (last_dw[31:0] !== 32'h1122_3344 || last_dw[63:32] !== 32'h5566_7788) begin
            errors = errors + 1;
            $display("FAIL T3b payload dw0=%08x dw1=%08x", last_dw[31:0], last_dw[63:32]);
        end

        // ---- T4: illegal data lengths -> NAK ----------------------------
        $display("==== T4 len=0 data -> NAK ====");
        pay = 160'd0;
        build_tlp(12'd3, 8'h40, 10'd0, 3, 0, pay, 0, 0);
        drive_stream;
        recv_ack(8'h10, 12'd2, "NAK seq2 len0 data");
        ck_cnt(3, 3, 2, "T4a");

        $display("==== T4b len=5 (5DW >4DW) -> NAK ====");
        pay = {32'h5A5A_5A5A, 32'h4444_4444, 32'h3333_3333, 32'h2222_2222, 32'h1111_1111};
        build_tlp(12'd3, 8'h40, 10'd5, 3, 5, pay, 0, 0);
        drive_stream;
        recv_ack(8'h10, 12'd2, "NAK seq2 len5");
        ck_cnt(3, 3, 3, "T4b");

        $display("==== T4c 4DW hdr len=4 (4DW payload) -> NAK ====");
        pay = {32'd0, 32'h4444_4444, 32'h3333_3333, 32'h2222_2222, 32'h1111_1111};
        build_tlp(12'd3, 8'h60, 10'd4, 4, 4, pay, 0, 0);
        drive_stream;
        recv_ack(8'h10, 12'd2, "NAK seq2 4DW len4");
        ck_cnt(3, 3, 4, "T4c");

        $display("==== T4d valid seq3 after NAKs ====");
        pay = 160'd0;
        build_tlp(12'd3, 8'h00, 10'd1, 3, 0, pay, 0, 0);
        drive_stream;
        recv_ack(8'h00, 12'd3, "ACK seq3");
        ck_cnt(4, 4, 4, "T4d");

        // ---- T5: boundary payload sizes accepted by DLL ----------------
        $display("==== T5 3DW len=4 (4DW payload) -> ACK ====");
        pay = {32'd0, 32'h4444_4444, 32'h3333_3333, 32'h2222_2222, 32'h1111_1111};
        build_tlp(12'd4, 8'h40, 10'd4, 3, 4, pay, 0, 0);
        drive_stream;
        recv_ack(8'h00, 12'd4, "ACK seq4 4DW");
        ck_cnt(5, 5, 4, "T5a");
        if (last_dw[31:0] !== 32'h1111_1111 || last_dw[63:32] !== 32'h2222_2222 ||
            last_dw[95:64] !== 32'h3333_3333 || last_dw[127:96] !== 32'h4444_4444) begin
            errors = errors + 1;
            $display("FAIL T5a payload %08x %08x %08x %08x",
                     last_dw[31:0], last_dw[63:32], last_dw[95:64], last_dw[127:96]);
        end

        $display("==== T5b 4DW hdr len=3 (3DW payload) -> ACK in DLL ====");
        pay = {64'd0, 32'h3333_3333, 32'h2222_2222, 32'h1111_1111};
        build_tlp(12'd5, 8'h60, 10'd3, 4, 3, pay, 0, 0);
        drive_stream;
        recv_ack(8'h00, 12'd5, "ACK seq5 4DW hdr");
        ck_cnt(6, 6, 4, "T5b");

        // ---- T6: LCRC corruption / extra trailing byte ------------------
        $display("==== T6 corrupted LCRC seq6 -> NAK ====");
        pay = 160'd0;
        build_tlp(12'd6, 8'h00, 10'd1, 3, 0, pay, 0, 1);
        drive_stream;
        recv_ack(8'h10, 12'd5, "NAK seq5 LCRC");
        ck_cnt(6, 6, 5, "T6a");

        $display("==== T6b valid seq6 after NAK ====");
        build_tlp(12'd6, 8'h00, 10'd1, 3, 0, pay, 0, 0);
        drive_stream;
        recv_ack(8'h00, 12'd6, "ACK seq6");
        ck_cnt(7, 7, 5, "T6b");

        $display("==== T6c len=1 with 5 payload bytes seq7 -> NAK ====");
        pay = {128'd0, 32'h1122_3344};
        build_tlp(12'd7, 8'h40, 10'd1, 3, 1, pay, 1, 0);
        drive_stream;
        recv_ack(8'h10, 12'd6, "NAK seq6 extra byte");
        ck_cnt(7, 7, 6, "T6c");

        $display("==== T6d valid seq7 after NAK ====");
        build_tlp(12'd7, 8'h00, 10'd1, 3, 0, pay, 0, 0);
        drive_stream;
        recv_ack(8'h00, 12'd7, "ACK seq7");
        ck_cnt(8, 8, 6, "T6d");

        // ---- T7: non-data TLP frame length must be exact (18B / 22B) ----
        $display("==== T7a 3DW no-data TLP with 1 extra byte seq8 -> NAK ====");
        build_tlp(12'd8, 8'h00, 10'd1, 3, 0, pay, 1, 0);
        drive_stream;
        recv_ack(8'h10, 12'd7, "NAK seq7 nodata extra");
        ck_cnt(8, 8, 7, "T7a");

        $display("==== T7b valid seq8 after NAK ====");
        build_tlp(12'd8, 8'h00, 10'd1, 3, 0, pay, 0, 0);
        drive_stream;
        recv_ack(8'h00, 12'd8, "ACK seq8");
        ck_cnt(9, 9, 7, "T7b");

        // ---- T8: 4DW no-data header boundary (22B) ----------------------
        $display("==== T8a 4DW no-data TLP len=1 (22B) seq9 -> ACK ====");
        build_tlp(12'd9, 8'h20, 10'd1, 4, 0, pay, 0, 0);
        drive_stream;
        recv_ack(8'h00, 12'd9, "ACK seq9 4DW nodata");
        ck_cnt(10, 10, 7, "T8a");

        $display("==== T8b 4DW no-data TLP with 1 extra byte seq10 -> NAK ====");
        build_tlp(12'd10, 8'h20, 10'd1, 4, 0, pay, 1, 0);
        drive_stream;
        recv_ack(8'h10, 12'd9, "NAK seq9 4DW nodata extra");
        ck_cnt(10, 10, 8, "T8b");

        $display("==== T8c valid seq10 after NAK ====");
        build_tlp(12'd10, 8'h20, 10'd1, 4, 0, pay, 0, 0);
        drive_stream;
        recv_ack(8'h00, 12'd10, "ACK seq10 4DW nodata");
        ck_cnt(11, 11, 8, "T8c");

        // ---- T9: ACK 输出背压期间连续 TLP + FC/ACK/NAK DLLP -----------
        $display("==== T9 3 TLP + FC/ACK/NAK DLLP while ACK output blocked ====");
        repeat (4) @(negedge clk);
        base_dllp = dllp_ok_cnt;
        base_rack = rcvd_ack_cnt;
        base_rnak = rcvd_nak_cnt;
        // seq11: 判决立即装载为 ACK, 但 ack_grant=0 令其停留在 beat0
        build_tlp(12'd11, 8'h00, 10'd1, 3, 0, 160'd0, 0, 0);
        drive_stream;
        repeat (3) @(negedge clk);
        if (rx_cnt !== 12 || stat_tlp_ok !== 12) fail("T9 seq11 not delivered");
        if (ack_req !== 1'b1 || ackd_seq !== 12'd11 || u_dut.ack_beat !== 2'd0 ||
            u_dut.arm_vld !== 1'b0 || u_dut.arm2_vld !== 1'b0)
            fail("T9 seq11 ACK not stalled at beat0");
        // seq12: 背压期间判决进入槽1 (不得覆盖已装载的 ACK11)
        build_tlp(12'd12, 8'h00, 10'd1, 3, 0, 160'd0, 0, 0);
        drive_stream;
        repeat (3) @(negedge clk);
        if (rx_cnt !== 13 || stat_tlp_ok !== 13) fail("T9 seq12 not delivered");
        if (ack_req !== 1'b1 || ackd_seq !== 12'd11 || u_dut.ack_beat !== 2'd0)
            fail("T9 stalled ACK11 overwritten by seq12");
        if (u_dut.arm_vld !== 1'b1 || u_dut.arm_isnew !== 1'b1 ||
            u_dut.arm_isnak !== 1'b0 || u_dut.arm_rseq !== 12'd12 ||
            u_dut.arm2_vld !== 1'b0)
            fail("T9 seq12 ACK not queued in slot1");
        // 并发输入 FC UpdateFC-P DLLP
        exp_fc = {crc16_dllp({8'h03, 8'h02, 8'h01, 8'h80}),
                  8'h03, 8'h02, 8'h01, 8'h80};
        build_dllp(8'h80, 8'h01, 8'h02, 8'h03);
        drive_stream;
        repeat (3) @(negedge clk);
        if (dllp_ok_cnt !== base_dllp + 1 || last_dllp_field !== exp_fc)
            fail("T9 FC DLLP not parsed while ACK stalled");
        if (rcvd_ack_cnt !== base_rack || rcvd_nak_cnt !== base_rnak)
            fail("T9 FC DLLP misclassified as ACK/NAK");
        // 并发输入收到 ACK(seq=0xABC) / NAK(seq=0x567) DLLP
        build_dllp(8'h00, 8'h00, 8'h0A, 8'hBC);
        drive_stream;
        repeat (3) @(negedge clk);
        if (dllp_ok_cnt !== base_dllp + 2 || rcvd_ack_cnt !== base_rack + 1 ||
            last_rcvd_ackd !== 12'hABC)
            fail("T9 received ACK DLLP parse mismatch");
        build_dllp(8'h10, 8'h00, 8'h05, 8'h67);
        drive_stream;
        repeat (3) @(negedge clk);
        if (dllp_ok_cnt !== base_dllp + 3 || rcvd_nak_cnt !== base_rnak + 1 ||
            last_rcvd_nakd !== 12'h567)
            fail("T9 received NAK DLLP parse mismatch");
        // seq13: 判决进入槽2
        build_tlp(12'd13, 8'h00, 10'd1, 3, 0, 160'd0, 0, 0);
        drive_stream;
        repeat (3) @(negedge clk);
        if (rx_cnt !== 14 || stat_tlp_ok !== 14) fail("T9 seq13 not delivered");
        if (ack_req !== 1'b1 || ackd_seq !== 12'd11 || !u_dut.arm_vld ||
            u_dut.arm_rseq !== 12'd12 || !u_dut.arm2_vld ||
            u_dut.arm2_isnew !== 1'b1 || u_dut.arm2_isnak !== 1'b0 ||
            u_dut.arm2_rseq !== 12'd13)
            fail("T9 seq13 ACK not queued in slot2");
        // 解除背压: 必须按 11 -> 12 -> 13 顺序发出且不重复不丢失
        recv_ack(8'h00, 12'd11, "ACK seq11 stalled");
        recv_ack(8'h00, 12'd12, "ACK seq12 queued1");
        recv_ack(8'h00, 12'd13, "ACK seq13 queued2");
        repeat (2) @(negedge clk);
        if (ack_req !== 1'b0 || u_dut.arm_vld !== 1'b0 || u_dut.arm2_vld !== 1'b0)
            fail("T9 queue not drained after 3 ACKs");
        ck_cnt(14, 14, 8, "T9");

        // ---- T10: 背压期间坏帧 NAK 与后续有效帧 ACK 的保序 ----------
        $display("==== T10 NAK then ACK ordering under ACK output backpressure ====");
        repeat (4) @(negedge clk);
        // next_rcv_seq=14: 坏 LCRC seq14 -> NAK(seq13) 装载
        build_tlp(12'd14, 8'h00, 10'd1, 3, 0, 160'd0, 0, 1);
        drive_stream;
        repeat (3) @(negedge clk);
        if (rx_cnt !== 14 || stat_tlp_bad !== 9) fail("T10 corrupt seq14 accounting wrong");
        if (ack_req !== 1'b1 || nakd_seq !== 12'd13 || u_dut.nak_pend !== 1'b1 ||
            u_dut.arm_vld !== 1'b0 || u_dut.arm2_vld !== 1'b0)
            fail("T10 NAK seq13 not armed");
        // 有效 seq14 重传 -> ACK14 入槽1 (NAK 不得被覆盖)
        build_tlp(12'd14, 8'h00, 10'd1, 3, 0, 160'd0, 0, 0);
        drive_stream;
        repeat (3) @(negedge clk);
        if (rx_cnt !== 15 || stat_tlp_ok !== 15) fail("T10 valid seq14 not accepted");
        if (ack_req !== 1'b1 || u_dut.nak_pend !== 1'b1 || nakd_seq !== 12'd13 ||
            !u_dut.arm_vld || u_dut.arm_isnew !== 1'b1 ||
            u_dut.arm_isnak !== 1'b0 || u_dut.arm_rseq !== 12'd14)
            fail("T10 ACK14 not queued behind NAK");
        // 有效 seq15 -> ACK15 入槽2
        build_tlp(12'd15, 8'h00, 10'd1, 3, 0, 160'd0, 0, 0);
        drive_stream;
        repeat (3) @(negedge clk);
        if (rx_cnt !== 16 || stat_tlp_ok !== 16) fail("T10 valid seq15 not accepted");
        if (!u_dut.arm_vld || u_dut.arm_rseq !== 12'd14 ||
            !u_dut.arm2_vld || u_dut.arm2_isnew !== 1'b1 ||
            u_dut.arm2_isnak !== 1'b0 || u_dut.arm2_rseq !== 12'd15)
            fail("T10 ACK15 not queued in slot2");
        recv_ack(8'h10, 12'd13, "NAK seq13 queued first");
        recv_ack(8'h00, 12'd14, "ACK seq14 after NAK");
        recv_ack(8'h00, 12'd15, "ACK seq15 after ACK14");
        repeat (2) @(negedge clk);
        if (ack_req !== 1'b0 || u_dut.nak_pend !== 1'b0 ||
            u_dut.arm_vld !== 1'b0 || u_dut.arm2_vld !== 1'b0)
            fail("T10 queue not drained");
        ck_cnt(16, 16, 9, "T10");

        // ---- T11: 两槽满且无弹出为临界溢出边界, 保留已有队列 -------
        $display("==== T11 2-slot full overflow boundary + duplicate recovery ====");
        repeat (4) @(negedge clk);
        build_tlp(12'd16, 8'h00, 10'd1, 3, 0, 160'd0, 0, 0);
        drive_stream;
        repeat (3) @(negedge clk);
        if (ack_req !== 1'b1 || ackd_seq !== 12'd16 ||
            u_dut.arm_vld !== 1'b0 || u_dut.arm2_vld !== 1'b0)
            fail("T11 seq16 ACK not loaded");
        build_tlp(12'd17, 8'h00, 10'd1, 3, 0, 160'd0, 0, 0);
        drive_stream;
        repeat (3) @(negedge clk);
        if (!u_dut.arm_vld || u_dut.arm_rseq !== 12'd17 ||
            u_dut.arm_isnew !== 1'b1 || u_dut.arm2_vld !== 1'b0 ||
            ackd_seq !== 12'd16)
            fail("T11 seq17 not in slot1");
        build_tlp(12'd18, 8'h00, 10'd1, 3, 0, 160'd0, 0, 0);
        drive_stream;
        repeat (3) @(negedge clk);
        if (!u_dut.arm_vld || u_dut.arm_rseq !== 12'd17 ||
            !u_dut.arm2_vld || u_dut.arm2_rseq !== 12'd18 ||
            u_dut.arm2_isnew !== 1'b1 || ackd_seq !== 12'd16)
            fail("T11 seq18 not in slot2");
        // 两槽满且 ack_req 仍被阻塞: 新判决 (seq19) 溢出, 已有队列必须保留
        build_tlp(12'd19, 8'h00, 10'd1, 3, 0, 160'd0, 0, 0);
        drive_stream;
        repeat (3) @(negedge clk);
        if (rx_cnt !== 20 || stat_tlp_ok !== 20 || last_seq !== 12'd19)
            fail("T11 seq19 not delivered to TL");
        if (ack_req !== 1'b1 || ackd_seq !== 12'd16 ||
            !u_dut.arm_vld || u_dut.arm_rseq !== 12'd17 ||
            !u_dut.arm2_vld || u_dut.arm2_rseq !== 12'd18)
            fail("T11 overflow corrupted existing queue");
        $display("  [T11] overflow boundary: seq19 decision dropped, queue keeps seq17/18");
        recv_ack(8'h00, 12'd16, "ACK seq16");
        recv_ack(8'h00, 12'd17, "ACK seq17");
        recv_ack(8'h00, 12'd18, "ACK seq18");
        repeat (2) @(negedge clk);
        if (ack_req !== 1'b0 || u_dut.arm_vld !== 1'b0 || u_dut.arm2_vld !== 1'b0)
            fail("T11 queue not drained after 3 ACKs");
        // 重复 seq19 (next_rcv_seq=20): 不重递交 TL, 仅补发 ACK19 (恢复)
        build_tlp(12'd19, 8'h00, 10'd1, 3, 0, 160'd0, 0, 0);
        drive_stream;
        recv_ack(8'h00, 12'd19, "ACK seq19 duplicate recovery");
        repeat (2) @(negedge clk);
        if (ack_req !== 1'b0 || u_dut.arm_vld !== 1'b0 || u_dut.arm2_vld !== 1'b0)
            fail("T11 duplicate recovery left queue busy");
        ck_cnt(20, 20, 9, "T11");
        if (stat_dllp_bad !== 16'd0) fail("T11 stat_dllp_bad not zero");

        $display("---------------------------------------------");
        if (errors == 0) $display("SIM_RESULT: PASS dl_rx (len/4DW-NAK/LCRC/B5-queue)");
        else             $display("SIM_RESULT: FAIL dl_rx (%0d errors)", errors);
        $finish;
    end
endmodule
