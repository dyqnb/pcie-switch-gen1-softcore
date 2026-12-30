`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// tb_ep_tl.v -- EP TL layer unit test (tl_cfg + tl_bar0 + doorbell/MSI mirror)
//
// Covers:
//   * Type0 CfgRd0/CfgWr0, Command/BAR0 mask, RO whitelist, Fn!=0 & Type1 UR
//   * BAR0 MemWr/MemRd, FirstBE byte-lane writes, BC/lower-address, invalid BE
//   * 32-bit MSI capability layout (MsgCtrl bit23=0, MsgAddrLo 0x54, MsgData 0x58,
//     0x5C reserved RO 0)
//   * doorbell: full-word write to BAR0 word15 triggers MSI; partial BE writes
//     (wbe != 4'hF) do not; MSI disabled drops request
//   * 4DW MemRd -> UR, 4DW MemWr -> dropped
//
// Note: the doorbell condition mirrors ep_softcore.v exactly
//       (bar0_we && bar0_wbe==4'hF && bar0_addr==10'h00F).
//-----------------------------------------------------------------------------
module tb_ep_tl;
    reg clk = 1'b0;
    always #4 clk = ~clk;

    reg rst_n = 1'b0;
    reg link_up = 1'b1;
    reg dl_active = 1'b1;

    reg         rx_tlp_vld = 1'b0;
    reg  [11:0] rx_tlp_seq = 12'd0;
    reg  [95:0] rx_tlp_hdr = 96'd0;
    reg  [127:0] rx_tlp_dw = 128'd0;

    wire        ld_vld;
    reg         ld_rdy = 1'b1;
    wire [95:0] ld_hdr;
    wire [127:0] ld_data;
    wire [2:0]  ld_ndw;
    wire [1:0]  ld_type;

    wire        rc_rel_vld;
    wire [1:0]  rc_rel_ch;
    wire        rc_rel_has_data;
    wire [5:0]  rc_rel_ndw;

    wire [31:0] bar0_rdata;
    wire [31:0] bar0_wdata;
    wire [3:0]  bar0_wbe;
    wire        bar0_we;
    wire [9:0]  bar0_addr;

    reg         msi_req = 1'b0;

    tl_cfg #(
        .VENDOR_ID (16'h10EE),
        .DEVICE_ID (16'h8010),
        .BAR0_MASK (32'hFFFF_F000)
    ) u_tl (
        .clk        (clk),
        .rst_n      (rst_n),
        .link_up    (link_up),
        .dl_active  (dl_active),
        .rx_tlp_vld (rx_tlp_vld),
        .rx_tlp_seq (rx_tlp_seq),
        .rx_tlp_hdr (rx_tlp_hdr),
        .rx_tlp_dw  (rx_tlp_dw),
        .ld_vld     (ld_vld),
        .ld_hdr     (ld_hdr),
        .ld_data    (ld_data),
        .ld_ndw     (ld_ndw),
        .ld_type    (ld_type),
        .ld_rdy     (ld_rdy),
        .rc_rel_vld (rc_rel_vld),
        .rc_rel_ch  (rc_rel_ch),
        .rc_rel_has_data (rc_rel_has_data),
        .rc_rel_ndw (rc_rel_ndw),
        .bar0_rdata (bar0_rdata),
        .bar0_wdata (bar0_wdata),
        .bar0_we    (bar0_we),
        .bar0_wbe   (bar0_wbe),
        .bar0_addr  (bar0_addr),
        .msi_req    (msi_req)
    );

    tl_bar0 u_bar0 (
        .clk   (clk),
        .rst_n (rst_n),
        .addr  (bar0_addr),
        .we    (bar0_we),
        .wbe   (bar0_wbe),
        .wdata (bar0_wdata),
        .rdata (bar0_rdata)
    );

    // Doorbell -> MSI request (identical to ep_softcore.v)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) msi_req <= 1'b0;
        else begin
            msi_req <= 1'b0;
            if (bar0_we && (bar0_wbe == 4'hF) && (bar0_addr == 10'h00F))
                msi_req <= 1'b1;
        end
    end

    // TX load capture (ld_vld && ld_rdy handshake)
    reg  [95:0]  tx_h [0:1023];
    reg  [127:0] tx_d [0:1023];
    reg  [2:0]   tx_n [0:1023];
    reg  [1:0]   tx_t [0:1023];
    integer      tx_cnt = 0;

    always @(posedge clk) begin
        if (rst_n && ld_vld && ld_rdy) begin
            tx_h[tx_cnt] <= ld_hdr;
            tx_d[tx_cnt] <= ld_data;
            tx_n[tx_cnt] <= ld_ndw;
            tx_t[tx_cnt] <= ld_type;
            tx_cnt       <= tx_cnt + 1;
        end
    end

    // BAR0 write-port monitor
    integer      we_cnt = 0;
    reg  [3:0]   last_be;
    reg  [9:0]   last_addr;
    reg  [31:0]  last_wd;
    always @(posedge clk) begin
        if (rst_n && bar0_we) begin
            we_cnt    <= we_cnt + 1;
            last_be   <= bar0_wbe;
            last_addr <= bar0_addr;
            last_wd   <= bar0_wdata;
        end
    end

    integer errors = 0;
    reg  [95:0]  h;
    reg  [127:0] d;
    integer      t0, w0, idx;
    integer      f;
    reg  [3:0]   fb;
    reg  [31:0]  wd, exp_w;

    // ---------------- TLP header builders (same encoding as tl_test) --------
    task mk_cfg;
        input [7:0] ft;
        input [7:0] rb, rd, tg, fbe;
        input [7:0] bus, dev;
        input [9:0] dw;
        input [7:0] len;
        begin
            h = { {dw[5:0], 2'b00}, 4'h0, dw[9:6], dev, bus,
                  {4'h0, fbe[3:0]}, tg, rd, rb,
                  len, 8'h00, 8'h00, ft };
        end
    endtask

    task mk_mem3;
        input [7:0] ft;
        input [7:0] rb, rd, tg, fbe;
        input [31:0] a;
        input [7:0] len;
        begin
            h = { a[7:0], a[15:8], a[23:16], a[31:24],
                  {4'h0, fbe[3:0]}, tg, rd, rb,
                  len, 8'h00, 8'h00, ft };
        end
    endtask

    task mk_mem4;
        input [7:0] ft;
        input [7:0] rb, rd, tg, fbe;
        input [31:0] addr, hi;
        input [7:0] len;
        begin
            h = { hi[7:0], hi[15:8], hi[23:16], hi[31:24],
                  {4'h0, fbe[3:0]}, tg, rd, rb,
                  len, 8'h00, 8'h00, ft };
            d = {96'd0, addr[7:0], addr[15:8], addr[23:16], addr[31:24]};
        end
    endtask

    task send_tlp;
        input [95:0] hh;
        input [127:0] dd;
        begin
            @(negedge clk);
            rx_tlp_vld = 1'b1;
            rx_tlp_hdr = hh;
            rx_tlp_dw  = dd;
            @(negedge clk);
            rx_tlp_vld = 1'b0;
        end
    endtask

    task wait_tx;
        input integer target;
        integer k;
        begin
            k = 0;
            while ((tx_cnt < target) && (k < 300)) begin
                @(negedge clk);
                k = k + 1;
            end
            if (tx_cnt < target) begin
                errors = errors + 1;
                $display("FAIL timeout: tx_cnt=%0d target=%0d", tx_cnt, target);
            end
        end
    endtask

    task ck8;
        input [8*32:1] nm;
        input [7:0] got, exp;
        begin
            if (got !== exp) begin
                errors = errors + 1;
                $display("FAIL %0s: got=%02x exp=%02x", nm, got, exp);
            end
        end
    endtask

    task ck32;
        input [8*32:1] nm;
        input [31:0] got, exp;
        begin
            if (got !== exp) begin
                errors = errors + 1;
                $display("FAIL %0s: got=%08x exp=%08x", nm, got, exp);
            end
        end
    endtask

    function [7:0] calc_bc;
        input [3:0] fbe;
        begin
            casez (fbe)
                4'b1??1: calc_bc = 8'd4;
                4'b01?1: calc_bc = 8'd3;
                4'b1?10: calc_bc = 8'd3;
                4'b0011: calc_bc = 8'd2;
                4'b0110: calc_bc = 8'd2;
                4'b1100: calc_bc = 8'd2;
                default: calc_bc = 8'd1;
            endcase
        end
    endfunction

    function [1:0] calc_la_lo;
        input [3:0] fbe;
        begin
            casez (fbe)
                4'b???1: calc_la_lo = 2'd0;
                4'b??10: calc_la_lo = 2'd1;
                4'b?100: calc_la_lo = 2'd2;
                4'b1000: calc_la_lo = 2'd3;
                default: calc_la_lo = 2'd0;
            endcase
        end
    endfunction

    task chk_cpl;
        input integer ix;
        input [7:0] b0, b3, b6, b7, b10, b11;
        input [2:0] ndw;
        input [1:0] typ;
        begin
            ck8("cpl byte0", tx_h[ix][7:0],   b0);
            ck8("cpl byte3 len", tx_h[ix][31:24], b3);
            ck8("cpl byte6 status", tx_h[ix][55:48], b6);
            ck8("cpl byte7 BC", tx_h[ix][63:56], b7);
            ck8("cpl byte10 tag", tx_h[ix][87:80], b10);
            ck8("cpl byte11 LA", tx_h[ix][95:88], b11);
            if (tx_n[ix] !== ndw) begin
                errors = errors + 1;
                $display("FAIL cpl ndw: got=%0d exp=%0d", tx_n[ix], ndw);
            end
            if (tx_t[ix] !== typ) begin
                errors = errors + 1;
                $display("FAIL cpl type: got=%0d exp=%0d", tx_t[ix], typ);
            end
        end
    endtask

    // ---------------- helper: CfgWr0 then CfgRd0 ---------------------------
    task cfg_wr_rb;
        input [9:0] dw;
        input [31:0] wdat;
        input [7:0] tagw, tagr;
        input [31:0] rdat_exp;
        input [8*24:1] nm;
        begin
            t0 = tx_cnt;
            mk_cfg(8'h44, 8'h00, 8'h10, tagw, 8'hF, 8'h00, 8'h00, dw, 8'h01);
            d = {96'd0, wdat};
            send_tlp(h, d);
            wait_tx(t0 + 1);
            chk_cpl(t0, 8'h0A, 8'h00, 8'h00, 8'h04, tagw, 8'h00, 3'd0, 2'd0);
            ck8("cfgwr requester bus", tx_h[t0][71:64], 8'h00);
            ck8("cfgwr requester dev", tx_h[t0][79:72], 8'h10);
            t0 = tx_cnt;
            mk_cfg(8'h04, 8'h00, 8'h10, tagr, 8'hF, 8'h00, 8'h00, dw, 8'h01);
            send_tlp(h, 128'd0);
            wait_tx(t0 + 1);
            chk_cpl(t0, 8'h4A, 8'h01, 8'h00, 8'h04, tagr, 8'h00, 3'd1, 2'd0);
            ck32(nm, tx_d[t0][31:0], rdat_exp);
        end
    endtask

    task memwr_chk;
        input [31:0] addr;
        input [3:0] fbe;
        input [31:0] dat;
        input integer exp_we;
        input [8*28:1] nm;
        begin
            w0 = we_cnt;
            t0 = tx_cnt;
            mk_mem3(8'h40, 8'h00, 8'h10, 8'h00, {4'h0, fbe}, addr, 8'h01);
            d = {96'd0, dat};
            send_tlp(h, d);
            repeat (15) @(posedge clk);
            if (tx_cnt !== t0) begin
                errors = errors + 1;
                $display("FAIL %0s: unexpected TX", nm);
            end
            if (exp_we) begin
                if (we_cnt !== w0 + 1) begin
                    errors = errors + 1;
                    $display("FAIL %0s: we_cnt got=%0d exp=%0d", nm, we_cnt, w0 + 1);
                end else begin
                    if (last_be !== fbe) begin
                        errors = errors + 1;
                        $display("FAIL %0s: bar0_wbe got=%x exp=%x", nm, last_be, fbe);
                    end
                    if (last_addr !== addr[11:2]) begin
                        errors = errors + 1;
                        $display("FAIL %0s: bar0_addr got=%0d exp=%0d", nm, last_addr, addr[11:2]);
                    end
                    if (last_wd !== dat) begin
                        errors = errors + 1;
                        $display("FAIL %0s: bar0_wdata got=%08x exp=%08x", nm, last_wd, dat);
                    end
                end
            end else if (we_cnt !== w0) begin
                errors = errors + 1;
                $display("FAIL %0s: unexpected bar0_we", nm);
            end
        end
    endtask

    task memrd_chk;
        input [31:0] addr;
        input [3:0] fbe;
        input [7:0] tag;
        input [7:0] exp_bc;
        input [31:0] exp_dat;
        input [8*28:1] nm;
        reg [7:0] exp_la;
        begin
            exp_la = {1'b0, addr[6:2], calc_la_lo(fbe)};
            t0 = tx_cnt;
            mk_mem3(8'h00, 8'h00, 8'h10, tag, {4'h0, fbe}, addr, 8'h01);
            send_tlp(h, 128'd0);
            wait_tx(t0 + 1);
            chk_cpl(t0, 8'h4A, 8'h01, 8'h00, exp_bc, tag, exp_la, 3'd1, 2'd0);
            ck32(nm, tx_d[t0][31:0], exp_dat);
        end
    endtask

    // ======================================================================
    initial begin
        rst_n = 1'b0;
        repeat (10) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        repeat (4) @(posedge clk);

        // ---- T1: CfgRd0 VID/DID ----------------------------------------
        $display("==== T1 CfgRd0 VID/DID ====");
        t0 = tx_cnt;
        mk_cfg(8'h04, 8'h00, 8'h10, 8'h01, 8'hF, 8'h00, 8'h00, 10'd0, 8'h01);
        send_tlp(h, 128'd0);
        wait_tx(t0 + 1);
        chk_cpl(t0, 8'h4A, 8'h01, 8'h00, 8'h04, 8'h01, 8'h00, 3'd1, 2'd0);
        ck8("cpl completer bus", tx_h[t0][39:32], 8'h00);
        ck8("cpl completer devfn", tx_h[t0][47:40], 8'h00);
        ck8("cpl requester bus", tx_h[t0][71:64], 8'h00);
        ck8("cpl requester devfn", tx_h[t0][79:72], 8'h10);
        ck32("cpl data VID/DID", tx_d[t0][31:0], 32'h8010_10EE);

        // ---- T2: CfgWr0 Command + readback ------------------------------
        $display("==== T2 CfgWr0 Command=0x0006 ====");
        // CfgWr0 Command (dw1)
        t0 = tx_cnt;
        mk_cfg(8'h44, 8'h00, 8'h10, 8'h02, 8'hF, 8'h00, 8'h00, 10'd1, 8'h01);
        d = {96'd0, 32'h0000_0006};
        send_tlp(h, d);
        wait_tx(t0 + 1);
        chk_cpl(t0, 8'h0A, 8'h00, 8'h00, 8'h04, 8'h02, 8'h00, 3'd0, 2'd0);
        // CfgRd0 Command (dw1) -> Status 0x0010 | Command 0x0006
        t0 = tx_cnt;
        mk_cfg(8'h04, 8'h00, 8'h10, 8'h03, 8'hF, 8'h00, 8'h00, 10'd1, 8'h01);
        send_tlp(h, 128'd0);
        wait_tx(t0 + 1);
        chk_cpl(t0, 8'h4A, 8'h01, 8'h00, 8'h04, 8'h03, 8'h00, 3'd1, 2'd0);
        ck32("cpl data Command/Status", tx_d[t0][31:0], 32'h0010_0006);

        // ---- T3: MemWr full word + MemRd --------------------------------
        $display("==== T3 MemWr/MemRd BAR0 word4 ====");
        memwr_chk(32'h0000_0010, 4'hF, 32'h1122_3344, 1, "memwr full word4");
        memrd_chk(32'h0000_0010, 4'hF, 8'h05, 8'd4, 32'h1122_3344, "memrd word4");
        ck8("memrd LA word4", tx_h[tx_cnt-1][95:88], 8'h10);
        ck8("memrd requester bus", tx_h[tx_cnt-1][71:64], 8'h00);
        ck8("memrd requester devfn", tx_h[tx_cnt-1][79:72], 8'h10);

        // ---- T4: FirstBE byte-lane writes + all 16 FirstBE --------------
        $display("==== T4 FirstBE byte-lane writes (all 16) ====");
        memwr_chk(32'h0000_0010, 4'b1000, 32'hAA00_0000, 1, "byte3 write");
        memrd_chk(32'h0000_0010, 4'b1111, 8'h06, 8'd4, 32'hAA22_3344, "readback byte3");
        memwr_chk(32'h0000_0010, 4'b0011, 32'h0000_BEEF, 1, "bytes0-1 write");
        memrd_chk(32'h0000_0010, 4'b1111, 8'h07, 8'd4, 32'hAA22_BEEF, "readback bytes0-1");
        memwr_chk(32'h0000_0010, 4'b0001, 32'h0000_0077, 1, "byte0 write");
        memrd_chk(32'h0000_0010, 4'b1111, 8'h08, 8'd4, 32'hAA22_BE77, "readback byte0");
        memwr_chk(32'h0000_0010, 4'b1110, 32'h5566_7700, 1, "bytes1-3 write");
        memrd_chk(32'h0000_0010, 4'b1111, 8'h09, 8'd4, 32'h5566_7777, "readback bytes1-3");
        memrd_chk(32'h0000_0010, 4'b0011, 8'h0A, 8'd2, 32'h5566_7777, "BC fbe=0011");
        memrd_chk(32'h0000_0010, 4'b1110, 8'h0B, 8'd3, 32'h5566_7777, "BC fbe=1110");
        memrd_chk(32'h0000_0010, 4'b0001, 8'h0C, 8'd1, 32'h5566_7777, "BC fbe=0001");

        // B1: ? 16 ? 1DW FirstBE ?? (???? 0101/1010/1001/1011/1101 ?
        // 0000 zero-length read); ????????, ?? CplD ?? BC/LA/byte11
        exp_w = 32'h5566_7777;
        for (f = 0; f < 16; f = f + 1) begin
            fb = f;
            wd = 32'h9E37_79B9 ^ {fb, fb, fb, fb};
            if (fb[0]) exp_w[7:0]   = wd[7:0];
            if (fb[1]) exp_w[15:8]  = wd[15:8];
            if (fb[2]) exp_w[23:16] = wd[23:16];
            if (fb[3]) exp_w[31:24] = wd[31:24];
            memwr_chk(32'h0000_0010, fb, wd, 1, "T4 all-fbe MemWr");
            memrd_chk(32'h0000_0010, fb, 8'h80 + f, calc_bc(fb), exp_w, "T4 all-fbe MemRd");
        end
        memrd_chk(32'h0000_0010, 4'b1111, 8'h0D, 8'd4, exp_w, "T4 final readback");

        // ---- T5: 32-bit MSI + doorbell wbe boundary ---------------------
        $display("==== T5 MSI capability + doorbell wbe ====");
        // MsgCtrl reset: 32-bit MSI only (bit23 should read 0)
        t0 = tx_cnt;
        mk_cfg(8'h04, 8'h00, 8'h10, 8'h20, 8'hF, 8'h00, 8'h00, 10'd20, 8'h01);
        send_tlp(h, 128'd0);
        wait_tx(t0 + 1);
        chk_cpl(t0, 8'h4A, 8'h01, 8'h00, 8'h04, 8'h20, 8'h00, 3'd1, 2'd0);
        ck32("MsgCtrl reset", tx_d[t0][31:0], 32'h0000_6005);

        // Doorbell full write while MSI disabled -> no MSI packet
        t0 = tx_cnt;
        memwr_chk(32'h0000_003C, 4'hF, 32'h0000_0001, 1, "doorbell msi disabled");
        repeat (20) @(posedge clk);
        if (tx_cnt !== t0) begin
            errors = errors + 1;
            $display("FAIL MSI emitted while disabled");
        end

        // Program MsgCtrl (attempt to set 64-bit bit23 must read back 0)
        cfg_wr_rb(10'd20, 32'h0081_6005, 8'h21, 8'h22, 32'h0001_6005, "MsgCtrl readback");
        cfg_wr_rb(10'd21, 32'hFEE0_0004, 8'h23, 8'h24, 32'hFEE0_0004, "MsgAddrLo readback");
        cfg_wr_rb(10'd22, 32'h0000_ABCD, 8'h25, 8'h26, 32'h0000_ABCD, "MsgData 0x58 readback");
        cfg_wr_rb(10'd23, 32'hFFFF_FFFF, 8'h27, 8'h28, 32'h0000_0000, "reserved 0x5C RO 0");

        // Partial BE writes to word15 must not trigger MSI
        memwr_chk(32'h0000_003C, 4'b0001, 32'h0000_0055, 1, "partial doorbell 0001");
        memrd_chk(32'h0000_003C, 4'b1111, 8'h29, 8'd4, 32'h0000_0055, "word15 after 0001");
        memwr_chk(32'h0000_003C, 4'b0011, 32'h0000_BEEF, 1, "partial doorbell 0011");
        memrd_chk(32'h0000_003C, 4'b1111, 8'h2A, 8'd4, 32'h0000_BEEF, "word15 after 0011");
        memwr_chk(32'h0000_003C, 4'b1110, 32'h1234_5678, 1, "partial doorbell 1110");
        memrd_chk(32'h0000_003C, 4'b1111, 8'h2B, 8'd4, 32'h1234_56EF, "word15 after 1110");
        memwr_chk(32'h0000_003C, 4'b1000, 32'h9900_0000, 1, "partial doorbell 1000");
        memrd_chk(32'h0000_003C, 4'b1111, 8'h2C, 8'd4, 32'h9934_56EF, "word15 after 1000");

        // Full-word doorbell write -> MSI posted MemWr32
        t0 = tx_cnt;
        mk_mem3(8'h40, 8'h00, 8'h10, 8'h00, 8'h0F, 32'h0000_003C, 8'h01);
        d = {96'd0, 32'hCAFE_BABE};
        send_tlp(h, d);
        wait_tx(t0 + 1);
        idx = t0;
        chk_cpl(idx, 8'h40, 8'h01, 8'h00, 8'h0F, 8'h00, 8'h04, 3'd1, 2'd1);
        // MSI: 3DW MemWr address in bytes 8..11 = 0xFEE0_0004
        if ({tx_h[idx][71:64], tx_h[idx][79:72], tx_h[idx][87:80], tx_h[idx][95:88]} !== 32'hFEE0_0004) begin
            errors = errors + 1;
            $display("FAIL MSI addr: got=%08x exp=FEE00004",
                     {tx_h[idx][71:64], tx_h[idx][79:72], tx_h[idx][87:80], tx_h[idx][95:88]});
        end else $display("  ok MSI addr=FEE00004");
        ck8("MSI requester bus", tx_h[idx][39:32], 8'h00);
        ck8("MSI requester devfn", tx_h[idx][47:40], 8'h00);
        ck32("MSI data", tx_d[idx][31:0], 32'h0000_ABCD);
        ck32("MSI upper payload zero", tx_d[idx][63:32], 32'h0000_0000);
        repeat (30) @(posedge clk);
        if (tx_cnt !== idx + 1) begin
            errors = errors + 1;
            $display("FAIL duplicate MSI emitted (tx_cnt=%0d exp=%0d)", tx_cnt, idx + 1);
        end
        memrd_chk(32'h0000_003C, 4'b1111, 8'h2D, 8'd4, 32'hCAFE_BABE, "word15 after doorbell");

        // ---- T5b: B4 ???? + ????? (1 ?? + 2 pending) ----
        $display("==== T5b B4 continuous doorbell under backpressure ====");
        repeat (20) @(posedge clk);
        @(negedge clk); ld_rdy = 1'b0;
        t0 = tx_cnt;
        for (f = 0; f < 3; f = f + 1) begin
            mk_mem3(8'h40, 8'h00, 8'h10, 8'hF0 + f, 8'h0F, 32'h0000_003C, 8'h01);
            d = {96'd0, 32'h1111_1111 * (f + 1)};
            send_tlp(h, d);
        end
        repeat (30) @(posedge clk);
        if (tx_cnt !== t0) begin
            errors = errors + 1; $display("FAIL T5b TX advanced while ld_rdy=0");
        end
        if (!ld_vld) begin
            errors = errors + 1; $display("FAIL T5b first MSI not loaded into ld slot");
        end
        if (u_tl.msi_pend_cnt !== 4'd2) begin
            errors = errors + 1; $display("FAIL T5b msi_pend_cnt=%0d exp=2", u_tl.msi_pend_cnt);
        end
        @(negedge clk); ld_rdy = 1'b1;
        wait_tx(t0 + 3);
        repeat (20) @(posedge clk);
        if (tx_cnt !== t0 + 3) begin
            errors = errors + 1; $display("FAIL T5b MSI count got=%0d exp=3", tx_cnt - t0);
        end
        for (f = 0; f < 3; f = f + 1) begin
            chk_cpl(t0 + f, 8'h40, 8'h01, 8'h00, 8'h0F, 8'h00, 8'h04, 3'd1, 2'd1);
            ck8("T5b MSI reqbus", tx_h[t0+f][39:32], 8'h00);
            ck8("T5b MSI reqdev", tx_h[t0+f][47:40], 8'h00);
            ck32("T5b MSI data", tx_d[t0+f][31:0], 32'h0000_ABCD);
            ck32("T5b MSI upper zero", tx_d[t0+f][63:32], 32'h0000_0000);
        end

        // ---- T5c: Cpl ???? (ld_vld/ld_hdr ??, ? Cpl ????) ----
        $display("==== T5c Cpl backpressure hold ====");
        repeat (20) @(posedge clk);
        @(negedge clk); ld_rdy = 1'b0;
        t0 = tx_cnt;
        mk_mem3(8'h00, 8'h00, 8'h10, 8'hE2, 8'h0F, 32'h0000_0010, 8'h01);
        send_tlp(h, 128'd0);
        mk_cfg(8'h04, 8'h00, 8'h10, 8'hE3, 8'hF, 8'h00, 8'h00, 10'd0, 8'h01);
        send_tlp(h, 128'd0);
        repeat (30) @(posedge clk);
        if (tx_cnt !== t0) begin
            errors = errors + 1; $display("FAIL T5c TX advanced while ld_rdy=0");
        end
        if (!ld_vld) begin
            errors = errors + 1; $display("FAIL T5c Cpl not staged in ld slot");
        end
        begin : t5c_hold
            reg [95:0] h_hold;
            h_hold = ld_hdr;
            repeat (5) @(posedge clk);
            if (!ld_vld || ld_hdr !== h_hold) begin
                errors = errors + 1; $display("FAIL T5c ld_vld/ld_hdr not held under backpressure");
            end
        end
        @(negedge clk); ld_rdy = 1'b1;
        wait_tx(t0 + 2);
        chk_cpl(t0, 8'h4A, 8'h01, 8'h00, 8'h04, 8'hE2, 8'h10, 3'd1, 2'd0);
        ck32("T5c MemRd data", tx_d[t0][31:0], exp_w);
        chk_cpl(t0 + 1, 8'h4A, 8'h01, 8'h00, 8'h04, 8'hE3, 8'h00, 3'd1, 2'd0);
        ck32("T5c CfgRd data", tx_d[t0+1][31:0], 32'h8010_10EE);
        repeat (15) @(posedge clk);
        if (tx_cnt !== t0 + 2) begin
            errors = errors + 1; $display("FAIL T5c Cpl count got=%0d exp=2", tx_cnt - t0);
        end

        // ---- T5d: B4 ??????? MSI + ?? + ?????? ----
        $display("==== T5d B4 disable race / clear / re-enable ====");
        repeat (20) @(posedge clk);
        @(negedge clk); ld_rdy = 1'b0;
        t0 = tx_cnt;
        for (f = 0; f < 2; f = f + 1) begin
            mk_mem3(8'h40, 8'h00, 8'h10, 8'hE8 + f, 8'h0F, 32'h0000_003C, 8'h01);
            d = {96'd0, 32'h2222_2222 + f};
            send_tlp(h, d);
        end
        repeat (30) @(posedge clk);
        if (!ld_vld || u_tl.msi_pend_cnt !== 4'd1) begin
            errors = errors + 1;
            $display("FAIL T5d setup ld_vld=%b pend=%0d (exp 1,1)", ld_vld, u_tl.msi_pend_cnt);
        end
        // ????? (MsgCtrl bit16=0): ????????, msi_disable_now ???? MSI
        @(negedge clk);
        mk_cfg(8'h44, 8'h00, 8'h10, 8'hEA, 8'hF, 8'h00, 8'h00, 10'd20, 8'h01);
        d = {96'd0, 32'h0000_0000};
        rx_tlp_vld = 1'b1; rx_tlp_hdr = h; rx_tlp_dw = d;
        @(negedge clk);
        rx_tlp_vld = 1'b0;
        @(posedge clk);          // rq_pop -> cur_vld=1
        @(negedge clk);          // msi_disable_now=1 ?????
        ld_rdy = 1'b1;
        wait_tx(t0 + 2);         // ????? 1 ?? MSI + 1 ???? Cpl
        repeat (20) @(posedge clk);
        if (tx_cnt !== t0 + 2) begin
            errors = errors + 1;
            $display("FAIL T5d stale MSI emitted on disable: cnt=%0d exp=2", tx_cnt - t0);
        end
        chk_cpl(t0, 8'h40, 8'h01, 8'h00, 8'h0F, 8'h00, 8'h04, 3'd1, 2'd1);
        ck32("T5d loaded MSI data", tx_d[t0][31:0], 32'h0000_ABCD);
        chk_cpl(t0 + 1, 8'h0A, 8'h00, 8'h00, 8'h04, 8'hEA, 8'h00, 3'd0, 2'd0);
        if (u_tl.msi_pend_cnt !== 4'd0 || u_tl.msi_en !== 1'b0) begin
            errors = errors + 1;
            $display("FAIL T5d disable clear fail en=%b cnt=%0d", u_tl.msi_en, u_tl.msi_pend_cnt);
        end
        // ???? MsgCtrl bit16=1: ?????? Cpl, ????? MSI
        t0 = tx_cnt;
        mk_cfg(8'h44, 8'h00, 8'h10, 8'hEB, 8'hF, 8'h00, 8'h00, 10'd20, 8'h01);
        d = {96'd0, 32'h0001_0000};
        send_tlp(h, d);
        wait_tx(t0 + 1);
        chk_cpl(t0, 8'h0A, 8'h00, 8'h00, 8'h04, 8'hEB, 8'h00, 3'd0, 2'd0);
        repeat (20) @(posedge clk);
        if (tx_cnt !== t0 + 1) begin
            errors = errors + 1;
            $display("FAIL T5d stale MSI emitted after re-enable cnt=%0d", tx_cnt - t0);
        end
        // ???????????? 1 ?
        t0 = tx_cnt;
        mk_mem3(8'h40, 8'h00, 8'h10, 8'hEC, 8'h0F, 32'h0000_003C, 8'h01);
        d = {96'd0, 32'h3333_3333};
        send_tlp(h, d);
        wait_tx(t0 + 1);
        chk_cpl(t0, 8'h40, 8'h01, 8'h00, 8'h0F, 8'h00, 8'h04, 3'd1, 2'd1);
        ck32("T5d post-enable MSI data", tx_d[t0][31:0], 32'h0000_ABCD);
        repeat (20) @(posedge clk);
        if (tx_cnt !== t0 + 1) begin
            errors = errors + 1;
            $display("FAIL T5d duplicate MSI after re-enable cnt=%0d", tx_cnt - t0);
        end

        // ---- T6: Config whitelist / BAR0 mask / routing errors ----------
        $display("==== T6 Config whitelist + BAR0 mask + UR ====");
        cfg_wr_rb(10'd4, 32'h1234_5678, 8'h30, 8'h31, 32'h1234_5000, "BAR0 mask readback");
        cfg_wr_rb(10'd5, 32'hFFFF_FFFF, 8'h32, 8'h33, 32'h0000_0000, "BAR1 RO 0");
        cfg_wr_rb(10'd12, 32'hFFFF_FFFF, 8'h34, 8'h35, 32'h0000_0000, "ROM BAR RO 0");
        // ExtReg write 0x110 must not alias BAR0 0x10; readback 0
        cfg_wr_rb(10'h110, 32'h1234_5678, 8'h36, 8'h37, 32'h0000_0000, "ext 0x110 readback");
        cfg_wr_rb(10'd4, 32'h0000_0000, 8'h38, 8'h39, 32'h0000_0000, "BAR0 restore 0");

        // MemRd at 0x10 works again and data persisted
        memrd_chk(32'h0000_0010, 4'hF, 8'h3A, 8'd4, exp_w, "readback after restore");

        // BAR0 programmed to 0x1234_5000: 0x10 misses (UR), posted MemWr drops
        cfg_wr_rb(10'd4, 32'h1234_5678, 8'h3B, 8'h3C, 32'h1234_5000, "BAR0 program");
        t0 = tx_cnt;
        mk_mem3(8'h00, 8'h00, 8'h10, 8'h3D, 8'h0F, 32'h0000_0010, 8'h01);
        send_tlp(h, 128'd0);
        wait_tx(t0 + 1);
        chk_cpl(t0, 8'h0A, 8'h00, 8'h20, 8'h04, 8'h3D, 8'h10, 3'd0, 2'd0);
        // A1/A2: 3DW/4DW 1DW MemRd UR ? 16 ? FirstBE ? BC/LowerAddress(byte11)
        for (f = 0; f < 16; f = f + 1) begin
            fb = f;
            t0 = tx_cnt;
            mk_mem3(8'h00, 8'h00, 8'h10, 8'h60 + f, {4'h0, fb}, 32'h0000_0014, 8'h01);
            send_tlp(h, 128'd0);
            wait_tx(t0 + 1);
            chk_cpl(t0, 8'h0A, 8'h00, 8'h20, calc_bc(fb), 8'h60 + f,
                    8'h14 + calc_la_lo(fb), 3'd0, 2'd0);
            t0 = tx_cnt;
            mk_mem4(8'h20, 8'h00, 8'h10, 8'h70 + f, {4'h0, fb},
                    32'h0000_0014, 32'h0000_0000, 8'h01);
            send_tlp(h, d);
            wait_tx(t0 + 1);
            chk_cpl(t0, 8'h0A, 8'h00, 8'h20, calc_bc(fb), 8'h70 + f,
                    8'h14 + calc_la_lo(fb), 3'd0, 2'd0);
        end
        // Length>1DW MemRd UR ????: BC=4 / LA=0 (3DW ? 4DW)
        t0 = tx_cnt;
        mk_mem3(8'h00, 8'h00, 8'h10, 8'hE4, 8'h0F, 32'h0000_0014, 8'h02);
        send_tlp(h, 128'd0);
        wait_tx(t0 + 1);
        chk_cpl(t0, 8'h0A, 8'h00, 8'h20, 8'h04, 8'hE4, 8'h00, 3'd0, 2'd0);
        t0 = tx_cnt;
        mk_mem4(8'h20, 8'h00, 8'h10, 8'hE5, 8'h0F, 32'h0000_0014, 32'h0000_0000, 8'h02);
        send_tlp(h, d);
        wait_tx(t0 + 1);
        chk_cpl(t0, 8'h0A, 8'h00, 8'h20, 8'h04, 8'hE5, 8'h00, 3'd0, 2'd0);
        memwr_chk(32'h0000_0010, 4'hF, 32'hAAAA_AAAA, 0, "unmapped MemWr dropped");
        // restore BAR0=0
        cfg_wr_rb(10'd4, 32'h0000_0000, 8'h3E, 8'h3F, 32'h0000_0000, "BAR0 restore 0b");
        memrd_chk(32'h0000_0010, 4'hF, 8'h40, 8'd4, exp_w, "unmapped write not applied");

        // Fn != 0 CfgRd0 (target devfn=0x11) -> UR
        t0 = tx_cnt;
        mk_cfg(8'h04, 8'h00, 8'h10, 8'h41, 8'hF, 8'h00, 8'h11, 10'd0, 8'h01);
        send_tlp(h, 128'd0);
        wait_tx(t0 + 1);
        chk_cpl(t0, 8'h0A, 8'h00, 8'h20, 8'h04, 8'h41, 8'h00, 3'd0, 2'd0);

        // Type1 CfgRd0 -> UR
        t0 = tx_cnt;
        mk_cfg(8'h05, 8'h00, 8'h10, 8'h42, 8'hF, 8'h00, 8'h00, 10'd0, 8'h01);
        send_tlp(h, 128'd0);
        wait_tx(t0 + 1);
        chk_cpl(t0, 8'h0A, 8'h00, 8'h20, 8'h04, 8'h42, 8'h00, 3'd0, 2'd0);

        // Type1 CfgWr0 -> UR
        t0 = tx_cnt;
        mk_cfg(8'h45, 8'h00, 8'h10, 8'h43, 8'hF, 8'h00, 8'h00, 10'd0, 8'h01);
        d = {96'd0, 32'h0};
        send_tlp(h, d);
        wait_tx(t0 + 1);
        chk_cpl(t0, 8'h0A, 8'h00, 8'h20, 8'h04, 8'h43, 8'h00, 3'd0, 2'd0);

        // CfgRd0 Length=2DW -> UR
        t0 = tx_cnt;
        mk_cfg(8'h04, 8'h00, 8'h10, 8'h44, 8'hF, 8'h00, 8'h00, 10'd0, 8'h02);
        send_tlp(h, 128'd0);
        wait_tx(t0 + 1);
        chk_cpl(t0, 8'h0A, 8'h00, 8'h20, 8'h04, 8'h44, 8'h00, 3'd0, 2'd0);

        // 4DW MemRd (type 0x20) -> UR
        t0 = tx_cnt;
        mk_mem3(8'h20, 8'h00, 8'h10, 8'h45, 8'h0F, 32'h0000_0010, 8'h01);
        send_tlp(h, 128'd0);
        wait_tx(t0 + 1);
        chk_cpl(t0, 8'h0A, 8'h00, 8'h20, 8'h04, 8'h45, 8'h00, 3'd0, 2'd0);

        // 4DW MemWr (type 0x60) -> dropped (no TX, no BAR0 write)
        w0 = we_cnt;
        t0 = tx_cnt;
        mk_mem3(8'h60, 8'h00, 8'h10, 8'h46, 8'h0F, 32'h0000_0010, 8'h01);
        d = {96'd0, 32'hBBBB_BBBB};
        send_tlp(h, d);
        repeat (15) @(posedge clk);
        if (tx_cnt !== t0) begin
            errors = errors + 1;
            $display("FAIL 4DW MemWr: unexpected TX");
        end
        if (we_cnt !== w0) begin
            errors = errors + 1;
            $display("FAIL 4DW MemWr: unexpected bar0_we");
        end

        // ---- T7: Dev!=0/Fn=0 Cfg UR + CompleterID + 4DW IO UR --------
        $display("==== T7 Cfg dev!=0 UR / CompleterID / 4DW IO UR ====");
        // dev=1 fn=0 CfgRd0 -> UR; CompleterID 必须是自身 BDF (bus=0, devfn=0)
        t0 = tx_cnt;
        mk_cfg(8'h04, 8'h00, 8'h10, 8'h47, 8'hF, 8'h00, 8'h08, 10'd0, 8'h01);
        send_tlp(h, 128'd0);
        wait_tx(t0 + 1);
        chk_cpl(t0, 8'h0A, 8'h00, 8'h20, 8'h04, 8'h47, 8'h00, 3'd0, 2'd0);
        ck8("dev!=0 UR cpl bus", tx_h[t0][39:32], 8'h00);
        ck8("dev!=0 UR cpl devfn", tx_h[t0][47:40], 8'h00);

        // dev=1 fn=0 CfgWr0 (目标写 Command) -> UR 且不得改写 Command
        t0 = tx_cnt;
        mk_cfg(8'h44, 8'h00, 8'h10, 8'h48, 8'hF, 8'h00, 8'h08, 10'd1, 8'h01);
        d = {96'd0, 32'h0000_0000};
        send_tlp(h, d);
        wait_tx(t0 + 1);
        chk_cpl(t0, 8'h0A, 8'h00, 8'h20, 8'h04, 8'h48, 8'h00, 3'd0, 2'd0);
        ck8("dev!=0 CfgWr UR cpl bus", tx_h[t0][39:32], 8'h00);
        ck8("dev!=0 CfgWr UR cpl devfn", tx_h[t0][47:40], 8'h00);

        // Type1 CfgRd0 (target bus=0) -> UR, CompleterID 用已学到的 completer_id
        t0 = tx_cnt;
        mk_cfg(8'h05, 8'h00, 8'h10, 8'h49, 8'hF, 8'h00, 8'h00, 10'd0, 8'h01);
        send_tlp(h, 128'd0);
        wait_tx(t0 + 1);
        chk_cpl(t0, 8'h0A, 8'h00, 8'h20, 8'h04, 8'h49, 8'h00, 3'd0, 2'd0);
        ck8("Type1 UR cpl bus", tx_h[t0][39:32], 8'h00);
        ck8("Type1 UR cpl devfn", tx_h[t0][47:40], 8'h00);

        // 4DW IO Read (0x22) -> UR, CompleterID=自身 BDF, BC=4
        t0 = tx_cnt;
        mk_cfg(8'h22, 8'h00, 8'h10, 8'h4A, 8'hF, 8'h00, 8'h00, 10'd0, 8'h01);
        send_tlp(h, 128'd0);
        wait_tx(t0 + 1);
        chk_cpl(t0, 8'h0A, 8'h00, 8'h20, 8'h04, 8'h4A, 8'h00, 3'd0, 2'd0);
        ck8("4DW IO Rd UR cpl bus", tx_h[t0][39:32], 8'h00);
        ck8("4DW IO Rd UR cpl devfn", tx_h[t0][47:40], 8'h00);

        // 4DW IO Write (0x62) -> UR
        t0 = tx_cnt;
        mk_cfg(8'h62, 8'h00, 8'h10, 8'h4B, 8'hF, 8'h00, 8'h00, 10'd0, 8'h01);
        d = {96'd0, 32'h0};
        send_tlp(h, d);
        wait_tx(t0 + 1);
        chk_cpl(t0, 8'h0A, 8'h00, 8'h20, 8'h04, 8'h4B, 8'h00, 3'd0, 2'd0);

        // 3DW IO Read (0x02) -> UR, BC=4 (不能误填 mem_bc)
        t0 = tx_cnt;
        mk_cfg(8'h02, 8'h00, 8'h10, 8'h4C, 8'hF, 8'h00, 8'h00, 10'd0, 8'h01);
        send_tlp(h, 128'd0);
        wait_tx(t0 + 1);
        chk_cpl(t0, 8'h0A, 8'h00, 8'h20, 8'h04, 8'h4C, 8'h00, 3'd0, 2'd0);

        // ---- T8: BAR0 4KB 窗口内 64B 以上不别名回绕读 0 / 写丢弃 ----
        $display("==== T8 BAR0 >=64B offset no alias / no doorbell ====");
        // 先确认 word15 = 0xCAFE_BABE 仍有效 (上面 T5 写入)
        memrd_chk(32'h0000_003C, 4'b1111, 8'h4D, 8'd4, 32'h3333_3333, "word15 before alias test");
        // 0x7C = word31, addr[3:0]=F 但 addr[9:4]!=0: 写丢弃, 读 0, 不得触发 MSI
        t0 = tx_cnt;
        memwr_chk(32'h0000_007C, 4'hF, 32'h1234_5678, 0, "bar0 0x7C write dropped");
        memrd_chk(32'h0000_007C, 4'b1111, 8'h4E, 8'd4, 32'h0000_0000, "bar0 0x7C reads 0");
        repeat (20) @(posedge clk);
        if (tx_cnt !== t0 + 1) begin
            errors = errors + 1;
            $display("FAIL 0x7C full-word write triggered MSI (tx_cnt=%0d)", tx_cnt);
        end
        // 0x40 = word16 -> 同样读 0 写丢弃
        memwr_chk(32'h0000_0040, 4'hF, 32'hDEAD_BEEF, 0, "bar0 0x40 write dropped");
        memrd_chk(32'h0000_0040, 4'b1111, 8'h4F, 8'd4, 32'h0000_0000, "bar0 0x40 reads 0");
        // word15 未被 0x7C 写入别名污染
        memrd_chk(32'h0000_003C, 4'b1111, 8'h50, 8'd4, 32'h3333_3333, "word15 unchanged after 0x7C write");
        // 0xFFC (4KB 最后一个 word): 同样读 0 写丢弃
        memwr_chk(32'h0000_0FFC, 4'hF, 32'h5555_AAAA, 0, "bar0 0xFFC write dropped");
        memrd_chk(32'h0000_0FFC, 4'b1111, 8'h51, 8'd4, 32'h0000_0000, "bar0 0xFFC reads 0");

        // 确认 dev!=0 CfgWr0 没有改动 Command (仍为 0x0006)
        t0 = tx_cnt;
        mk_cfg(8'h04, 8'h00, 8'h10, 8'h52, 8'hF, 8'h00, 8'h00, 10'd1, 8'h01);
        send_tlp(h, 128'd0);
        wait_tx(t0 + 1);
        chk_cpl(t0, 8'h4A, 8'h01, 8'h00, 8'h04, 8'h52, 8'h00, 3'd1, 2'd0);
        ck32("Command unchanged by dev!=0 CfgWr", tx_d[t0][31:0], 32'h0010_0006);

        // ---- Done -------------------------------------------------------
        $display("---------------------------------------------");
        if (errors == 0) $display("SIM_RESULT: PASS ep_tl");
        else             $display("SIM_RESULT: FAIL ep_tl (%0d errors)", errors);
        $finish;
    end
endmodule
