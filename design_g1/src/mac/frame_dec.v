`timescale 1ns/1ps

//-----------------------------------------------------------------------------
// frame_dec.v -- 接收解帧前端 (可综合)
//
// 职责 (P2 范围 = 解扰 + 有序集检测 + TS 字段捕获):
//   1. 解扰 (Spec 4.2.3): COM 复位 LFSR, SKP 不推进, K 码/TS 符号推进不异或,
//      数据异或+推进 (自同步, 与对端发送 LFSR 相位自动对齐)
//   2. 有序集识别: COM 启动 -> SKP/EIOS/FTS/TS 分类 (SKP 有序集后紧跟的 COM
//      必须作为新有序集起点, 不能当作数据处理)
//   3. TS 字段捕获: Link/Lane/N_FTS/RateId/TrainCtrl/ID, ts_done 脉冲输出
//   4. 逻辑空闲判定: 帧外解扰结果非 00h 计为错误 (失步指示)
//
// P3 将在此模块扩展 TLP/DLLP 帧定界 (STP/SDP/END) 并输出帧流给 dl_rx。
// 规则依据: Spec 2.0 4.2.2 / 4.2.3 / 4.2.4 / 4.2.7
//-----------------------------------------------------------------------------
`include "pcie_ep_params.vh"
module frame_dec #(
    parameter RX_DESCRAM = 1          // 0: 对端未扰码, XOR 旁路 (SCRAM_EN=0)
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        rx_valid,
    input  wire [15:0] rx_data,
    input  wire [1:0]  rx_charisk,
    input  wire        rx_elec_idle,

    output reg         ts_done,       // 完成 16 符号 TS 捕获 (1 拍脉冲)
    output reg         ts_is_ts1,
    output reg  [7:0]  ts_link,
    output reg  [7:0]  ts_lane,
    output reg  [7:0]  ts_nfts,
    output reg  [7:0]  ts_rate,
    output reg  [7:0]  ts_tc,
    output reg         skp_os,        // 收到一个完整 SKP 有序集 (脉冲)
    output reg         eios_os,       // 收到 EIOS (脉冲)
    output reg         sym_idle,      // 帧外收到逻辑空闲符号 00h (脉冲, 逐符号)
    output reg         sym_err,       // 帧外非 00 数据符号 / 异常 (脉冲)
    output reg  [1:0]  idle_syms,     // 本拍收到的逻辑空闲符号数 (0/1/2, SKP 不计)
    output reg         non_idle_sym,  // 本拍收到非空闲非 SKP 符号 (TS/帧等)
    // DLLP 帧捕获 (P3): 帧结束时脉冲, 给出 type 字节
    output reg         dllp_vld,
    output reg  [7:0]  dllp_type,
    output reg  [47:0] dllp_data,      // vld 时的完整 6 字节帧
    // 解扰后符号流 (组合输出, 供 dl_rx 做帧定界; TS 有序集期间无意义)
    // 解扰后符号流 (寄存一拍输出, 避免 frame_dec/dl_rx 评估顺序竞态;
    // TS 内符号跳过)
    output reg  [7:0]  dec_sym_a,
    output reg         dec_k_a,
    output reg  [7:0]  dec_sym_b,
    output reg         dec_k_b
);

    localparam [2:0] OS_NONE=3'd0, OS_PEND=3'd1, OS_TS=3'd2,
                     OS_SKP=3'd3, OS_EIOS=3'd4, OS_FTS=3'd5;

    reg [15:0] lfsr;
    reg [2:0]  os;
    reg [4:0]  os_idx;
    reg [7:0]  f_link, f_lane, f_nfts, f_rate, f_tc, f_id;
    // DLLP 帧跟踪: SDP + 6 内容 + END
    reg        in_dllp;
    reg  [2:0] dllp_cnt;
    reg  [47:0] dllp_shift;

    // ------------------------------------------------------------------
    // 单符号处理 (blocking, 顺序调用 2 次)
    // 勘误 E38: dec_sym_a/b 直接由 do_sym 的精确解扰结果寄存输出, 删除旧重复组合
    // lfsr_n 路径 (旧路径在 sym_a=SKP/COM 时未抑制推进/未复位, 奇数对齐 SKP 坏符号)
    // ------------------------------------------------------------------
    task do_sym;
        input  [7:0] sym;
        input        k;
        output [7:0] out_sym;
        output       out_k;
        output       out_idle;
        output       out_non_idle;
        output       out_skip;   // E44: 1=该符号不下传 dl_rx (帧内残留 SKP)
        reg    [7:0] d;
        reg          is_com, is_skp;
        integer      adv_i;
        begin
            out_sym      = 8'h00;
            out_k        = 1'b0;
            out_idle     = 1'b0;
            out_non_idle = 1'b0;
            out_skip     = 1'b0;
            is_com = k && (sym == `PCIE_COM);
            is_skp = k && (sym == `PCIE_SKP);

            // E44: 帧 (DLLP/TLP) 数据流中残留的 SKP 不下传 dl_rx -- 弹性缓冲删除
            // 后 SKP OS 可能拆散嵌入任意帧间, dl_rx 视其为不存在 (Spec 4.2.7)
            if (is_skp && in_dllp) begin
                out_skip = 1'b1;
            end else begin
                out_skip = 1'b0;
            end

            // ---- 解扰 (串行 Galois 推进, 与 tb_sym_mon 参考实现一致) ----
            if (is_com) begin
                d = sym;
                lfsr = 16'hFFFF;                       // COM 复位 LFSR
            end else if (is_skp) begin
                d = sym;                               // SKP 不推进
            end else begin
                if (k || (os == OS_TS) || (os == OS_PEND) || !RX_DESCRAM) d = sym;
                else begin
                    d = sym ^ {lfsr[8], lfsr[9], lfsr[10], lfsr[11],
                               lfsr[12], lfsr[13], lfsr[14], lfsr[15]};
                end
                for (adv_i = 0; adv_i < 8; adv_i = adv_i + 1) begin
                    lfsr = {lfsr[14:5], lfsr[4] ^ lfsr[15], lfsr[3] ^ lfsr[15],
                            lfsr[2] ^ lfsr[15], lfsr[1], lfsr[0], lfsr[15]};
                end
            end

            // ---- DLLP 帧定界与捕获 (Spec 4.2.2: SDP + 6 + END) ----
            if (!in_dllp) begin
                if (k && (sym == `PCIE_SDP)) begin
                    in_dllp  = 1'b1;
                    dllp_cnt = 3'd0;
                end
            end else if (k && (sym == `PCIE_END)) begin
                in_dllp = 1'b0;
                dllp_vld   <= 1'b1;                       // END 到来, 帧完成
                dllp_data  <= dllp_shift;
            end else begin
                if (dllp_cnt == 3'd0) dllp_type <= d;    // 帧内第 1 字节 = type
                dllp_shift = {d, dllp_shift[47:8]};
                dllp_cnt   = dllp_cnt + 3'd1;
                if (dllp_cnt == 3'd5) begin
                    dllp_vld  <= 1'b1;                    // CRC_hi 收到
                    dllp_data <= dllp_shift;
                end
            end

            if ($test$plusargs("QDBG"))
                $display("[%t] FDDEC: lfsr=%04h sym=%02x k=%b os=%0d", $time, lfsr, sym, k, os);

            // ---- 有序集退出边界 (SKP/EIOS/FTS 结束后首符号即时回归 OS_NONE) ----
            if (os == OS_SKP && !is_com && !is_skp) begin
                os = OS_NONE;
            end else if (os == OS_EIOS && !is_com && !(k && (sym == `PCIE_IDL))) begin
                os = OS_NONE;
            end else if (os == OS_FTS && !is_com && !(k && (sym == `PCIE_FTS))) begin
                os = OS_NONE;
            end

            // ---- 有序集识别 ----
            if (is_com) begin
                os     = OS_PEND;
                os_idx = 5'd0;
            end else if (os == OS_PEND) begin
                if (is_skp) begin
                    os = OS_SKP;
                end else if (k && (sym == `PCIE_IDL)) begin
                    os = OS_EIOS;
                    eios_os <= 1'b1;
                    out_non_idle = 1'b1;
                end else if (k && (sym == `PCIE_FTS)) begin
                    os = OS_FTS;
                    out_non_idle = 1'b1;
                end else begin
                    os = OS_TS; os_idx = 5'd2;         // 符号 1 已捕获, 下一个是符号 2
                    f_link = d;
                    out_non_idle = 1'b1;
                end
            end else if (os == OS_TS) begin
                out_non_idle = 1'b1;
                case (os_idx)
                    5'd2: f_lane = d;
                    5'd3: f_nfts = d;
                    5'd4: f_rate = d;
                    5'd5: f_tc   = d;
                    5'd15: begin
                        f_id = d;
                        // ID 判类型; 未知 ID 不产生 ts_done
                        if (f_id == `PCIE_TS1_ID || f_id == `PCIE_TS2_ID) begin
                            ts_done   <= 1'b1;
                            ts_is_ts1 <= (f_id == `PCIE_TS1_ID);
                            ts_link   <= f_link;
                            ts_lane   <= f_lane;
                            ts_nfts   <= f_nfts;
                            ts_rate   <= f_rate;
                            ts_tc     <= f_tc;
                        end
                        os = OS_NONE;
                    end
                    default: ;
                endcase
                os_idx = os_idx + 5'd1;
            end else if (os == OS_SKP) begin
                skp_os <= 1'b1;                         // SKP 有序集完整 (COM+1..5 SKP)
            end else if (os == OS_EIOS || os == OS_FTS) begin
                out_non_idle = 1'b1;
            end else begin
                // OS_NONE: 逻辑空闲或 DLLP/TLP 符号流 -> 精确送 dl_rx
                out_sym = d;
                out_k   = k;
                if (!k && (d == 8'h00)) begin
                    sym_idle <= 1'b1;
                    out_idle  = 1'b1;
                end else begin
                    sym_err      <= 1'b1;
                    out_non_idle  = 1'b1;
                end
            end
        end
    endtask

    // ------------------------------------------------------------------
    // 主时序 (时序优化: 入口 1 拍打拍吸收 GT RXDATA Tcko + 边缘长布线)
    // ------------------------------------------------------------------
    reg        rx_valid_r, rx_elec_idle_r;
    reg [15:0] rx_data_r;
    reg [1:0]  rx_charisk_r;
    reg [7:0]  d_a, d_b;
    reg        ka_o, kb_o, idl_a, idl_b, nidl_a, nidl_b;
    reg        sk_a, sk_b;         // E44: 帧内残留 SKP 标记
    reg        skip_a, skip_b;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_valid_r <= 1'b0; rx_elec_idle_r <= 1'b1;
            rx_data_r  <= 16'h0000; rx_charisk_r <= 2'b00;
            lfsr <= 16'hFFFF; os <= OS_NONE; os_idx <= 5'd0;
            f_link <= 8'h00; f_lane <= 8'h00; f_nfts <= 8'h00;
            f_rate <= 8'h00; f_tc <= 8'h00; f_id <= 8'h00;
            ts_done <= 1'b0; ts_is_ts1 <= 1'b0;
            ts_link <= 8'h00; ts_lane <= 8'h00; ts_nfts <= 8'h00;
            ts_rate <= 8'h00; ts_tc <= 8'h00;
            skp_os <= 1'b0; eios_os <= 1'b0;
            sym_idle <= 1'b0; sym_err <= 1'b0;
            idle_syms <= 2'd0; non_idle_sym <= 1'b0;
            dllp_vld <= 1'b0; dllp_type <= 8'h00;
            in_dllp <= 1'b0; dllp_cnt <= 3'd0; dllp_shift <= 48'd0;
            dec_sym_a <= 8'h00; dec_k_a <= 1'b0;
            dec_sym_b <= 8'h00; dec_k_b <= 1'b0;
            sk_a <= 1'b0; sk_b <= 1'b0;
            skip_a <= 1'b0; skip_b <= 1'b0;
        end else begin
            rx_valid_r     <= (rx_valid === 1'b1);
            rx_elec_idle_r <= rx_elec_idle;
            rx_data_r      <= rx_data;
            rx_charisk_r   <= rx_charisk;

            ts_done <= 1'b0; skp_os <= 1'b0; eios_os <= 1'b0;
            sym_idle <= 1'b0; sym_err <= 1'b0;
            idle_syms <= 2'd0; non_idle_sym <= 1'b0;
            dllp_vld <= 1'b0;

            if (!rx_valid_r || rx_elec_idle_r) begin
                // 链路无效: 丢弃进行中的状态 (LFSR 保留, COM 会重新同步)
                os <= OS_NONE;
                in_dllp <= 1'b0;
                dec_sym_a <= 8'h00; dec_k_a <= 1'b0;
                dec_sym_b <= 8'h00; dec_k_b <= 1'b0;
                skip_a <= 1'b0; skip_b <= 1'b0;
                idle_syms <= 2'd0; non_idle_sym <= 1'b0;
            end else begin
                do_sym(rx_data_r[7:0],  rx_charisk_r[0], d_a, ka_o, idl_a, nidl_a, sk_a);
                do_sym(rx_data_r[15:8], rx_charisk_r[1], d_b, kb_o, idl_b, nidl_b, sk_b);
                // E44: skip 的符号向 dl_rx 输出"无符号" (sym=00,k=0 会破坏链路 --
                // 改为重发上一个有效符号? 不 -- dl_rx 增加 skip_en 握手太复杂;
                // 方案: skip 符号用 k=1, sym=SKP 下传, dl_rx 在 F_DLLP/F_TLP 中跳过)
                dec_sym_a    <= sk_a ? `PCIE_SKP : d_a;
                dec_k_a      <= sk_a ? 1'b1 : ka_o;
                dec_sym_b    <= sk_b ? `PCIE_SKP : d_b;
                dec_k_b      <= sk_b ? 1'b1 : kb_o;
                idle_syms    <= (sk_a || sk_b) ? 2'd0 : {1'b0, idl_a} + {1'b0, idl_b};
                non_idle_sym <= (sk_a || sk_b) ? 1'b0 : (nidl_a || nidl_b);
                skip_a <= sk_a;
                skip_b <= sk_b;
            end
        end
    end

endmodule
