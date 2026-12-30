`timescale 1ns/1ps

//-----------------------------------------------------------------------------
// ts_gen.v -- TS 有序集符号发生器 (纯组合)
//
// 输入 TS 类型与符号序号，输出该符号的 {值, K码标记, 不扰码标记}。
// 依据: Spec 2.0 Table 4-2 (TS1) / Table 4-3 (TS2) / 4.2.3 (TS 符号不扰码)
//
// 字段序: 0=COM  1=Link  2=Lane  3=N_FTS  4=RateId  5=TrainCtrl  6..15=ID
// 注意: Link/Lane 若取 PAD(K23.7) 值，k 输出自动置 1 (PAD 是 K 码，必须带 charisk)
//-----------------------------------------------------------------------------
`include "pcie_ep_params.vh"
module ts_gen (
    input  wire       ts1_sel,     // 1=TS1(D10.2) 0=TS2(D5.2)
    input  wire [3:0] idx,         // 符号序号 0..15
    input  wire [7:0] link,
    input  wire [7:0] lane,
    input  wire [7:0] nfts,
    output reg  [7:0] sym,
    output reg        k,           // K 码 (决定 PIPE charisk)
    output reg        noscr        // 不扰码 (TS 符号推进 LFSR 但不异或)
);
    always @(*) begin
        case (idx)
            4'd0: begin sym = `PCIE_COM; k = 1'b1; noscr = 1'b1; end
            4'd1: begin sym = link;      k = (link == `PCIE_PAD); noscr = 1'b1; end
            4'd2: begin sym = lane;      k = (lane == `PCIE_PAD); noscr = 1'b1; end
            4'd3: begin sym = nfts;      k = 1'b0; noscr = 1'b1; end
            4'd4: begin sym = 8'h02;     k = 1'b0; noscr = 1'b1; end // RateId (Spec 2.0 Table 4-2): bit0=Reserved(0), bit1=2.5GT/s(1)
                                                                          // 真主机实测 0x0E (bit1/2/3=Gen1/2/3, bit0=0), Xilinx RP 实测 0x02; 纠正旧 E25 误改 0x01
            4'd5: begin sym = 8'h00;     k = 1'b0; noscr = 1'b1; end // TrainCtrl: 0
            default: begin
                sym = ts1_sel ? `PCIE_TS1_ID : `PCIE_TS2_ID;
                k = 1'b0; noscr = 1'b1;
            end
        endcase
    end
endmodule
