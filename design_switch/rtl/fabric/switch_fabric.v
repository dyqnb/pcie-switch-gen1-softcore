`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// switch_fabric.v -- 3 入 3 出 TLP 交换矩阵 (纯组合选路 + 1 深输出槽)
//
//   dst 编码: 0 = 上行端口(up), 1 = down0, 2 = down1, 3 = 无路由(不应出现)
//
// 结构 (每个输出端口一个 1 深输出槽):
//   * 输入端口把包**保持**在自己的 p2f 接口上, 直到被授权 (i*_rdy 组合给出)。
//   * 每输出槽 round-robin 仲裁 (rr0/rr1/rr2), 高优先级输入持续流量下不会
//     饿死其它输入。
//   * 输出槽满时只反压对应输出; 端口侧各自有 4 深 fq 吸收, 不会形成环状等待。
//   * 吞吐: 每输出每 2 拍 1 个 TLP (收+发), 远高于 Gen1 x1 的线速
//     (最短 TLP 也要 ~10 拍 @2 symbol/clk), 因此不会成为瓶颈。
//-----------------------------------------------------------------------------
module switch_fabric (
    input  wire         clk,
    input  wire         rst_n,

    // 入 0 (up 端口)
    input  wire         i0_vld,
    input  wire [95:0]  i0_hdr,
    input  wire [127:0] i0_dw,
    input  wire [2:0]   i0_ndw,
    input  wire [1:0]   i0_dst,
    output wire         i0_rdy,
    // 入 1 (down0)
    input  wire         i1_vld,
    input  wire [95:0]  i1_hdr,
    input  wire [127:0] i1_dw,
    input  wire [2:0]   i1_ndw,
    input  wire [1:0]   i1_dst,
    output wire         i1_rdy,
    // 入 2 (down1)
    input  wire         i2_vld,
    input  wire [95:0]  i2_hdr,
    input  wire [127:0] i2_dw,
    input  wire [2:0]   i2_ndw,
    input  wire [1:0]   i2_dst,
    output wire         i2_rdy,

    // 出 0 (up 端口)
    output wire         o0_vld,
    output wire [95:0]  o0_hdr,
    output wire [127:0] o0_dw,
    output wire [2:0]   o0_ndw,
    input  wire         o0_rdy,
    // 出 1 (down0)
    output wire         o1_vld,
    output wire [95:0]  o1_hdr,
    output wire [127:0] o1_dw,
    output wire [2:0]   o1_ndw,
    input  wire         o1_rdy,
    // 出 2 (down1)
    output wire         o2_vld,
    output wire [95:0]  o2_hdr,
    output wire [127:0] o2_dw,
    output wire [2:0]   o2_ndw,
    input  wire         o2_rdy
);
    reg         s0_v, s1_v, s2_v;
    reg [95:0]  s0_h, s1_h, s2_h;
    reg [127:0] s0_d, s1_d, s2_d;
    reg [2:0]   s0_n, s1_n, s2_n;

    wire f0 = !s0_v;
    wire f1 = !s1_v;
    wire f2 = !s2_v;

    // ---- round-robin 仲裁: 每个输出独立的轮询指针 ----
    reg [1:0] rr0, rr1, rr2;
    reg a00, a10, a20;
    reg a01, a11, a21;
    reg a02, a12, a22;

    wire c00 = i0_vld && (i0_dst == 2'd0) && f0;
    wire c10 = i1_vld && (i1_dst == 2'd0) && f0;
    wire c20 = i2_vld && (i2_dst == 2'd0) && f0;
    wire c01 = i0_vld && (i0_dst == 2'd1) && f1;
    wire c11 = i1_vld && (i1_dst == 2'd1) && f1;
    wire c21 = i2_vld && (i2_dst == 2'd1) && f1;
    wire c02 = i0_vld && (i0_dst == 2'd2) && f2;
    wire c12 = i1_vld && (i1_dst == 2'd2) && f2;
    wire c22 = i2_vld && (i2_dst == 2'd2) && f2;

    always @(*) begin
        a00 = 1'b0; a10 = 1'b0; a20 = 1'b0;
        case (rr0)
            2'd0: if (c00) a00 = 1'b1; else if (c10) a10 = 1'b1; else if (c20) a20 = 1'b1;
            2'd1: if (c10) a10 = 1'b1; else if (c20) a20 = 1'b1; else if (c00) a00 = 1'b1;
            default: if (c20) a20 = 1'b1; else if (c00) a00 = 1'b1; else if (c10) a10 = 1'b1;
        endcase
    end
    always @(*) begin
        a01 = 1'b0; a11 = 1'b0; a21 = 1'b0;
        case (rr1)
            2'd0: if (c01) a01 = 1'b1; else if (c11) a11 = 1'b1; else if (c21) a21 = 1'b1;
            2'd1: if (c11) a11 = 1'b1; else if (c21) a21 = 1'b1; else if (c01) a01 = 1'b1;
            default: if (c21) a21 = 1'b1; else if (c01) a01 = 1'b1; else if (c11) a11 = 1'b1;
        endcase
    end
    always @(*) begin
        a02 = 1'b0; a12 = 1'b0; a22 = 1'b0;
        case (rr2)
            2'd0: if (c02) a02 = 1'b1; else if (c12) a12 = 1'b1; else if (c22) a22 = 1'b1;
            2'd1: if (c12) a12 = 1'b1; else if (c22) a22 = 1'b1; else if (c02) a02 = 1'b1;
            default: if (c22) a22 = 1'b1; else if (c02) a02 = 1'b1; else if (c12) a12 = 1'b1;
        endcase
    end

    assign i0_rdy = a00 || a01 || a02;
    assign i1_rdy = a10 || a11 || a12;
    assign i2_rdy = a20 || a21 || a22;

    assign o0_vld = s0_v;
    assign o0_hdr = s0_h;
    assign o0_dw  = s0_d;
    assign o0_ndw = s0_n;
    assign o1_vld = s1_v;
    assign o1_hdr = s1_h;
    assign o1_dw  = s1_d;
    assign o1_ndw = s1_n;
    assign o2_vld = s2_v;
    assign o2_hdr = s2_h;
    assign o2_dw  = s2_d;
    assign o2_ndw = s2_n;

    always @(posedge clk) begin
        if (!rst_n) begin
            s0_v <= 1'b0; s1_v <= 1'b0; s2_v <= 1'b0;
            s0_h <= 96'd0; s1_h <= 96'd0; s2_h <= 96'd0;
            s0_d <= 128'd0; s1_d <= 128'd0; s2_d <= 128'd0;
            s0_n <= 3'd0; s1_n <= 3'd0; s2_n <= 3'd0;
            rr0 <= 2'd0; rr1 <= 2'd0; rr2 <= 2'd0;
        end else begin
            // 轮询指针: 授权后从该输入的下一个开始
            if (a00)      rr0 <= 2'd1;
            else if (a10) rr0 <= 2'd2;
            else if (a20) rr0 <= 2'd0;
            if (a01)      rr1 <= 2'd1;
            else if (a11) rr1 <= 2'd2;
            else if (a21) rr1 <= 2'd0;
            if (a02)      rr2 <= 2'd1;
            else if (a12) rr2 <= 2'd2;
            else if (a22) rr2 <= 2'd0;

            // 释放 (与装入不可能同拍: 装入要求槽空)
            if (s0_v && o0_rdy) s0_v <= 1'b0;
            if (s1_v && o1_rdy) s1_v <= 1'b0;
            if (s2_v && o2_rdy) s2_v <= 1'b0;

            if (a00) begin
                s0_v <= 1'b1; s0_h <= i0_hdr; s0_d <= i0_dw; s0_n <= i0_ndw;
            end else if (a10) begin
                s0_v <= 1'b1; s0_h <= i1_hdr; s0_d <= i1_dw; s0_n <= i1_ndw;
            end else if (a20) begin
                s0_v <= 1'b1; s0_h <= i2_hdr; s0_d <= i2_dw; s0_n <= i2_ndw;
            end

            if (a01) begin
                s1_v <= 1'b1; s1_h <= i0_hdr; s1_d <= i0_dw; s1_n <= i0_ndw;
            end else if (a11) begin
                s1_v <= 1'b1; s1_h <= i1_hdr; s1_d <= i1_dw; s1_n <= i1_ndw;
            end else if (a21) begin
                s1_v <= 1'b1; s1_h <= i2_hdr; s1_d <= i2_dw; s1_n <= i2_ndw;
            end

            if (a02) begin
                s2_v <= 1'b1; s2_h <= i0_hdr; s2_d <= i0_dw; s2_n <= i0_ndw;
            end else if (a12) begin
                s2_v <= 1'b1; s2_h <= i1_hdr; s2_d <= i1_dw; s2_n <= i1_ndw;
            end else if (a22) begin
                s2_v <= 1'b1; s2_h <= i2_hdr; s2_d <= i2_dw; s2_n <= i2_ndw;
            end
        end
    end

endmodule
