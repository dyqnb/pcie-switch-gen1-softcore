`timescale 1ns/1ps

//-----------------------------------------------------------------------------
// ts_chk.v -- TS 连续性计数与训练事件生成 (可综合)
//
// 输入 frame_dec 捕获的 TS 字段 (ts_done 脉冲式), 维护 "连续相同 TS" 计数,
// 并按 LTSSM 各状态所需条件生成粘滞事件标志 (ltssm 消费后用 chk_clr 清除)。
//
// 事件定义 (Spec 2.0 4.2.6):
//   ev_poll : 连续 8 个 TS1/TS2 (Link=PAD,Lane=PAD, ComplianceRx=0)
//             -> Polling.Active -> Polling.Config
//   ev_pcfg : 连续 8 个 TS2 (PAD,PAD) -> Polling.Config -> Configuration
//   ev_lw1  : 连续 2 个 TS1 (Link!=PAD, Lane=PAD), 捕获 Link/N_FTS
//             -> 上游 LW.Start -> LW.Accept
//   ev_lw2  : 连续 2 个 TS1 (Link==lw_link, Lane!=PAD), 捕获 Lane
//             -> 上游 LW.Accept -> Lanenum.Wait
//   ev_ln   : 连续 2 个 TS2 (Link==lw_link, Lane==lw_lane)
//             -> 上游 Lanenum.Wait/Accept -> Complete
//   ev_cpl8 : 连续 8 个 TS2 (Link/Lane 匹配) -> Complete -> L0
//
// 连续计数规则: 与上一 TS 的全部字段一致则 +1, 否则清 1;
// SKP 有序集不打断连续性 (Spec 4.2.7) —— ts_done 不因 SKP 产生, 计数自然保持。
//-----------------------------------------------------------------------------
`include "pcie_ep_params.vh"
module ts_chk (
    input  wire        clk,
    input  wire        rst_n,
    // frame_dec 接口
    input  wire        ts_done,
    input  wire        ts_is_ts1,
    input  wire [7:0]  ts_link,
    input  wire [7:0]  ts_lane,
    input  wire [7:0]  ts_nfts,
    input  wire [7:0]  ts_rate,
    input  wire [7:0]  ts_tc,
    // ltssm 接口
    input  wire        chk_clr,          // 状态切换时清粘滞标志与计数
    output reg         ev_poll,
    output reg         ev_pcfg,
    output reg         ev_lw1,
    output reg         ev_lw2,
    output reg         ev_ln,
    output reg         ev_cpl8,
    output reg         ev_rec_ts1,       // 连续 2 个 TS1(lw_link, lw_lane) -> Idle 期进 Recovery
    output reg         ev_rec2,          // 连续 2 个 TS1/TS2(lw_link, lw_lane) -> L0 进 Recovery
    output reg         ev_rec8,          // 连续 8 个 TS1/TS2(lw_link, lw_lane) -> RcvrLock 退出
    output reg  [7:0]  lw_link,          // 捕获的对端 Link 号
    output reg  [7:0]  lw_lane,          // 捕获的对端 Lane 号 (lw2 时)
    output reg  [7:0]  peer_nfts         // 捕获的对端 N_FTS (供发送回显)
);
    reg [7:0] cnt;
    reg       l_ts1, l_ispad;
    reg [7:0] l_link, l_lane, l_nfts, l_rate, l_tc;

    wire       same = ts_done && (ts_is_ts1 == l_ts1) && (ts_link == l_link) &&
                      (ts_lane == l_lane) && (ts_nfts == l_nfts) &&
                      (ts_rate == l_rate) && (ts_tc == l_tc);
    wire [7:0] c = same ? (cnt + 8'd1) : 8'd1;
    wire       is_pad_link = (ts_link == `PCIE_PAD);
    wire       is_pad_lane = (ts_lane == `PCIE_PAD);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt <= 8'd0;
            l_ts1 <= 1'b0; l_ispad <= 1'b0;
            l_link <= 8'h00; l_lane <= 8'h00; l_nfts <= 8'h00;
            l_rate <= 8'h00; l_tc <= 8'h00;
            ev_poll <= 1'b0; ev_pcfg <= 1'b0;
            ev_lw1 <= 1'b0; ev_lw2 <= 1'b0; ev_ln <= 1'b0; ev_cpl8 <= 1'b0;
            ev_rec_ts1 <= 1'b0; ev_rec2 <= 1'b0; ev_rec8 <= 1'b0;
            lw_link <= 8'h00; lw_lane <= 8'h00; peer_nfts <= 8'hFF;
        end else begin
            if (chk_clr) begin
                cnt <= 8'd0;
                ev_poll <= 1'b0; ev_pcfg <= 1'b0;
                ev_lw1 <= 1'b0; ev_lw2 <= 1'b0; ev_ln <= 1'b0; ev_cpl8 <= 1'b0;
                ev_rec_ts1 <= 1'b0; ev_rec2 <= 1'b0; ev_rec8 <= 1'b0;
            end

            if (ts_done) begin
                cnt <= c;
                l_ts1 <= ts_is_ts1; l_ispad <= is_pad_link;
                l_link <= ts_link; l_lane <= ts_lane; l_nfts <= ts_nfts;
                l_rate <= ts_rate; l_tc <= ts_tc;

                // 对端 N_FTS 记录 (PAD TS 阶段捕获, 发送回显用)
                if (is_pad_link && is_pad_lane) peer_nfts <= ts_nfts;

                // ---- 事件 (c 为本 TS 后的连续计数) ----
                if (c >= 8'd8 && is_pad_link && is_pad_lane && !ts_tc[4])
                    ev_poll <= 1'b1;                          // TS1/TS2 PAD, ComplianceRx=0
                if (c >= 8'd8 && !ts_is_ts1 && is_pad_link && is_pad_lane)
                    ev_pcfg <= 1'b1;                          // 连续 8 个 TS2 (PAD,PAD)
                if (c >= 8'd2 && ts_is_ts1 && !is_pad_link && is_pad_lane) begin
                    ev_lw1  <= 1'b1;
                    lw_link <= ts_link;
                    peer_nfts <= ts_nfts;
                end
                if (c >= 8'd2 && ts_is_ts1 && (ts_link == lw_link) && !is_pad_lane) begin
                    ev_lw2 <= 1'b1;
                    lw_lane <= ts_lane;
                end
                if (c >= 8'd2 && !ts_is_ts1 && (ts_link == lw_link) && (ts_lane == lw_lane))
                    ev_ln <= 1'b1;
                if (c >= 8'd8 && !ts_is_ts1 && (ts_link == lw_link) && (ts_lane == lw_lane))
                    ev_cpl8 <= 1'b1;
                // E37: Recovery 事件 (匹配已分配的 Link/Lane)
                if (c >= 8'd2 && ts_is_ts1 && !is_pad_link && !is_pad_lane &&
                    (ts_link == lw_link) && (ts_lane == lw_lane))
                    ev_rec_ts1 <= 1'b1;
                if (c >= 8'd2 && !is_pad_link && !is_pad_lane &&
                    (ts_link == lw_link) && (ts_lane == lw_lane))
                    ev_rec2 <= 1'b1;
                if (c >= 8'd8 && !is_pad_link && !is_pad_lane &&
                    (ts_link == lw_link) && (ts_lane == lw_lane))
                    ev_rec8 <= 1'b1;
            end
        end
    end

endmodule
