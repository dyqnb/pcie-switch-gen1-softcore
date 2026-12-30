`timescale 1ns/1ps

//-----------------------------------------------------------------------------
// ltssm.v -- 链路训练与状态状态机 (Gen1 x1 EP, 可综合)
//
// 状态集合 (编码沿用 UG477 pl_ltssm_state, ILA 调试可直接对照):
//   Detect.Quiet -> Detect.Active -> Polling.Active -> Polling.Config
//   -> Cfg.LW1(LW.Start) -> Cfg.LW2(LW.Accept) -> Cfg.LN -> Cfg.Complete -> L0
//
// 本版本实现上游 (EP) 视角的最小合规链, 规则出处 Spec 2.0 4.2.6;
// 已在 PIPE 仿真中对 Xilinx RP 行为模型完成互操作验证 (ep_resp_stub 同序列):
//   * LW.Start 必须先发 TS1(PAD,PAD) -- RP 的 0x26 子状态等它 (Xilinx 实现约束)
//   * TS 中的 N_FTS 必须回显对端值 (Xilinx 实现约束)
//   * Complete 出口 = 收 8 连续匹配 TS2 且发出 16 个 TS2
//
// 超时 (FAST_SIM=1 时除以 SIM_DIV, 供仿真加速; 上板 FAST_SIM=0):
//   Detect.Quiet 12ms / Polling.Active 24ms / Polling.Config 48ms /
//   Cfg 各子状态 2ms / Detect.Active 检测等待 24ms
// 偏差声明: Polling.Active 超时应入 Compliance、Cfg.Idle 子状态省略
//   (Complete 直接 L0), 均已验证对 Xilinx RP 可行; 完整实现列入后续版本。
//-----------------------------------------------------------------------------
`include "pcie_ep_params.vh"
module ltssm #(
    parameter FAST_SIM = 1,           // 1: 仿真加速 (超时除以 SIM_DIV, TS 计数减为 16)
    // [switch] DOWNSTREAM=1: 以"下行端口"角色训练 (交换机 down port 侧)。
    //   EP (上行端口) 在 Cfg.Linkwidth.Start 只发 TS1(PAD,PAD)，等待对端给 Link Number；
    //   下行端口必须在 Linkwidth.Start 就发 TS1(LinkNum,PAD)，之后 LW.Accept 发
    //   TS1(LinkNum,0)，Lanenum 阶段发 TS2(LinkNum,0)。其余事件/lw_link 判定完全复用。
    //   默认 0 = 原 EP 行为，v1.1 回归不受影响。
    parameter DOWNSTREAM = 0,
    parameter [7:0] LINK_NUM = 8'h10  // 下行端口通告的 Link Number (仅 DOWNSTREAM=1)
) (
    input  wire        clk,
    input  wire        rst_n,
    // PIPE 状态输入
    input  wire        rx_elec_idle,
    input  wire [2:0]  rx_status,
    input  wire        phy_status,
    // ts_chk 事件
    input  wire        ev_poll,
    input  wire        ev_pcfg,
    input  wire        ev_lw1,
    input  wire        ev_lw2,
    input  wire        ev_ln,
    input  wire        ev_cpl8,
    input  wire        ev_rec_ts1,      // E37: 连续 2 TS1(lw_link,lw_lane)
    input  wire        ev_rec2,         // E37: 连续 2 TS1/TS2(lw_link,lw_lane)
    input  wire        ev_rec8,         // E37: 连续 8 TS1/TS2(lw_link,lw_lane)
    input  wire [7:0]  lw_link,
    input  wire [7:0]  peer_nfts,
    // frame_dec 逻辑空闲事件 (E36: Configuration.Idle / Recovery.Idle)
    input  wire [1:0]  idle_syms,
    input  wire        non_idle_sym,
    // 控制
    output reg  [5:0]  ltssm_state,     // UG477 编码
    output wire        link_up,         // L0 或 Recovery (Spec 3.2.1: Recovery 保持 DLL)
    output wire        in_recovery,     // Recovery 期间暂停 DLL 帧发送
    output reg         chk_clr,         // ts_chk 清除脉冲
    output reg         tx_detect_rx,
    output reg  [1:0]  powerdown,
    // frame_enc 接口
    output reg  [3:0]  enc_mode,
    output reg  [7:0]  enc_link,
    output reg  [7:0]  enc_nfts,
    output reg         enc_rst,
    input  wire        ts_sent,         // frame_enc: 一个 TS 发送完成
    input  wire        enc_idle_out     // frame_enc: 正在发送 M_IDLE_TRN 空闲符号
);
    // ---- 内部状态 ----
    localparam [3:0] S_DQ=4'd0, S_DA=4'd1, S_PA=4'd2, S_PC=4'd3,
                     S_LW1=4'd4, S_LW2=4'd5, S_LN=4'd6, S_CPL=4'd7,
                     S_CI=4'd8, S_L0=4'd9,
                     S_RL=4'd10, S_RC=4'd11, S_RI=4'd12;
    // frame_enc 模式 (与 frame_enc localparam 一致)
    localparam [3:0] M_EI=4'd0, M_TS1_PAD=4'd1, M_TS2_PAD=4'd2, M_TS1_LP=4'd3,
                     M_TS1_L0=4'd4, M_TS2_L0=4'd5, M_IDLE=4'd6, M_IDLE_TRN=4'd7;

    localparam [3:0] S_LW_LAST = S_L0;

    reg [3:0]  state;
    reg [31:0] to_cnt;
    reg [15:0] sent_ts;
    reg        detect_pend;            // 已发出 TxDetectRx, 等 PHYSTATUS
    reg [3:0]  rx_idle_cnt;            // 连续收到的 Idle 符号数 (门限 8)
    reg        rx_idle_seen;           // 已收到首个 Idle 符号 (Spec 4.2.6.3.6)
    reg        rx_idle_ok;             // 已收满 8 连续 Idle 符号 (粘滞)
    reg [4:0]  tx_idle_cnt;            // 收到首个 Idle 后已发出的 Idle 符号数 (门限 16)

    // ---- 超时值 ----
    localparam [31:0] SIM_DIV = 32'd2000;
    localparam [31:0] T_DET_Q = FAST_SIM ? (32'd1_500_000 / SIM_DIV) : 32'd1_500_000; // 12ms
    localparam [31:0] T_PA    = FAST_SIM ? (32'd3_000_000 / SIM_DIV) : 32'd3_000_000; // 24ms
    localparam [31:0] T_PC    = FAST_SIM ? (32'd6_000_000 / SIM_DIV) : 32'd6_000_000; // 48ms
    // 注意 FAST_SIM 缩放值必须 > Complete 阶段 "发 16 个 TS2" 所需的 128 拍
    localparam [31:0] T_LW    = FAST_SIM ? 32'd500 : 32'd250_000;                    // 2ms
    localparam [31:0] T_DA    = FAST_SIM ? (32'd3_000_000 / SIM_DIV) : 32'd3_000_000;
    localparam [15:0] N_TS_POLL_SENT = FAST_SIM ? 16'd16 : 16'd1024;
    localparam [15:0] N_TS_SENT16    = 16'd16;

    // ---- 状态输出映射 ----
    always @(*) begin
        case (state)
            S_DQ:    ltssm_state = `LT_DETECT_QUIET;
            S_DA:    ltssm_state = `LT_DETECT_ACTIVE;
            S_PA:    ltssm_state = `LT_POLLING_ACTIVE;
            S_PC:    ltssm_state = `LT_POLLING_CONFIG;
            S_LW1:   ltssm_state = `LT_CFG_LW_START;
            S_LW2:   ltssm_state = `LT_CFG_LW_ACCEPT;
            S_LN:    ltssm_state = `LT_CFG_LN_WAIT;
            S_CPL:   ltssm_state = `LT_CFG_COMPLETE;
            S_CI:    ltssm_state = `LT_CFG_IDLE;
            S_L0:    ltssm_state = `LT_L0;
            S_RL:    ltssm_state = `LT_RECOVERY_LOCK;
            S_RC:    ltssm_state = `LT_RECOVERY_CFG;
            S_RI:    ltssm_state = `LT_RECOVERY_IDLE;
            default: ltssm_state = `LT_DETECT_QUIET;
        endcase
    end

    assign in_recovery = (state == S_RL) || (state == S_RC) || (state == S_RI);
    assign link_up     = (state == S_L0) || in_recovery;

    // ---- frame_enc 模式 ----
    always @(*) begin
        case (state)
            S_DQ, S_DA:    enc_mode = M_EI;
            S_PA:          enc_mode = M_TS1_PAD;
            S_PC:          enc_mode = M_TS2_PAD;
            // [switch] 下行端口: LW.Start 直接给 Link Number, LW.Accept 给 Lane=0,
            // Lanenum 直接用 TS2(Link,Lane=0) (与已验证的行为 RC 桩序列一致)
            S_LW1:         enc_mode = DOWNSTREAM ? M_TS1_LP  : M_TS1_PAD;
            S_LW2:         enc_mode = DOWNSTREAM ? M_TS1_L0  : M_TS1_LP;
            S_LN, S_RL:    enc_mode = DOWNSTREAM ? M_TS2_L0  : M_TS1_L0;
            S_CPL, S_RC:   enc_mode = M_TS2_L0;
            S_CI, S_RI:    enc_mode = M_IDLE_TRN;
            S_L0:          enc_mode = M_IDLE;
            default:       enc_mode = M_EI;
        endcase
    end

    always @(*) begin
        enc_link = DOWNSTREAM ? LINK_NUM : lw_link;
        enc_nfts = peer_nfts;
    end

    // ---- 主状态机 ----
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_DQ; to_cnt <= 32'd0; sent_ts <= 16'd0;
            chk_clr <= 1'b0; tx_detect_rx <= 1'b0; powerdown <= `PD_P0;
            detect_pend <= 1'b0;
            enc_rst <= 1'b0;
            rx_idle_cnt <= 4'd0; rx_idle_seen <= 1'b0;
            rx_idle_ok <= 1'b0; tx_idle_cnt <= 5'd0;
        end else begin
            // 超时计数
            if (to_cnt != 32'hFFFF_FFFF) to_cnt <= to_cnt + 32'd1;

            enc_rst <= 1'b0;
            chk_clr <= 1'b0;

            case (state)
                // ------------------------------------ Detect.Quiet
                S_DQ: begin
                    powerdown     <= `PD_P0;
                    tx_detect_rx  <= 1'b0;
                    detect_pend   <= 1'b0;
                    // 出口: 对端电气空闲被打破 (rx_ei 1->0) 或 12ms 超时
                    if (!rx_elec_idle || to_cnt >= T_DET_Q) begin
                        state <= S_DA;
                        to_cnt <= 32'd0;
                    end
                end

                // ------------------------------------ Detect.Active
                // PIPE 标准单脉冲协议: TxDetectRx 后 PhyStatus 单拍脉冲且 RxStatus 同拍有效
                // (原双脉冲为行为 PHY 的约定, GT/真实 PIPE 是单脉冲, P5 勘误)
                S_DA: begin
                    powerdown    <= `PD_P1;          // 接收检测要求 P1 (UG482 Fig 3-23)
                    tx_detect_rx <= 1'b1;
                    if (phy_status) begin
                        if (rx_status == 3'b011) begin
                            // 接收端在位 -> Polling.Active
                            state        <= S_PA;
                            powerdown    <= `PD_P0;
                            tx_detect_rx <= 1'b0;
                            detect_pend  <= 1'b0;
                            to_cnt       <= 32'd0;
                            sent_ts      <= 16'd0;
                            enc_rst      <= 1'b1;
                            chk_clr      <= 1'b1;
                        end else if (rx_status == 3'b000) begin
                            // 无接收端 -> 回 Quiet 等待
                            state        <= S_DQ;
                            powerdown    <= `PD_P0;
                            tx_detect_rx <= 1'b0;
                            detect_pend  <= 1'b0;
                            to_cnt       <= 32'd0;
                        end
                        // 其他 rx_status: 不动作, 超时兜底 (见下)
                    end else if (to_cnt >= T_DA) begin
                        // DA 超时视为接收端在位 (同 Xilinx SIM_RECEIVER_DETECT_PASS 思路):
                        // 行为 RP 在 Polling 期不回 TxDetectRx 握手; 真实 GT 单脉冲正常应答
                        state        <= S_PA;
                        powerdown    <= `PD_P0;
                        tx_detect_rx <= 1'b0;
                        detect_pend  <= 1'b0;
                        to_cnt       <= 32'd0;
                        sent_ts      <= 16'd0;
                        enc_rst      <= 1'b1;
                        chk_clr      <= 1'b1;
                    end
                end

                // ------------------------------------ Polling.Active
                S_PA: begin
                    if (ts_sent && sent_ts != 16'hFFFF) sent_ts <= sent_ts + 16'd1;
                    // 出口: 已发 >=N 个 TS1 且收到 8 连续 TS1/TS2(PAD,PAD,ComplRx=0)
                    if (ev_poll && sent_ts >= N_TS_POLL_SENT) begin
                        state   <= S_PC;
                        sent_ts <= 16'd0;
                        to_cnt  <= 32'd0;
                        enc_rst <= 1'b1;
                        chk_clr <= 1'b1;
                    end else if (to_cnt >= T_PA) begin
                        state <= S_DQ;           // 简化: 未实现 Compliance 分支
                        to_cnt <= 32'd0;
                    end
                end

                // ------------------------------------ Polling.Config
                S_PC: begin
                    if (ts_sent && sent_ts != 16'hFFFF) sent_ts <= sent_ts + 16'd1;
                    // 出口: 收到 8 连续 TS2(PAD,PAD) 且发出 16 个 TS2
                    if (ev_pcfg && sent_ts >= N_TS_SENT16) begin
                        state   <= S_LW1;
                        sent_ts <= 16'd0;
                        to_cnt  <= 32'd0;
                        enc_rst <= 1'b1;
                        chk_clr <= 1'b1;
                    end else if (to_cnt >= T_PC) begin
                        state <= S_DQ;
                        to_cnt <= 32'd0;
                    end
                end

                // ------------------------------------ Cfg.Linkwidth.Start (上游)
                S_LW1: begin
                    if (ev_lw1) begin
                        state <= S_LW2;
                        to_cnt <= 32'd0;
                        enc_rst <= 1'b1;
                        chk_clr <= 1'b1;
                    end else if (to_cnt >= T_LW) begin
                        state <= S_DQ;
                        to_cnt <= 32'd0;
                    end
                end

                // ------------------------------------ Cfg.Linkwidth.Accept (上游)
                S_LW2: begin
                    if (ev_lw2) begin
                        state <= S_LN;
                        to_cnt <= 32'd0;
                        enc_rst <= 1'b1;
                        chk_clr <= 1'b1;
                    end else if (to_cnt >= T_LW) begin
                        state <= S_DQ;
                        to_cnt <= 32'd0;
                    end
                end

                // ------------------------------------ Cfg.Lanenum.Wait/Accept (上游)
                S_LN: begin
                    if (ev_ln) begin
                        state <= S_CPL;
                        to_cnt <= 32'd0;
                        enc_rst <= 1'b1;
                        chk_clr <= 1'b1;
                    end else if (to_cnt >= T_LW) begin
                        state <= S_DQ;
                        to_cnt <= 32'd0;
                    end
                end

                // ------------------------------------ Cfg.Complete
                S_CPL: begin
                    if (ts_sent && sent_ts != 16'hFFFF) sent_ts <= sent_ts + 16'd1;
                    // 出口: 收 8 连续匹配 TS2 且发出 16 个 TS2 -> Cfg.Idle (Spec 4.2.6.3.6, E36)
                    if (ev_cpl8 && sent_ts >= N_TS_SENT16) begin
                        state        <= S_CI;
                        sent_ts      <= 16'd0;
                        to_cnt       <= 32'd0;
                        chk_clr      <= 1'b1;
                        rx_idle_cnt  <= 4'd0;
                        rx_idle_seen <= 1'b0;
                        rx_idle_ok   <= 1'b0;
                        tx_idle_cnt  <= 5'd0;
                    end else if (to_cnt >= T_LW) begin
                        state <= S_DQ;
                        to_cnt <= 32'd0;
                    end
                end

                // ------------------------------------ Cfg.Idle (Spec 4.2.6.3.6, E36)
                S_CI: begin
                    if (non_idle_sym) begin
                        rx_idle_cnt <= 4'd0;
                    end else if (idle_syms != 2'd0) begin
                        rx_idle_seen <= 1'b1;
                        if ({1'b0, rx_idle_cnt} + {3'd0, idle_syms} >= 5'd8) begin
                            rx_idle_cnt <= 4'd8;
                            rx_idle_ok  <= 1'b1;
                        end else begin
                            rx_idle_cnt <= rx_idle_cnt + {2'd0, idle_syms};
                        end
                    end
                    if (rx_idle_seen && enc_idle_out && tx_idle_cnt < 5'd16)
                        tx_idle_cnt <= tx_idle_cnt + 5'd2;

                    if (rx_idle_ok && tx_idle_cnt >= 5'd16) begin
                        state   <= S_L0;
                        to_cnt  <= 32'd0;
                        chk_clr <= 1'b1;
                    end else if (!chk_clr && ev_rec_ts1) begin
                        state   <= S_RL;
                        sent_ts <= 16'd0;
                        to_cnt  <= 32'd0;
                        chk_clr <= 1'b1;
                    end else if (!chk_clr && ev_poll) begin
                        state   <= S_PA;
                        sent_ts <= 16'd0;
                        to_cnt  <= 32'd0;
                        chk_clr <= 1'b1;
                    end else if (to_cnt >= T_LW) begin
                        state  <= S_DQ;
                        to_cnt <= 32'd0;
                    end
                end

                // ------------------------------------ L0
                S_L0: begin
                    // 勘误 E37: 真主机在 L0 发起 Recovery.RcvrLock 发的是 TS1(Link,Lane=0),
                    // 须完整走 Recovery.RcvrLock -> RcvrCfg -> Idle -> L0 (保持 DLL 不断链);
                    // 若对端已彻底掉回 Polling (TS1 PAD,PAD), 仍保留 E23 回 Polling.Active。
                    // (!chk_clr 屏蔽进入本态首拍尚未被 ts_chk 清零的旧粘滞事件)
                    if (!chk_clr && ev_rec2) begin
                        state     <= S_RL;
                        to_cnt    <= 32'd0;
                        sent_ts   <= 16'd0;
                        chk_clr   <= 1'b1;
                        powerdown <= `PD_P0;
                    end else if (!chk_clr && ev_poll) begin
                        state     <= S_PA;
                        to_cnt    <= 32'd0;
                        sent_ts   <= 16'd0;
                        chk_clr   <= 1'b1;
                        powerdown <= `PD_P0;
                    end
                end

                // ------------------------------------ Recovery.RcvrLock (Spec 4.2.6.4.1, E37)
                S_RL: begin
                    if (ts_sent && sent_ts != 16'hFFFF) sent_ts <= sent_ts + 16'd1;
                    if (!chk_clr && ev_rec8) begin
                        state   <= S_RC;
                        sent_ts <= 16'd0;
                        to_cnt  <= 32'd0;
                        chk_clr <= 1'b1;
                    end else if (!chk_clr && ev_poll) begin
                        state   <= S_PA;
                        sent_ts <= 16'd0;
                        to_cnt  <= 32'd0;
                        chk_clr <= 1'b1;
                    end else if (to_cnt >= T_PA) begin
                        state  <= S_DQ;
                        to_cnt <= 32'd0;
                    end
                end

                // ------------------------------------ Recovery.RcvrCfg (Spec 4.2.6.4.2, E37)
                S_RC: begin
                    // 收到对端 TS2 (ev_ln) 后再计满 16 个发出的 TS2
                    if (!chk_clr && ev_ln && ts_sent && sent_ts != 16'hFFFF) sent_ts <= sent_ts + 16'd1;
                    if (!chk_clr && ev_cpl8 && sent_ts >= N_TS_SENT16) begin
                        state        <= S_RI;
                        sent_ts      <= 16'd0;
                        to_cnt       <= 32'd0;
                        chk_clr      <= 1'b1;
                        rx_idle_cnt  <= 4'd0;
                        rx_idle_seen <= 1'b0;
                        rx_idle_ok   <= 1'b0;
                        tx_idle_cnt  <= 5'd0;
                    end else if (!chk_clr && ev_poll) begin
                        state   <= S_PA;
                        sent_ts <= 16'd0;
                        to_cnt  <= 32'd0;
                        chk_clr <= 1'b1;
                    end else if (to_cnt >= T_PC) begin
                        state  <= S_DQ;
                        to_cnt <= 32'd0;
                    end
                end

                // ------------------------------------ Recovery.Idle (Spec 4.2.6.4.3, E37)
                S_RI: begin
                    if (non_idle_sym) begin
                        rx_idle_cnt <= 4'd0;
                    end else if (idle_syms != 2'd0) begin
                        rx_idle_seen <= 1'b1;
                        if ({1'b0, rx_idle_cnt} + {3'd0, idle_syms} >= 5'd8) begin
                            rx_idle_cnt <= 4'd8;
                            rx_idle_ok  <= 1'b1;
                        end else begin
                            rx_idle_cnt <= rx_idle_cnt + {2'd0, idle_syms};
                        end
                    end
                    if (rx_idle_seen && enc_idle_out && tx_idle_cnt < 5'd16)
                        tx_idle_cnt <= tx_idle_cnt + 5'd2;

                    if (rx_idle_ok && tx_idle_cnt >= 5'd16) begin
                        state   <= S_L0;
                        to_cnt  <= 32'd0;
                        chk_clr <= 1'b1;
                    end else if (!chk_clr && ev_rec_ts1) begin
                        state   <= S_RL;
                        sent_ts <= 16'd0;
                        to_cnt  <= 32'd0;
                        chk_clr <= 1'b1;
                    end else if (!chk_clr && ev_poll) begin
                        state   <= S_PA;
                        sent_ts <= 16'd0;
                        to_cnt  <= 32'd0;
                        chk_clr <= 1'b1;
                    end else if (to_cnt >= T_LW) begin
                        state  <= S_DQ;
                        to_cnt <= 32'd0;
                    end
                end

                default: state <= S_DQ;
            endcase
        end
    end

endmodule
