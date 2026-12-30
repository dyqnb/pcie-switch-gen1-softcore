//-----------------------------------------------------------------------------
// rc_dll_stub.v -- 行为 mini-RC (仅仿真): 下游训练应答器 + DLL FC + RC 事务发起
//
// P4x 事务序列 (dl_active 后): CfgRd0(VID/DID,tag0) -> CfgWr0 x4 配置 MSI Cap
//   (32-bit MSI: MsgCtrl En, MsgAddrLo 0x54, MsgData 0x58, 0x5C RO 0) -> MemWr0 BAR0 word15 敲 doorbell
//   -> MemRd0 word15 (tag1) 读回 -> 校验 EP 的 MSI posted MemWr (addr/data)
//   = PASS (cfgd_ok && memrd_ok && msi_ok)
//
// 按 Spec 2.0 4.2.6 实现 x1 上游端口的训练应答序列：
//   Detect(EI 等待) -> Polling.Active(发 TS1 PAD) -> Polling.Config(发 TS2 PAD)
//   -> Cfg.Linkwidth.Accept(发 TS1 Link,Lane0) -> Cfg.Complete(发 TS2 Link,Lane0)
//   -> Cfg.Idle/L0 (扰码 idle + SKP 调度)
//
// 解扰用独立串行 Galois 实现；TS/管理序列不扰码；idle 数据扰码 (00h)。
// SKP 有序集调度门限 1350 符号 (Spec 4.2.7: 1180~1538)。
//-----------------------------------------------------------------------------
`timescale 1ns/1ps

module rc_dll_stub #(  // ep_resp_stub 训练引擎 + DLL/TL 层扩展
    parameter SCRAM     = 1,           // 0: TX 不扰码 (对 SCRAM_EN=0 的对端)
    parameter [15:0] VENDOR_ID = 16'h10EE,   // 与 tl_cfg 默认参数一致
    parameter [15:0] DEVICE_ID = 16'h8010
) (
    input  wire        pipe_clk,
    input  wire        pipe_rst_n,

    output reg  [15:0] pipe_tx_data,
    output reg  [1:0]  pipe_tx_charisk,
    output reg         pipe_tx_elec_idle,
    output wire        pipe_tx_compliance,
    output wire        pipe_tx_detect_rx,
    output wire [1:0]  pipe_powerdown,

    input  wire [15:0] pipe_rx_data,
    input  wire [1:0]  pipe_rx_charisk,
    input  wire        pipe_rx_valid,
    input  wire        pipe_rx_elec_idle,
    input  wire [2:0]  pipe_rx_status,
    input  wire        pipe_phy_status,
    output wire        pipe_rx_polarity,

    output wire        link_up,
    output reg  [5:0]  ltssm_state,
    // DLL/TL 验证状态
    output wire        stub_pass,         // CplD 数据通路已验证 (LCRC+seq+内容)
    output wire        stub_cfgrd_sent,   // CfgRd 已发出
    output wire        stub_dl_active     // stub 的 DLL 已激活
);

`include "dl_crc.vh"
    localparam [7:0] K_COM=8'hBC, K_PAD=8'hF7, K_SKP=8'h1C,
                     TS1_ID=8'h4A, TS2_ID=8'h45;
    localparam [8:0] OS_COM  = 9'h1BC, OS_SKP = 9'h11C;

    // ---- 状态 ----
    localparam [3:0] S_EI=4'd0, S_POLL_T1=4'd1, S_CFG_T2=4'd2,
                     S_CFG_LW1=4'd3, S_CFG_LW2=4'd6, S_CFG_LN=4'd4,
                     S_COMPLETE=4'd5, S_L0=4'd7,
                     S_REC_LOCK=4'd8, S_REC_CFG=4'd9;
    // 上游 Linkwidth.Start: 先发 TS1(PAD,PAD) (Spec 4.2.6.3.1.2)，
    // Xilinx RP 的 0x26 子状态等的就是它；收满 LW1_TS1S 个后再转 TS1(Link,PAD)
    localparam integer LW1_TS1S = 48;
    reg [3:0] st;
    reg       rec_done;
    reg [7:0] rec_ts_cnt;

    assign pipe_tx_compliance = 1'b0;
    assign pipe_tx_detect_rx  = 1'b0;
    assign pipe_powerdown     = 2'b00;
    assign pipe_rx_polarity   = 1'b0;
    assign link_up            = (st == S_L0);

    always @(*) begin
        case (st)
            S_POLL_T1 : ltssm_state = 6'h04;
            S_CFG_T2  : ltssm_state = 6'h05;
            S_CFG_LW1 : ltssm_state = 6'h0B;
            S_CFG_LW2 : ltssm_state = 6'h0C;
            S_CFG_LN  : ltssm_state = 6'h0F;
            S_COMPLETE: ltssm_state = 6'h11;
            S_L0      : ltssm_state = 6'h16;
            default   : ltssm_state = 6'h00;
        endcase
    end

    // ==================================================================
    // 发送 LFSR (串行 Galois，8 步/符号)
    // ==================================================================
    reg [15:0] tx_lfsr;
    reg [39:0] tx_skp_cnt;
    reg [7:0]  peer_nfts;          // 对端 N_FTS (Spec 4.2.6.3.5: Complete 阶段记录供 L0s 使用)

    task tx_scr_step;
        integer n;
        reg fb;
        begin
            for (n = 0; n < 8; n = n + 1) begin
                fb = tx_lfsr[15];
                tx_lfsr = {tx_lfsr[14:5], tx_lfsr[4] ^ fb, tx_lfsr[3] ^ fb,
                           tx_lfsr[2] ^ fb, tx_lfsr[1], tx_lfsr[0], fb};
            end
        end
    endtask

    // 入队一个符号 (k=1 则 data 为 K 码值)
    // skp_en: 该符号是否推进 SKP 调度计数 (管理序列不推进)
    reg [8:0] q [0:31];
    integer   q_wr, q_rd;

    task enqueue_sym;
        input [7:0] val;
        input       k;
        input       skp_en;
        input       sym_type;   // 0=数据符号(扰码+推进) 非0=不扰码(K码/TS符号,推进;SKP除外)
        reg  [7:0] out;
        begin
            if ($test$plusargs("QDBG"))
                $display("[%t] RESP enq: val=%02x k=%b type=%b (prev-1 %02x/%b prev-2 %02x/%b)",
                         $time, val, k, sym_type,
                         q[(q_wr+31)&31][7:0], q[(q_wr+31)&31][8],
                         q[(q_wr+30)&31][7:0], q[(q_wr+30)&31][8]);
            if (!SCRAM) begin
                out = val;                             // 直通 (两侧均不扰码)
            end else if (k && val == K_COM) begin
                tx_lfsr = 16'hFFFF;
                out = val;
            end else if (k && val == K_SKP) begin
                out = val;
            end else if (k || sym_type != 1'b0) begin
                out = val;
                tx_scr_step;
            end else begin
                // 数据符号：与 LFSR 高字节异或后推进
                out = val ^ {tx_lfsr[8], tx_lfsr[9], tx_lfsr[10], tx_lfsr[11],
                             tx_lfsr[12], tx_lfsr[13], tx_lfsr[14], tx_lfsr[15]};
                tx_scr_step;
            end
            q[q_wr] = {k, out};
            q_wr = (q_wr + 1) & 31;
            if (skp_en) tx_skp_cnt = tx_skp_cnt + 1;
        end
    endtask

    task enqueue_ts;
        input [7:0] link;
        input [7:0] lane;
        input [7:0] tsid;
        integer n;
        reg skp_now;
        begin
            // TS 序列前如果到了 SKP 调度点，先插 SKP 有序集
            skp_now = (tx_skp_cnt >= 40'd1350);
            if (skp_now) begin
                enqueue_sym(K_COM, 1'b1, 1'b0, 1'b0);
                enqueue_sym(K_SKP, 1'b1, 1'b0, 1'b0);
                enqueue_sym(K_SKP, 1'b1, 1'b0, 1'b0);
                enqueue_sym(K_SKP, 1'b1, 1'b0, 1'b0);
                tx_skp_cnt = 40'd0;
            end
            $display("[%t] RESP: enqueue TS link=%02x lane=%02x id=%02x (skp_now=%b)", $time, link, lane, tsid, skp_now);
            enqueue_sym(K_COM, 1'b1, 1'b0, 1'b0);
            // PAD(K23.7) 是 K 码，必须置 charisk；数据 Link/Lane 号则为普通 D 码
            enqueue_sym(link,  (link == K_PAD), 1'b0, 1'b1);
            enqueue_sym(lane,  (lane == K_PAD), 1'b0, 1'b1);
            enqueue_sym(peer_nfts, 1'b0, 1'b0, 1'b1);   // N_FTS: 用对端值
            enqueue_sym(8'h02, 1'b0, 1'b0, 1'b1);   // Data Rate: Gen1
            enqueue_sym(8'h00, 1'b0, 1'b0, 1'b1);   // Training Control: 全 0
            for (n = 0; n < 10; n = n + 1)
                enqueue_sym(tsid, 1'b0, 1'b0, 1'b1);
            tx_skp_cnt = tx_skp_cnt + 16;
        end
    endtask

    // ==================================================================
    // 接收解析：解扰 + 有序集识别 + 连续 TS 计数
    // ==================================================================
    reg [15:0] rx_lfsr;
    reg        rx_in_ts;       // COM 之后处于 TS 内 (符号不扰码)
    reg [4:0]  rx_ts_idx;
    reg [7:0]  rx_ts_link, rx_ts_lane, rx_ts_rate, rx_ts_tc, rx_ts_id;
    reg [7:0]  rx_ts_nfts;

    // 连续相同 TS 事件
    reg        ev_ts2_pad8;    // 8 个连续 TS2(PAD,PAD)
    reg        ev_lw_accept;   // 收到 2 个连续 TS1(非PAD Link, PAD Lane)
    reg [7:0]  ev_link;
    reg        ev_lw_accept2;  // 收到 2 个连续 TS1(非PAD Link=ev_link, 任意 Lane)
    reg [7:0]  lw1_cnt;
    reg        ev_ts2_link2;   // 收到 2 个连续 TS2(非PAD Link)
    reg        ev_ts2_match8;  // 收到 8 个连续匹配 TS2 (Complete 阶段)
    reg        ev_ts1_pad2;    // 2 个连续 TS1(PAD,PAD) -- EP LW.Start
    reg        ev_ts1_link2;   // 2 个连续 TS1(Link,PAD) -- EP LW.Accept
    reg        ev_ts1_link0;   // 2 个连续 TS1(Link,0) -- EP LN.Wait
    localparam [7:0] AS_LINK = 8'h10;  // 下游分配的链路号
    reg [7:0]  cpl_ts2_sent;   // Complete 阶段已发送的 TS2 数 (Spec: 首个收到后须发满 16 个)

    // ==================================================================
    // DLL 层扩展 (L0 后的 FC 初始化 / TLP / ACK 验证)
    // ==================================================================
    reg        dll_fi1_sent;       // 自己的 InitFC1 三件套发完
    reg [1:0]  dll_ch;             // 当前 InitFC 通道序号
    reg        dll_fi2_sent;       // 自己的 InitFC2 三件套发完
    reg        dll_active;         // stub 侧 DL 激活
    reg        dll_cfgrd;          // CfgRd 已发
    reg [11:0] dll_seq;            // stub TLP 序号
    reg [9:0]  dll_gap;            // DLL 帧间隔计数
    reg [2:0]  ep_fc1_bm;          // EP 的 InitFC1 通道位图
    reg        ep_ifc2_seen;       // EP 的 InitFC2 已收到
    reg        pass_flag;
    reg [15:0] dllp_cnt;
    reg  [47:0] dll_frame;         // 当前 DLLP 帧内容 (blocking 组装)
    reg        dll_send;           // 有 DLLP/TLP 待发
    reg        dll_sel_tlp;        // dll_send 承载的是 TLP (1) 还是 DLLP (0)
    // TLP 发送缓冲 (最长帧: 3DW 头 + 1DW 数据 = 24 项)
    reg [8:0]  tlpx_mem [0:31];
    reg [5:0]  tlpx_len;
    reg        tlpx_pend;
    // RC 事务状态
    localparam [31:0] MSI_ADDR = 32'hC000_0000;
    localparam [15:0] MSI_DATA = 16'h00A5;
    reg        cfgd_ok;             // CfgRd(tag0) 的 CplD 已验证
    reg        memrd_ok;            // MemRd(tag1) 读回 CAFE0001 已验证
    reg        msi_ok;              // EP 的 MSI posted MemWr 已验证
    reg        cfgwr_ok;            // E39: CfgWr0 各回一个 Cpl(SC) 已验证
    reg        bar_size_ok;         // E41: BAR0 写 FFFFFFFF 读回 FFFFF000 已验证
    reg        ro_bar_ok;           // E49: ROM BAR (0x30) 写 FFFFFFFF 读回 00000000 已验证
    reg        ext_cfg_ok;          // E51: 扩展配置空间 0x100/0xFFC 读返 0 且写 0x110 不污染 BAR0
    reg        ur_ok;               // E39: Fn!=0 CfgRd0 回 Cpl(UR) 已验证
    reg [3:0]  cfgwr_cpl_cnt;
    reg [4:0]  tx_step;
    reg        ack_pend;            // 收到 EP 的 TLP -> 回 ACK (RC 侧义务)
    reg [11:0] ack_seq;
    // 接收捕获 (descramble 后的 d 流)
    reg [1:0]  cap_st;
    reg [2:0]  dcnt;
    reg [7:0]  dmem [0:5];
    reg [7:0]  tmem [0:39];
    reg [7:0]  tcnt;
    reg [31:0] crc_a, crc_b;
    reg [7:0]  lag0, lag1, lag2, lag3;
    integer    ufc_cnt;
    reg [11:0] next_rcv_seq_c = 12'd0;

    // ---- [v1.1] FC 协议合规检查 ----
    // EP 通告信用: P hdr=2/dat=1, NP hdr=4/dat=1, Cpl hdr=2/dat=1 (Data 单位=4DW)
    // InitFC1/InitFC2 必须精确等于初始值; UpdateFC 的 CREDITS_ALLOCATED 必须
    // 单调不减且落在 [初始值, 初始值+已发 TLP 数] 范围内 (按通道/数据)。
    reg [2:0]  ep_fc2_bm;
    reg        fc_err;
    reg [11:0] fc_sent_ph, fc_sent_pd, fc_sent_nh, fc_sent_nd, fc_sent_ch, fc_sent_cd;
    reg [11:0] fc_prv_ph,  fc_prv_pd,  fc_prv_nh,  fc_prv_nd,  fc_prv_ch,  fc_prv_cd;

    task fc_init_check;
        input [7:0] b0, b1, b2, b3;
        input       is_fc2;
        reg [1:0]  ch;
        reg [7:0]  h;
        reg [11:0] d;
        reg [7:0]  eh;
        reg [11:0] ed;
        begin
            ch = b0[5:4];
            h  = {b1[5:0], b2[7:6]};
            d  = {b2[3:0], b3};
            if (ch == 2'd0)      begin eh = 8'd2; ed = 12'd1; end
            else if (ch == 2'd1) begin eh = 8'd4; ed = 12'd1; end
            else                 begin eh = 8'd2; ed = 12'd1; end
            if (ch == 2'd3 || b0[3:0] != 4'h0 || b1[7:6] != 2'b00 || b2[5:4] != 2'b00 ||
                h != eh || d != ed) begin
                fc_err = 1'b1;
                $display("[%0t] STUB: FC BAD %0s raw=%02x %02x %02x %02x ch=%0d h=%0d d=%0d (exp h=%0d d=%0d)",
                         $time, is_fc2 ? "InitFC2" : "InitFC1", b0, b1, b2, b3,
                         ch, h, d, eh, ed);
            end else if (!is_fc2) begin
                ep_fc1_bm[ch] = 1'b1;
            end else begin
                ep_fc2_bm[ch] = 1'b1;
                if (ep_fc2_bm == 3'b111 && !ep_ifc2_seen) begin
                    ep_ifc2_seen = 1'b1;
                    $display("[%0t] STUB: EP InitFC2 received (P/NP/Cpl 2/1,4/1,2/1 verified)", $time);
                end
            end
        end
    endtask

    task fc_ufc_check;
        input [7:0] b0, b1, b2, b3;
        reg [1:0]  ch;
        reg [11:0] h, d;
        reg [11:0] eh, ed, sh, sd, ph, pd;
        integer    bad;
        begin
            ch  = b0[5:4];
            h   = {4'd0, b1[5:0], b2[7:6]};
            d   = {b2[3:0], b3};
            bad = 0;
            case (ch)
                2'd0: begin eh=12'd2; ed=12'd1; sh=fc_sent_ph; sd=fc_sent_pd; ph=fc_prv_ph; pd=fc_prv_pd; end
                2'd1: begin eh=12'd4; ed=12'd1; sh=fc_sent_nh; sd=fc_sent_nd; ph=fc_prv_nh; pd=fc_prv_nd; end
                2'd2: begin eh=12'd2; ed=12'd1; sh=fc_sent_ch; sd=fc_sent_cd; ph=fc_prv_ch; pd=fc_prv_cd; end
                default: begin eh=12'd0; ed=12'd0; sh=12'd0; sd=12'd0; ph=12'd0; pd=12'd0; bad=1; end
            endcase
            if (b0[3:0] != 4'h0 || b1[7:6] != 2'b00 || b2[5:4] != 2'b00)
                bad = 1;
            if (!bad && (h < ph || d < pd || h > eh + sh || d > ed + sd))
                bad = 1;
            if (bad) begin
                fc_err = 1'b1;
                $display("[%0t] STUB: FC BAD UpdateFC raw=%02x %02x %02x %02x ch=%0d h=%0d d=%0d (prev %0d/%0d range %0d..%0d / %0d..%0d)",
                         $time, b0, b1, b2, b3, ch, h, d, ph, pd, eh, eh+sh, ed, ed+sd);
            end else begin
                $display("[%0t] STUB: EP UpdateFC ch=%0d h=%03h d=%03h cnt=%0d",
                         $time, ch, h, d, ufc_cnt);
            end
            case (ch)
                2'd0: begin fc_prv_ph = h; fc_prv_pd = d; end
                2'd1: begin fc_prv_nh = h; fc_prv_nd = d; end
                2'd2: begin fc_prv_ch = h; fc_prv_cd = d; end
                default: ;
            endcase
        end
    endtask

    assign stub_pass = pass_flag && !fc_err &&
                       (ep_fc1_bm == 3'b111) && (ep_fc2_bm == 3'b111);
    assign stub_cfgrd_sent = dll_cfgrd;
    assign stub_dl_active = dll_active;

    // ---- +SWITCH 模式: 3 端口交换机端到端枚举 (默认流程不受影响) ----
    // ---- +SOLO 模式: 只有交换机 (下行无设备), 只验上行 Type1 本地应答 ----
    reg        sw_mode;
    reg        sw_solo;
    reg [7:0]  sw_step;
    reg [15:0] sw_dly;
    reg [7:0]  sw_pre;            // +SWITCH 前置: 先读上行端口自身 (学习 Primary Bus)
    reg [3:0]  sw_cfg;            // E54: 主机写 0x18 给 up/down0/down1 分配总线号
    reg        sw_18_ok;          // E54: up 0x18 回读校验通过
    reg [7:0]  bb;                // 目标总线基址 (0=仿真旧拓扑, 1=真实主机: 上行端口 bus1)
    reg        sw_ep0_ok, sw_ep1_ok, sw_d0_ok, sw_d1_ok;
    reg        sw_mem0_ok, sw_mem1_ok, sw_mem1b_ok, sw_ur_ok;
    reg        sw_msi_ok;
    reg        sw_up_ok;
    reg [7:0]  sw_wr_cnt;
    reg        sw_err;             // E55: 交换机 Cpl 头字段/计数错误
    reg [7:0]  sw_sc_up, sw_sc_d0, sw_sc_d1, sw_sc_ep0, sw_sc_ep1;  // tag0 Cpl(SC) 分类

    // ---- E55 离线复现: down0 Type1 PMCSR(0x44)/Command(0x04) 写读表 ----
    // solo  : up 0x18=0007_0501 (E55 实际拓扑), down0 @ bus5 dev0 (下行无对端)
    // switch: 复用既有 0x18 分配, down0 @ bus{bb+1} dev0
    reg [7:0]  e55_tag [0:16];
    reg [7:0]  e55_bus [0:16];
    reg [7:0]  e55_dev [0:16];
    reg [7:0]  e55_off [0:16];
    reg        e55_wr  [0:16];
    reg [31:0] e55_wdat[0:16];
    reg [31:0] e55_exp [0:16];
    reg [7:0]  e55_n;
    reg [7:0]  e55_idx;
    reg [1:0]  e55_state;          // 0=SEND 1=WAIT 2=DONE
    reg        e55_active, e55_rsp_ok, e55_err, e55_done;
    reg [31:0] e55_dly;

    localparam [31:0] E55_TMO = 32'd30000;

    initial sw_mode = $test$plusargs("SWITCH");
    initial sw_solo = $test$plusargs("SOLO");
    initial sw_up_ok = 1'b0;
    // 真实主机把交换机的上行端口放在 root port 的下游总线 (bus1)；
    // 旧仿真拓扑用 bus0。脚本用 -testplusarg SW_BUS1 选择真实拓扑。
    initial begin
        bb = 8'd0;
        if ($test$plusargs("SW_BUS1")) bb = 8'd1;
        if ($test$plusargs("SWITCH") || $test$plusargs("SOLO"))
            $display("[%0t] STUB: bus base = %0d (up port @ bus%0d)", $time, bb, bb);
    end

    // E54: 主机写 0x18 的期望值 (与 tl_test / switch_core 拓扑一致)
    function [31:0] sw_18_up;
        input [7:0] b;
        begin sw_18_up = {8'h00, b + 8'd3, b + 8'd1, b}; end
    endfunction
    function [31:0] sw_18_d0;
        input [7:0] b;
        begin sw_18_d0 = {8'h00, b + 8'd2, b + 8'd2, b + 8'd1}; end
    endfunction
    function [31:0] sw_18_d1;
        input [7:0] b;
        begin sw_18_d1 = {8'h00, b + 8'd3, b + 8'd3, b + 8'd1}; end
    endfunction

    // DLLP 帧组装 (E47 Spec §3.4.3 Fig 3-13 精确打包):
    //   ACK/NAK (b0[7:5]==0): b1=0, b2={4'b0, seq[11:8]}, b3=seq[7:0]
    //   InitFC/UpdateFC:      b1={2'b00, hdr[7:2]}, b2={hdr[1:0], 2'b00, dat[11:8]}, b3=dat[7:0]
    function [47:0] mk_dllp_bits;
        input [7:0] b0;
        input [11:0] hdr_fc;
        input [11:0] dat_fc;
        reg [7:0] fb1, fb2, fb3;
        begin
            if (b0[7:5] == 3'b000) begin
                fb1 = 8'h00;
                fb2 = {4'b0000, dat_fc[11:8]};
                fb3 = dat_fc[7:0];
            end else begin
                fb1 = {2'b00, hdr_fc[7:2]};
                fb2 = {hdr_fc[1:0], 2'b00, dat_fc[11:8]};
                fb3 = dat_fc[7:0];
            end
            mk_dllp_bits = {crc16_dllp({fb3, fb2, fb1, b0}), fb3, fb2, fb1, b0};
        end
    endfunction

    // ==================================================================
    // E55: 离线复现表 (solo: 17 笔, switch: 14 笔)
    // ==================================================================
    task e55_set;
        input [7:0]  idx;
        input [7:0]  tg;
        input [7:0]  bus;
        input [7:0]  dev;
        input [7:0]  off;
        input        wr;
        input [31:0] wdat;
        input [31:0] exp;
        begin
            e55_tag[idx]  = tg;
            e55_bus[idx]  = bus;
            e55_dev[idx]  = dev;
            e55_off[idx]  = off;
            e55_wr[idx]   = wr;
            e55_wdat[idx] = wdat;
            e55_exp[idx]  = exp;
        end
    endtask

    // 公共 14 笔: 0x44=0/1/2/3/0 读回 8/9/A/B/8; 0x04=FFFFFFFF/0 读回 00100547/00100000
    task e55_load_common;
        input [7:0] base;
        input [7:0] bus;
        begin
            e55_set(base + 8'd0,  8'h51, bus, 8'h00, 8'h44, 1'b1, 32'h0000_0000, 32'h0);
            e55_set(base + 8'd1,  8'h52, bus, 8'h00, 8'h44, 1'b0, 32'h0, 32'h0000_0008);
            e55_set(base + 8'd2,  8'h53, bus, 8'h00, 8'h44, 1'b1, 32'h0000_0001, 32'h0);
            e55_set(base + 8'd3,  8'h54, bus, 8'h00, 8'h44, 1'b0, 32'h0, 32'h0000_0009);
            e55_set(base + 8'd4,  8'h55, bus, 8'h00, 8'h44, 1'b1, 32'h0000_0002, 32'h0);
            e55_set(base + 8'd5,  8'h56, bus, 8'h00, 8'h44, 1'b0, 32'h0, 32'h0000_000A);
            e55_set(base + 8'd6,  8'h57, bus, 8'h00, 8'h44, 1'b1, 32'h0000_0003, 32'h0);
            e55_set(base + 8'd7,  8'h58, bus, 8'h00, 8'h44, 1'b0, 32'h0, 32'h0000_000B);
            e55_set(base + 8'd8,  8'h59, bus, 8'h00, 8'h44, 1'b1, 32'h0000_0000, 32'h0);
            e55_set(base + 8'd9,  8'h5A, bus, 8'h00, 8'h44, 1'b0, 32'h0, 32'h0000_0008);
            e55_set(base + 8'd10, 8'h5B, bus, 8'h00, 8'h04, 1'b1, 32'hFFFF_FFFF, 32'h0);
            e55_set(base + 8'd11, 8'h5C, bus, 8'h00, 8'h04, 1'b0, 32'h0, 32'h0010_0547);
            e55_set(base + 8'd12, 8'h5D, bus, 8'h00, 8'h04, 1'b1, 32'h0000_0000, 32'h0);
            e55_set(base + 8'd13, 8'h5E, bus, 8'h00, 8'h04, 1'b0, 32'h0, 32'h0010_0000);
        end
    endtask

    // solo: 真实 E55 拓扑 up=bus1, sec=5; 主机写 up 0x18=0007_0501 后访问 bus5 dev0
    task e55_start_solo;
        begin
            e55_load_common(8'd3, 8'd5);
            e55_set(8'd0, 8'h41, bb, 8'h00, 8'h00, 1'b0, 32'h0, 32'h8011_10EE);
            e55_set(8'd1, 8'h43, bb, 8'h00, 8'h18, 1'b1, 32'h0007_0501, 32'h0);
            e55_set(8'd2, 8'h42, bb, 8'h00, 8'h18, 1'b0, 32'h0, 32'h0007_0501);
            e55_n      = 8'd17;
            e55_idx    = 8'd0;
            e55_state  = 2'd0;
            e55_rsp_ok = 1'b0;
            e55_err    = 1'b0;
            e55_done   = 1'b0;
            e55_dly    = 32'd0;
            e55_active = 1'b1;
            $display("[%t] E55: SOLO 序列开始 (up bus%0d, down0 bus5, 17 笔)", $time, bb);
        end
    endtask

    // switch: 复用既有 up/down0 0x18 分配, down0 @ bus{bb+1} dev0
    task e55_start_switch;
        begin
            e55_load_common(8'd0, bb + 8'd1);
            e55_n      = 8'd14;
            e55_idx    = 8'd0;
            e55_state  = 2'd0;
            e55_rsp_ok = 1'b0;
            e55_err    = 1'b0;
            e55_done   = 1'b0;
            e55_dly    = 32'd0;
            e55_active = 1'b1;
            $display("[%t] E55: SWITCH 序列开始 (down0 bus%0d, 14 笔)", $time, bb + 8'd1);
        end
    endtask

    function is_e55_wr_tag;
        input [7:0] tg;
        begin
            is_e55_wr_tag = (tg == 8'h43) || (tg == 8'h51) || (tg == 8'h53) ||
                            (tg == 8'h55) || (tg == 8'h57) || (tg == 8'h59) ||
                            (tg == 8'h5B) || (tg == 8'h5D);
        end
    endfunction

    // ---- 交换机判定 (E55 完成后才允许 pass) ----
    function sw_all_ok;
        input dummy;
        begin
            if (sw_solo)
                sw_all_ok = sw_up_ok && sw_18_ok && e55_done && !e55_err && !sw_err;
            else if (sw_mode)
                sw_all_ok = sw_up_ok && sw_ep0_ok && sw_ep1_ok && sw_d0_ok && sw_d1_ok &&
                            sw_mem0_ok && sw_mem1_ok && sw_mem1b_ok && sw_ur_ok &&
                            sw_msi_ok && sw_18_ok && e55_done && !e55_err && !sw_err &&
                            (sw_sc_up == 8'd1) && (sw_sc_d0 == 8'd1) &&
                            (sw_sc_d1 == 8'd1) && (sw_sc_ep0 == 8'd6) &&
                            (sw_sc_ep1 == 8'd2);
            else
                sw_all_ok = 1'b0;
        end
    endfunction

    task sw_try_pass;
        begin
            if ((sw_mode || sw_solo) && sw_all_ok(1'b0))
                pass_flag = 1'b1;
        end
    endtask

    task e55_finish;
        begin
            if (sw_solo) begin
                if (sw_all_ok(1'b0))
                    $display("[%t] SW_SOLO: PASS (up Type1 + up 0x18 + down0 0x44/0x04 @bus5, 17 笔)", $time);
                else
                    $display("[%t] SW_SOLO: FAIL (up_ok=%b 18_ok=%b e55_done=%b e55_err=%b sw_err=%b idx=%0d)",
                             $time, sw_up_ok, sw_18_ok, e55_done, e55_err, sw_err, e55_idx);
            end else if (sw_mode) begin
                if (sw_all_ok(1'b0))
                    $display("[%t] SW_E55: PASS (down0 0x44/0x04 14 笔 + tag0 CplID 分类)", $time);
                else
                    $display("[%t] SW_E55: FAIL (e55_done=%b e55_err=%b sw_err=%b idx=%0d sc=%0d/%0d/%0d/%0d/%0d)",
                             $time, e55_done, e55_err, sw_err, e55_idx,
                             sw_sc_up, sw_sc_d0, sw_sc_d1, sw_sc_ep0, sw_sc_ep1);
            end
            sw_try_pass;
        end
    endtask

    // ---- E55 Cpl(SC) 全头字段检查 (tag 0x43/0x51..0x5D) ----
    task e55_cpl_sc_chk;
        input [7:0] tg;
        reg [15:0] ecid;
        reg        ok;
        begin
            ecid = 16'hFFFF;
            if (e55_idx < e55_n)
                ecid = {e55_bus[e55_idx], 8'h00};
            ok = (tmem[2] === 8'h0A) &&
                 ({tmem[4][1:0], tmem[5]} === 10'd0) &&
                 (tmem[8] === 8'h00) && (tmem[9] === 8'd4) &&
                 (tmem[10] === 8'h00) && (tmem[11] === 8'h00) &&
                 (tmem[12] === tg) && (tmem[13] === 8'h00) &&
                 (tmem[6] === ecid[15:8]) && (tmem[7] === ecid[7:0]);
            if (!e55_active || (e55_idx >= e55_n) || (tg !== e55_tag[e55_idx]))
                ok = 1'b0;
            if (!ok) begin
                e55_err = 1'b1;
                $display("[%t] E55: FAIL Cpl(SC) tag=%02x idx=%0d type=%02x len=%0d status=%02x bc=%02x cid=%02x%02x reqid=%02x%02x la=%02x (exp cid=%04x)",
                         $time, tg, e55_idx, tmem[2], {tmem[4][1:0], tmem[5]},
                         tmem[8], tmem[9], tmem[6], tmem[7], tmem[10], tmem[11],
                         tmem[13], ecid);
            end else
                $display("[%t] E55: ok Cpl(SC) tag=%02x idx=%0d cid=%02x%02x", $time, tg, e55_idx,
                         tmem[6], tmem[7]);
            e55_rsp_ok = 1'b1;
        end
    endtask

    // ---- +SWITCH/+SOLO: CplD 全头字段检查 (type/len/status/BC/CplID/ReqID/tag/LA/data) ----
    task sw_chk_cpld;
        input [7:0]  tg;
        input [31:0] dat;
        reg [15:0] ecid;
        reg [31:0] edat;
        reg        ok;
        reg [15:0] cid;
        begin
            ecid = 16'hFFFF;
            edat = 32'h0;
            cid  = {tmem[6], tmem[7]};
            case (tg)
                8'h41: begin ecid = {bb, 8'h00}; edat = 32'h8011_10EE; end
                8'h42: begin ecid = {bb, 8'h00};
                             edat = sw_solo ? 32'h0007_0501 : sw_18_up(bb); end
                8'h11: begin ecid = {bb + 8'd2, 8'h00}; edat = 32'h8010_10EE; end
                8'h13: begin ecid = {bb + 8'd3, 8'h00}; edat = 32'h8011_10EE; end
                8'h14: begin ecid = {bb + 8'd1, 8'h00}; edat = 32'h8012_10EE; end
                8'h15: begin ecid = {bb + 8'd1, 8'h08}; edat = 32'h8013_10EE; end
                8'h16: begin ecid = {bb + 8'd2, 8'h00}; edat = 32'hA5A5_1234; end
                8'h17: begin ecid = {bb + 8'd3, 8'h00}; edat = 32'hDEAD_0000; end
                8'h18: begin ecid = {bb + 8'd3, 8'h00}; edat = 32'h5A5A_5678; end
                8'h52, 8'h54, 8'h56, 8'h58, 8'h5A, 8'h5C, 8'h5E: begin
                    if (e55_idx < e55_n) begin
                        ecid = {e55_bus[e55_idx], 8'h00};
                        edat = e55_exp[e55_idx];
                    end
                end
                default: ;
            endcase
            ok = (tmem[2] === 8'h4A) &&
                 ({tmem[4][1:0], tmem[5]} === 10'd1) &&
                 (tmem[8] === 8'h00) && (tmem[9] === 8'd4) &&
                 (tmem[10] === 8'h00) && (tmem[11] === 8'h00) &&
                 (tmem[12] === tg) && (tmem[13] === 8'h00) &&
                 (cid === ecid) && (dat === edat);
            if ((tg >= 8'h51) && (tg <= 8'h5E) &&
                (!e55_active || (e55_idx >= e55_n) || (tg !== e55_tag[e55_idx])))
                ok = 1'b0;
            if (!ok) begin
                sw_err = 1'b1;
                $display("[%t] SW: FAIL CplD tag=%02x type=%02x len=%0d status=%02x bc=%02x cid=%02x%02x reqid=%02x%02x la=%02x dat=%08x (exp cid=%04x dat=%08x)",
                         $time, tg, tmem[2], {tmem[4][1:0], tmem[5]}, tmem[8], tmem[9],
                         tmem[6], tmem[7], tmem[10], tmem[11], tmem[13], dat, ecid, edat);
            end
            case (tg)
                8'h41: begin sw_up_ok = ok;
                             $display("[%t] SOLO: %0s up Type1(bus%0d dev0) = %08x (exp 8011_10EE)",
                                      $time, ok ? "ok" : "FAIL", bb, dat); end
                8'h42: begin sw_18_ok = ok;
                             $display("[%t] SW: %0s up 0x18 = %08x (exp %08x)",
                                      $time, ok ? "ok" : "FAIL", dat, edat); end
                8'h11: begin sw_ep0_ok = ok;
                             $display("[%t] SW: %0s EP0 cfg(bus%0d) = %08x (exp 8010_10EE)",
                                      $time, ok ? "ok" : "FAIL", bb + 8'd2, dat); end
                8'h13: begin sw_ep1_ok = ok;
                             $display("[%t] SW: %0s EP1 cfg(bus%0d) = %08x (exp 8011_10EE)",
                                      $time, ok ? "ok" : "FAIL", bb + 8'd3, dat); end
                8'h14: begin sw_d0_ok = ok;
                             $display("[%t] SW: %0s down0 Type1(bus%0d dev0) = %08x (exp 8012_10EE)",
                                      $time, ok ? "ok" : "FAIL", bb + 8'd1, dat); end
                8'h15: begin sw_d1_ok = ok;
                             $display("[%t] SW: %0s down1 Type1(bus%0d dev1) = %08x (exp 8013_10EE)",
                                      $time, ok ? "ok" : "FAIL", bb + 8'd1, dat); end
                8'h16: begin sw_mem0_ok = ok;
                             $display("[%t] SW: %0s EP0 BAR0[0] = %08x (exp A5A51234)",
                                      $time, ok ? "ok" : "FAIL", dat); end
                8'h17: begin sw_mem1_ok = ok;
                             $display("[%t] SW: %0s EP1 BAR0[0] 未被 EP0 写入影响 = %08x (exp DEAD0000)",
                                      $time, ok ? "ok" : "FAIL", dat); end
                8'h18: begin sw_mem1b_ok = ok;
                             $display("[%t] SW: %0s EP1 BAR0[0] = %08x (exp 5A5A5678)",
                                      $time, ok ? "ok" : "FAIL", dat); end
                default: begin
                    if ((tg >= 8'h51) && (tg <= 8'h5E))
                        $display("[%t] E55: %0s CplD tag=%02x idx=%0d dat=%08x (exp %08x)",
                                 $time, ok ? "ok" : "FAIL", tg, e55_idx, dat, edat);
                    else
                        $display("[%t] SW: CplD tag=%02x data=%08x", $time, tg, dat);
                end
            endcase
            if ((tg >= 8'h51) && (tg <= 8'h5E))
                e55_rsp_ok = 1'b1;
            else if (e55_active && (e55_idx < e55_n) && (tg == e55_tag[e55_idx]))
                e55_rsp_ok = 1'b1;
            sw_try_pass;
        end
    endtask

    // ---- E55 表驱动状态机: 每笔等待响应位, 超时/字段错误即失败 ----
    task e55_engine;
        begin
            if (e55_state == 2'd0) begin
                if (e55_idx >= e55_n) begin
                    e55_state  = 2'd2;
                    e55_done   = 1'b1;
                    e55_active = 1'b0;
                    e55_finish;
                end else begin
                    // The upstream bridge has a Type 1 header but is addressed with Type 0.
                    if (e55_wr[e55_idx])
                        mk_req((e55_bus[e55_idx] == bb) ? 8'h44 : 8'h45,
                               {e55_bus[e55_idx], e55_dev[e55_idx], 8'h00, e55_off[e55_idx]},
                               e55_tag[e55_idx], e55_wdat[e55_idx], 1'b1);
                    else
                        mk_req((e55_bus[e55_idx] == bb) ? 8'h04 : 8'h05,
                               {e55_bus[e55_idx], e55_dev[e55_idx], 8'h00, e55_off[e55_idx]},
                               e55_tag[e55_idx], 32'h0, 1'b0);
                    $display("[%t] E55: [%0d/%0d] %0s bus%0d dev%0d off=%02x tag=%02x",
                             $time, e55_idx, e55_n, e55_wr[e55_idx] ? "wr" : "rd",
                             e55_bus[e55_idx], e55_dev[e55_idx], e55_off[e55_idx],
                             e55_tag[e55_idx]);
                    e55_state = 2'd1;
                    e55_dly   = 32'd0;
                end
            end else if (e55_state == 2'd1) begin
                if (e55_rsp_ok) begin
                    e55_rsp_ok = 1'b0;
                    e55_idx    = e55_idx + 8'd1;
                    e55_state  = 2'd0;
                end else if (e55_dly >= E55_TMO) begin
                    e55_err    = 1'b1;
                    e55_state  = 2'd2;
                    e55_done   = 1'b1;
                    e55_active = 1'b0;
                    $display("[%t] E55: FAIL timeout idx=%0d tag=%02x dly=%0d",
                             $time, e55_idx, e55_tag[e55_idx], e55_dly);
                    e55_finish;
                end else begin
                    e55_dly = e55_dly + 32'd1;
                end
            end
        end
    endtask

    // 构造 3DW + 可选 1DW 数据的请求 TLP 帧 (CfgRd/CfgWr/MemRd/MemWr)
    // dw2: Cfg=寄存器字节偏移 (DW2[11:2]=DW号); Mem=低 32 位地址
    task mk_req;
        input [7:0]  ftype_b3;
        input [31:0] dw2;
        input [7:0]  tag;
        input [31:0] wdata;
        input        wr;
        reg [31:0] lc;
        integer ci, ilen;
        begin
            tlpx_mem[0]  = {1'b1, 8'hFB};
            tlpx_mem[1]  = {1'b0, {4'h0, dll_seq[11:8]}};
            tlpx_mem[2]  = {1'b0, dll_seq[7:0]};
            // 勘误 E31: TLP 头/数据改为真实线序 (DW 内 MSB 字节先传, 与 RP 帧
            // 及 tl_cfg E27 之后的解析一致)。旧实现 DW 内反排 (len 在首字节,
            // Fmt/Type 在末字节), 只与旧 tl_cfg 对称成立。
            tlpx_mem[3]  = {1'b0, ftype_b3};
            tlpx_mem[4]  = {1'b0, 8'h00};
            tlpx_mem[5]  = {1'b0, 8'h00};
            tlpx_mem[6]  = {1'b0, 8'h01};
            tlpx_mem[7]  = {1'b0, 8'h00};      // byte4 = ReqID[15:8]
            tlpx_mem[8]  = {1'b0, 8'h00};      // byte5 = ReqID[7:0]
            tlpx_mem[9]  = {1'b0, tag};        // byte6 = Tag
            tlpx_mem[10] = {1'b0, 8'h0F};      // byte7 = {LBE=0, FBE=F} (Spec)
            tlpx_mem[11] = {1'b0, dw2[31:24]};
            tlpx_mem[12] = {1'b0, dw2[23:16]};
            tlpx_mem[13] = {1'b0, dw2[15:8]};
            tlpx_mem[14] = {1'b0, dw2[7:0]};
            ilen = 15;
            if (wr) begin
                // E50: Spec §2.2.1 TLP 数据载荷为 Little-Endian (byte0=wdata[7:0] 首发)
                tlpx_mem[15] = {1'b0, wdata[7:0]};
                tlpx_mem[16] = {1'b0, wdata[15:8]};
                tlpx_mem[17] = {1'b0, wdata[23:16]};
                tlpx_mem[18] = {1'b0, wdata[31:24]};
                ilen = 19;
            end
            lc = 32'hFFFFFFFF;
            for (ci = 1; ci < ilen; ci = ci + 1)
                lc = crc32_byte(lc, tlpx_mem[ci][7:0]);
            lc = ~lc;
            tlpx_mem[ilen+0] = {1'b0, lc[7:0]};
            tlpx_mem[ilen+1] = {1'b0, lc[15:8]};
            tlpx_mem[ilen+2] = {1'b0, lc[23:16]};
            tlpx_mem[ilen+3] = {1'b0, lc[31:24]};
            tlpx_mem[ilen+4] = {1'b1, 8'hFD};
            tlpx_len  = ilen + 5;
            tlpx_pend = 1;
            dll_seq   = dll_seq + 12'd1;
            // [v1.1] 统计发往被测端口的 TLP 类别/数据信用 (UpdateFC 上界检查)
            if (ftype_b3[4:0] == 5'b01010) begin
                fc_sent_ch = fc_sent_ch + 12'd1;
                if (ftype_b3[6]) fc_sent_cd = fc_sent_cd + 12'd1;
            end else if ((ftype_b3[4:3] == 2'b10) ||
                         ((ftype_b3[4:0] == 5'b00000) && ftype_b3[6])) begin
                fc_sent_ph = fc_sent_ph + 12'd1;
                if (ftype_b3[6]) fc_sent_pd = fc_sent_pd + 12'd1;
            end else begin
                fc_sent_nh = fc_sent_nh + 12'd1;
                if (ftype_b3[6]) fc_sent_nd = fc_sent_nd + 12'd1;
            end
        end
    endtask

    reg [7:0]  r_kind_q, r_link_q, r_lane_q, r_tc_q;
    reg [7:0]  r_cnt;

    task rx_sym;
        input [7:0] sym;
        input        k;
        reg   [7:0] d;
        reg         is_com, is_skp;
        begin
            is_com = k && (sym == K_COM);
            is_skp = k && (sym == K_SKP);
            if (is_com) begin
                $display("[%t] STUBCOM: rx_lfsr=%04h", $time, rx_lfsr);
                d = sym; rx_lfsr = 16'hFFFF;
                rx_in_ts = 1'b1; rx_ts_idx = 5'd1;
            end else if (is_skp) begin
                d = sym;
                rx_in_ts = 1'b0;          // SKP 打断 TS 序列
            end else begin
                if (k || rx_in_ts || !SCRAM) d = sym;
                else d = sym ^ {rx_lfsr[8], rx_lfsr[9], rx_lfsr[10], rx_lfsr[11],
                                rx_lfsr[12], rx_lfsr[13], rx_lfsr[14], rx_lfsr[15]};
                // LFSR 推进 (除 SKP 外每符号 8 步)
                begin : adv
                    integer n; reg fb;
                    for (n = 0; n < 8; n = n + 1) begin
                        fb = rx_lfsr[15];
                        rx_lfsr = {rx_lfsr[14:5], rx_lfsr[4] ^ fb, rx_lfsr[3] ^ fb,
                                   rx_lfsr[2] ^ fb, rx_lfsr[1], rx_lfsr[0], fb};
                    end
                end
                // ---- DLL 层捕获 (L0 后的 DLLP/TLP; TS 内符号跳过) ----
                if (!rx_in_ts) begin
                    if (cap_st == 2'd0) begin
                        if (k && d == 8'h5C) begin
                            cap_st = 2'd1; dcnt = 0;
                            $display("[%t] STUB: SDP seen, rx_lfsr=%04h", $time, rx_lfsr);
                        end
                        else if (k && d == 8'hFB) begin
                            cap_st = 2'd2; tcnt = 0;
                            crc_a = 32'hFFFFFFFF; crc_b = 32'hFFFFFFFF;
                            lag0 = 0; lag1 = 0; lag2 = 0; lag3 = 0;
                        end
                    end else if (cap_st == 2'd1) begin
                        if (k && d == 8'hFD) begin
                            cap_st = 2'd0;
                            if (dcnt == 3'd6 &&
                                {dmem[5], dmem[4]} ==
                                crc16_dllp({dmem[3], dmem[2], dmem[1], dmem[0]})) begin
                                dllp_cnt = dllp_cnt + 1;
                                if (dmem[0][7:6] == 2'b01 && dmem[0][3:0] == 4'h0) begin
                                    // EP InitFC1: 精确检查信用值 (P/NP/Cpl)
                                    fc_init_check(dmem[0], dmem[1], dmem[2], dmem[3], 1'b0);
                                end else if (dmem[0][7:6] == 2'b11 && dmem[0][3:0] == 4'h0) begin
                                    // EP InitFC2: 精确检查信用值并等待三通道齐全
                                    fc_init_check(dmem[0], dmem[1], dmem[2], dmem[3], 1'b1);
                                end else if (dmem[0][7:6] == 2'b10 && dmem[0][3:0] == 4'h0) begin
                                    // EP UpdateFC: 检查累计信用单调性与合法上界
                                    ufc_cnt = ufc_cnt + 1;
                                    fc_ufc_check(dmem[0], dmem[1], dmem[2], dmem[3]);
                                end else if (dmem[0][7:4] == 4'h0) begin
                                    // ACK: 我们的 TLP 被确认 (中间检查点)
                                    $display("[%t] STUB: *** ACK RECEIVED seq=%0d bytes=%02x %02x %02x %02x %02x %02x ***",
                                             $time, {dmem[2][3:0], dmem[3]},
                                             dmem[0], dmem[1], dmem[3], dmem[4], dmem[5],
                                             dmem[2]);
                                end else if (dmem[0][7:4] == 4'h1) begin
                                    // NAK: 桩未重传/未发错帧, 收到 NAK 即链路层异常
                                    fc_err = 1'b1;
                                    $display("[%0t] STUB: FC BAD unexpected NAK from EP seq=%0d",
                                             $time, {dmem[2][3:0], dmem[3]});
                                end
                            end else begin
                                $display("[%t] STUB: DLLP CRC BAD cnt=%0d: %02x %02x %02x %02x %02x %02x calc=%04h",
                                         $time, dcnt, dmem[0], dmem[1], dmem[2],
                                         dmem[3], dmem[4], dmem[5],
                                         crc16_dllp({dmem[3], dmem[2], dmem[1], dmem[0]}));
                            end
                        end else if (dcnt < 6) begin
                            dmem[dcnt] = d;
                            dcnt = dcnt + 1;
                        end
                    end else begin
                        if (k && d == 8'hFD) begin
                            cap_st = 2'd0;
                            if (!(tcnt >= 18 && tcnt <= 39 &&   // E39: 0 数据 Cpl=18B
                                  {tmem[tcnt-1], tmem[tcnt-2], tmem[tcnt-3], tmem[tcnt-4]} == ~crc_b)) begin
                            begin
                                $display("[%t] STUB: TLP LCRC BAD (len=%0d)", $time, tcnt);
                                $display("         bytes: %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x",
                                    tmem[0],tmem[1],tmem[2],tmem[3],tmem[4],tmem[5],
                                    tmem[6],tmem[7],tmem[8],tmem[9],tmem[10],tmem[11]);
                                $display("                %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x",
                                    tmem[12],tmem[13],tmem[14],tmem[15],tmem[16],tmem[17],
                                    tmem[18],tmem[19],tmem[20],tmem[21],tmem[22],tmem[23]);
                                $display("                %02x %02x %02x %02x %02x %02x %02x %02x",
                                    tmem[24],tmem[25],tmem[26],tmem[27],tmem[28],tmem[29],
                                    tmem[30],tmem[31]);
                            end
                            end else if ({tmem[0][3:0], tmem[1]} != next_rcv_seq_c &&
                                         (next_rcv_seq_c - {tmem[0][3:0], tmem[1]}) < 12'h800) begin
                                // 重复帧 (dl_tx 重放): 重发 ACK, 不计数
                                ack_pend = 1'b1;
                                ack_seq  = {tmem[0][3:0], tmem[1]};
                                $display("[%t] STUB: dup TLP seq=%0d (replay) -> re-ACK",
                                         $time, ack_seq);
                            end else begin
                                next_rcv_seq_c = next_rcv_seq_c + 12'd1;
                                ack_pend = 1'b1;
                                ack_seq  = {tmem[0][3:0], tmem[1]};
                                if (tmem[2] == 8'h4A) begin
                                    // CplD (Spec 2.0 Fig 2-23 + §2.2.1 Little-Endian payload):
                                    // data_le = {tmem[17], tmem[16], tmem[15], tmem[14]}
                                    if (tmem[12] == 8'h00) begin
                                        if (tmem[8] == 8'h00 && tmem[9] == 8'd4 &&
                                            {tmem[17], tmem[16], tmem[15], tmem[14]} ==
                                                {DEVICE_ID, VENDOR_ID}) begin
                                            cfgd_ok = 1'b1;
                                            $display("[%t] STUB: *** CfgRd CplD VERIFIED LE=%08x (wire %02x_%02x_%02x_%02x) ***",
                                                     $time, {tmem[17], tmem[16], tmem[15], tmem[14]},
                                                     tmem[14], tmem[15], tmem[16], tmem[17]);
                                        end else
                                            $display("[%t] STUB: CfgRd CplD BAD bc=%02x%02x LE=%08x (exp=%08x)",
                                                     $time, tmem[8], tmem[9],
                                                     {tmem[17], tmem[16], tmem[15], tmem[14]},
                                                     {DEVICE_ID, VENDOR_ID});
                                    end else if (tmem[12] == 8'h01) begin
                                        if (tmem[8] == 8'h00 && tmem[9] == 8'd4 &&
                                            {tmem[17], tmem[16], tmem[15], tmem[14]} == 32'hCAFE_0001) begin
                                            memrd_ok = 1'b1;
                                            $display("[%t] STUB: *** MemRd CplD VERIFIED LE=CAFE_0001 (BAR0 读回) ***", $time);
                                        end else
                                            $display("[%t] STUB: MemRd CplD BAD bc=%02x%02x LE=%08x (exp=CAFE_0001)",
                                                     $time, tmem[8], tmem[9],
                                                     {tmem[17], tmem[16], tmem[15], tmem[14]});
                                    end else if (tmem[12] == 8'h02) begin
                                        if (tmem[8] == 8'h00 && tmem[9] == 8'd4 &&
                                            {tmem[17], tmem[16], tmem[15], tmem[14]} == 32'hFFFF_F000) begin
                                            bar_size_ok = 1'b1;
                                            $display("[%t] STUB: *** BAR0 SIZING VERIFIED mask=FFFF_F000 (4KB) ***", $time);
                                        end else
                                            $display("[%t] STUB: BAR0 SIZING BAD LE=%08x (exp=FFFF_F000)",
                                                     $time, {tmem[17], tmem[16], tmem[15], tmem[14]});
                                    end else if (tmem[12] == 8'h04) begin
                                        if (tmem[8] == 8'h00 && tmem[9] == 8'd4 &&
                                            {tmem[17], tmem[16], tmem[15], tmem[14]} == 32'h0000_0000) begin
                                            ro_bar_ok = 1'b1;
                                            $display("[%t] STUB: *** ROM BAR RO VERIFIED LE=0000_0000 (E49 OK) ***", $time);
                                        end else
                                            $display("[%t] STUB: ROM BAR RO BAD LE=%08x (exp=0000_0000)",
                                                     $time, {tmem[17], tmem[16], tmem[15], tmem[14]});
                                    end else if (tmem[12] == 8'h05) begin
                                        if (tmem[8] == 8'h00 && tmem[9] == 8'd4 &&
                                            {tmem[17], tmem[16], tmem[15], tmem[14]} == 32'h0000_0000) begin
                                            ext_cfg_ok = 1'b1;
                                            $display("[%t] STUB: *** EXT CFG 0x100 VERIFIED LE=0000_0000 (E51 OK) ***", $time);
                                        end else
                                            $display("[%t] STUB: EXT CFG 0x100 BAD LE=%08x (exp=0000_0000)",
                                                     $time, {tmem[17], tmem[16], tmem[15], tmem[14]});
                                    end else if (((sw_mode || sw_solo) &&
                                                  (tmem[12] == 8'h41 || tmem[12] == 8'h42 ||
                                                   (tmem[12] >= 8'h51 && tmem[12] <= 8'h5E))) ||
                                                 (sw_mode && tmem[12] >= 8'h11 && tmem[12] <= 8'h19)) begin
                                        // ---- +SWITCH / +SOLO: 交换机 CplD 检查 (含 0x42 与 E55 表) ----
                                        sw_chk_cpld(tmem[12], {tmem[17], tmem[16], tmem[15], tmem[14]});
                                    end else
                                        $display("[%t] STUB: CplD tag=%02x (未知请求)", $time, tmem[12]);
                                end else if (tmem[2] == 8'h0A) begin
                                    // E39/E52 + E55: Cpl(无数据) -- byte6=tmem[8]: 00=SC, 20=UR; byte7=tmem[9]=BC(4)
                                    if ((sw_mode || sw_solo) && e55_active && (e55_idx < e55_n) &&
                                        (tmem[12] == e55_tag[e55_idx]) && tmem[12][0]) begin
                                        // E55 写响应: 表驱动 Cpl(SC) 全头字段校验
                                        e55_cpl_sc_chk(tmem[12]);
                                    end else if ((sw_mode || sw_solo) &&
                                                 (tmem[12] == 8'h43 ||
                                                  (tmem[12] >= 8'h51 && tmem[12] <= 8'h5D && tmem[12][0]))) begin
                                        e55_err = 1'b1;
                                        $display("[%t] E55: FAIL 非期望 Cpl(SC) tag=%02x idx=%0d state=%0d",
                                                 $time, tmem[12], e55_idx, e55_state);
                                    end else if (tmem[8][7:5] == 3'b001 && tmem[9] == 8'd4) begin
                                        if ((sw_mode || sw_solo) && e55_active && (e55_idx < e55_n) &&
                                            (tmem[12] == e55_tag[e55_idx])) begin
                                            // E55 请求收到 UR: 记失败并推进, 不混淆旧 UR 用例
                                            e55_err = 1'b1;
                                            e55_rsp_ok = 1'b1;
                                            $display("[%t] E55: FAIL 收到 UR (期望正常完成) tag=%02x idx=%0d",
                                                     $time, tmem[12], e55_idx);
                                        end else begin
                                            ur_ok = 1'b1;
                                            if (sw_mode) sw_ur_ok = 1'b1;
                                            $display("[%t] STUB: *** Cpl(UR) VERIFIED tag=%02x Status=%02x BC=%0d CplID=%02x%02x ***",
                                                     $time, tmem[12], tmem[8], tmem[9], tmem[6], tmem[7]);
                                        end
                                    end else if (tmem[8][7:5] == 3'b000) begin
                                        cfgwr_cpl_cnt = cfgwr_cpl_cnt + 1;
                                        if (sw_mode) begin
                                            sw_wr_cnt = sw_wr_cnt + 8'd1;
                                            // tag0 Cpl(SC) 按 CplID 分类计数 (up/d0/d1/ep0/ep1)
                                            if ({tmem[6], tmem[7]} == {bb, 8'h00})
                                                sw_sc_up = sw_sc_up + 8'd1;
                                            else if ({tmem[6], tmem[7]} == {(bb + 8'd1), 8'h00})
                                                sw_sc_d0 = sw_sc_d0 + 8'd1;
                                            else if ({tmem[6], tmem[7]} == {(bb + 8'd1), 8'h08})
                                                sw_sc_d1 = sw_sc_d1 + 8'd1;
                                            else if ({tmem[6], tmem[7]} == {(bb + 8'd2), 8'h00})
                                                sw_sc_ep0 = sw_sc_ep0 + 8'd1;
                                            else if ({tmem[6], tmem[7]} == {(bb + 8'd3), 8'h00})
                                                sw_sc_ep1 = sw_sc_ep1 + 8'd1;
                                            else
                                                sw_err = 1'b1;
                                        end
                                        $display("[%t] STUB: *** CfgWr Cpl(SC) VERIFIED cnt=%0d tag=%02x CplID=%02x%02x ***",
                                                 $time, cfgwr_cpl_cnt, tmem[12], tmem[6], tmem[7]);
                                        if (cfgwr_cpl_cnt >= 8) cfgwr_ok = 1'b1;
                                    end
                                end else if (tmem[2] == 8'h40 || tmem[2] == 8'h60) begin
                                    // EP posted MemWr: 期望 MSI (addr=MSI_ADDR, LE data={0,MSI_DATA})
                                    if ({tmem[10], tmem[11], tmem[12], tmem[13]} == MSI_ADDR &&
                                        {tmem[17], tmem[16], tmem[15], tmem[14]} == {16'h0000, MSI_DATA}) begin
                                        msi_ok = 1'b1;
                                        if (sw_mode) sw_msi_ok = 1'b1;
                                        $display("[%t] STUB: *** MSI VERIFIED addr=%08x LE=%08x ***",
                                                 $time, {tmem[10], tmem[11], tmem[12], tmem[13]},
                                                 {tmem[17], tmem[16], tmem[15], tmem[14]});
                                    end else
                                        $display("[%t] STUB: posted MemWr BAD addr=%08x LE=%08x (exp %08x/%08x)",
                                                 $time, {tmem[10], tmem[11], tmem[12], tmem[13]},
                                                 {tmem[17], tmem[16], tmem[15], tmem[14]},
                                                 MSI_ADDR, {16'h0000, MSI_DATA});
                                end else
                                    $display("[%t] STUB: TLP OK seq=%0d ftype=%02x (未分类)",
                                             $time, next_rcv_seq_c - 12'd1, tmem[5]);
                                if (!sw_mode && !sw_solo &&
                                    cfgd_ok && memrd_ok && msi_ok && cfgwr_ok && bar_size_ok && ro_bar_ok && ext_cfg_ok && ur_ok)
                                    pass_flag = 1'b1;
                            end
                        end else if (tcnt < 40) begin
                            tmem[tcnt] = d;
                            tcnt = tcnt + 1;
                            if (!k) begin
                                crc_a = crc32_byte(crc_a, d);
                                if (tcnt >= 5) crc_b = crc32_byte(crc_b, lag0);  // 跳过 lag 前 4 个零字节
                                lag0 = lag1; lag1 = lag2; lag2 = lag3; lag3 = d;
                            end
                        end
                    end
                end

                // ---- TS 字段收集 ----
                if (rx_in_ts) begin
                    case (rx_ts_idx)
                        5'd1: rx_ts_link = d;
                        5'd2: rx_ts_lane = d;
                        5'd3: rx_ts_nfts = d;
                        5'd4: rx_ts_rate = d;
                        5'd5: rx_ts_tc   = d;
                        5'd15: begin
                            rx_ts_id = d;
                            rx_in_ts = 1'b0;
                            ts_done;
                        end
                        default: ;
                    endcase
                    rx_ts_idx = rx_ts_idx + 5'd1;
                end
            end
        end
    endtask

    task ts_done;
        reg [7:0] kind;
        reg       same;
        begin
            if (rx_ts_id == TS1_ID) kind = 8'h11;
            else if (rx_ts_id == TS2_ID) kind = 8'h22;
            else kind = 8'hEE;

            if (kind == 8'hEE) begin
                r_cnt = 8'd0;
            end else begin
                same = (kind == r_kind_q) && (rx_ts_link == r_link_q) &&
                       (rx_ts_lane == r_lane_q) && (rx_ts_tc == r_tc_q);
                if (same) r_cnt = r_cnt + 8'd1;
                else      r_cnt = 8'd1;
                if (r_cnt < 12)
                    $display("[%t] RESP: TS kind=%02h link=%02x lane=%02x rate=%02x tc=%02x cnt=%0d",
                             $time, kind, rx_ts_link, rx_ts_lane, rx_ts_rate, rx_ts_tc, r_cnt);
                if (rx_ts_link == K_PAD && rx_ts_lane == K_PAD)
                    peer_nfts = rx_ts_nfts;
                r_kind_q = kind; r_link_q = rx_ts_link;
                r_lane_q = rx_ts_lane; r_tc_q = rx_ts_tc;

                // ---- 事件判定 (下游角色: 与上游 EP 的状态序列配对) ----
                if (kind == 8'h22 && rx_ts_link == K_PAD && rx_ts_lane == K_PAD && r_cnt == 8'd8)
                    ev_ts2_pad8 = 1'b1;                       // EP Polling.Config
                if (kind == 8'h11 && rx_ts_link == K_PAD && rx_ts_lane == K_PAD && r_cnt == 8'd2)
                    ev_ts1_pad2 = 1'b1;                       // EP Cfg.LW.Start (TS1 PAD,PAD)
                if (kind == 8'h11 && rx_ts_link == AS_LINK && rx_ts_lane == K_PAD && r_cnt >= 8'd2)
                    ev_ts1_link2 = 1'b1;                      // EP Cfg.LW.Accept (TS1 Link,PAD)
                if (kind == 8'h11 && rx_ts_link == AS_LINK && rx_ts_lane == 8'h00 && r_cnt >= 8'd2)
                    ev_ts1_link0 = 1'b1;                      // EP Cfg.LN.Wait (TS1 Link,0)
                if (kind == 8'h22 && rx_ts_link == AS_LINK && rx_ts_lane == 8'h00 && r_cnt >= 8'd2)
                    ev_ts2_link2 = 1'b1;                      // EP Cfg.Complete 开始
                if (kind == 8'h22 && rx_ts_link == AS_LINK && rx_ts_lane == 8'h00 && r_cnt >= 8'd8)
                    ev_ts2_match8 = 1'b1;                     // EP Complete 收满
            end
        end
    endtask

    // ==================================================================
    // 主状态机
    // ==================================================================
    integer n;
    initial begin
        st = S_EI; q_wr = 0; q_rd = 0;
        tx_lfsr = 16'hFFFF; rx_lfsr = 16'hFFFF;
        tx_skp_cnt = 40'd0;
        rx_in_ts = 1'b0; rx_ts_idx = 5'd0;
        r_kind_q = 8'h00; r_link_q = 8'h00; r_lane_q = 8'h00; r_tc_q = 8'h00; r_cnt = 8'd0;
        rx_ts_nfts = 8'h00; peer_nfts = 8'hFF;
        pipe_tx_data = 16'h0000; pipe_tx_charisk = 2'b00; pipe_tx_elec_idle = 1'b1;
        ev_ts2_pad8 = 0; ev_lw_accept = 0; ev_lw_accept2 = 0; ev_ts2_link2 = 0; ev_ts2_match8 = 0; ev_link = 8'h00;
        lw1_cnt = 8'd0; cpl_ts2_sent = 8'd0;
        dll_fi1_sent = 0; dll_ch = 0; dll_fi2_sent = 0; dll_active = 0;
        dll_cfgrd = 0; dll_seq = 0; dll_gap = 0; ep_fc1_bm = 0;
        ep_fc2_bm = 0; fc_err = 0;
        fc_sent_ph = 0; fc_sent_pd = 0; fc_sent_nh = 0; fc_sent_nd = 0;
        fc_sent_ch = 0; fc_sent_cd = 0;
        fc_prv_ph = 2; fc_prv_pd = 1; fc_prv_nh = 4; fc_prv_nd = 1;
        fc_prv_ch = 2; fc_prv_cd = 1;
        ep_ifc2_seen = 0; pass_flag = 0; dllp_cnt = 0;
        dll_send = 0; tlpx_pend = 0; dll_sel_tlp = 0;
        cap_st = 0; dcnt = 0; tcnt = 0;
        crc_a = 32'hFFFFFFFF; crc_b = 32'hFFFFFFFF;
        lag0 = 0; lag1 = 0; lag2 = 0; lag3 = 0;
        ufc_cnt = 0;
        cfgd_ok = 0; memrd_ok = 0; msi_ok = 0; tx_step = 0; tlpx_len = 0;
        ack_pend = 0; ack_seq = 0;
        rec_done = 0; rec_ts_cnt = 8'd0;
        cfgwr_ok = 0; cfgwr_cpl_cnt = 0;
        bar_size_ok = 0; ro_bar_ok = 0; ext_cfg_ok = 0; ur_ok = 0;
        sw_step = 8'd0; sw_dly = 16'd0; sw_wr_cnt = 8'd0; sw_pre = 8'd0;
        sw_cfg = 4'd0; sw_18_ok = 1'b0;
        sw_ep0_ok = 0; sw_ep1_ok = 0; sw_d0_ok = 0; sw_d1_ok = 0;
        sw_mem0_ok = 0; sw_mem1_ok = 0; sw_mem1b_ok = 0; sw_ur_ok = 0;
        sw_msi_ok = 0; sw_up_ok = 0; sw_err = 0;
        sw_sc_up = 0; sw_sc_d0 = 0; sw_sc_d1 = 0; sw_sc_ep0 = 0; sw_sc_ep1 = 0;
        e55_n = 8'd0; e55_idx = 8'd0; e55_state = 2'd0;
        e55_active = 0; e55_rsp_ok = 0; e55_err = 0; e55_done = 0; e55_dly = 32'd0;
    end

    reg [3:0] st_d = 4'hF;
    reg seen_com;
    initial seen_com = 1'b0;

    always @(posedge pipe_clk or negedge pipe_rst_n) begin
        if (!pipe_rst_n) begin
            st <= S_EI; q_wr = 0; q_rd = 0;
            pipe_tx_elec_idle <= 1'b1;
            pipe_tx_data <= 16'h0000; pipe_tx_charisk <= 2'b00;
            ev_ts2_pad8 = 0; ev_lw_accept = 0; ev_lw_accept2 = 0; ev_ts2_link2 = 0; ev_ts2_match8 = 0;
            ev_ts1_pad2 = 0; ev_ts1_link2 = 0;
            seen_com = 1'b0; st_d = 4'hF; lw1_cnt = 8'd0; cpl_ts2_sent = 8'd0;
            dll_fi1_sent = 0; dll_ch = 0; dll_fi2_sent = 0; dll_active = 0;
            dll_cfgrd = 0; dll_seq = 0; dll_gap = 0; ep_fc1_bm = 0;
            ep_fc2_bm = 0; fc_err = 0;
            fc_sent_ph = 0; fc_sent_pd = 0; fc_sent_nh = 0; fc_sent_nd = 0;
            fc_sent_ch = 0; fc_sent_cd = 0;
            fc_prv_ph = 2; fc_prv_pd = 1; fc_prv_nh = 4; fc_prv_nd = 1;
            fc_prv_ch = 2; fc_prv_cd = 1;
            ep_ifc2_seen = 0; pass_flag = 0; dll_send = 0; tlpx_pend = 0; dll_sel_tlp = 0;
            cap_st = 0; dcnt = 0; tcnt = 0;
            cfgd_ok = 0; memrd_ok = 0; msi_ok = 0; tx_step = 0; tlpx_len = 0;
            ack_pend = 0; ack_seq = 0;
            cfgwr_ok = 0; cfgwr_cpl_cnt = 0;
            bar_size_ok = 0; ro_bar_ok = 0; ext_cfg_ok = 0; ur_ok = 0;
            sw_step = 8'd0; sw_dly = 16'd0; sw_wr_cnt = 8'd0; sw_pre = 8'd0;
            sw_cfg = 4'd0; sw_18_ok = 1'b0;
            sw_ep0_ok = 0; sw_ep1_ok = 0; sw_d0_ok = 0; sw_d1_ok = 0;
            sw_mem0_ok = 0; sw_mem1_ok = 0; sw_mem1b_ok = 0; sw_ur_ok = 0;
            sw_msi_ok = 0; sw_up_ok = 0; sw_err = 0;
            sw_sc_up = 0; sw_sc_d0 = 0; sw_sc_d1 = 0; sw_sc_ep0 = 0; sw_sc_ep1 = 0;
            e55_n = 8'd0; e55_idx = 8'd0; e55_state = 2'd0;
            e55_active = 0; e55_rsp_ok = 0; e55_err = 0; e55_done = 0; e55_dly = 32'd0;
        end else begin
            ev_ts2_pad8 = 1'b0; ev_lw_accept = 1'b0;
            ev_lw_accept2 = 1'b0; ev_ts2_link2 = 1'b0; ev_ts2_match8 = 1'b0;
            ev_ts1_pad2 = 1'b0; ev_ts1_link2 = 1'b0; ev_ts1_link0 = 1'b0;

            // ---------- 接收解析 ----------
            if (pipe_rx_valid) begin
                rx_sym(pipe_rx_data[7:0],  pipe_rx_charisk[0]);
                rx_sym(pipe_rx_data[15:8], pipe_rx_charisk[1]);
                if (!seen_com) begin
                    // S_EI 下只在见到 COM 后启动
                end
            end

            // ---------- 状态转移 ----------
            if (st != st_d) begin
                $display("[%t] RESP: st %02h -> %02h (ev: t2pad8=%b lw_acc=%b ln_acc=%b cpl8=%b link=%02h)",
                         $time, st_d, st, ev_ts2_pad8, ev_lw_accept, ev_ts2_link2, ev_ts2_match8, ev_link);
                st_d = st;
            end

            case (st)
                S_EI: begin
                    pipe_tx_elec_idle <= 1'b1;
                    if (rx_in_ts && pipe_rx_valid) begin
                        // 对端开始发 TS -> 进入 Polling 应答
                        st <= S_POLL_T1;
                        pipe_tx_elec_idle <= 1'b0;
                        q_wr = q_rd;                 // 清发送队列
                        tx_lfsr = 16'hFFFF;
                        tx_skp_cnt = 40'd0;
                    end
                end

                S_POLL_T1: begin
                    if (ev_ts2_pad8) st <= S_CFG_T2;
                end

                S_CFG_T2: begin
                    if (ev_ts1_pad2) begin
                        st <= S_CFG_LW1; lw1_cnt = 8'd0;
                    end
                end

                S_CFG_LW1: begin
                    // 持续发 TS1(AS_LINK, PAD) 直到 EP 的 LW.Accept (TS1 Link,PAD x2)
                    if (ev_ts1_link2) st <= S_CFG_LW2;
                end

                S_CFG_LW2: begin
                    // 持续发 TS1(AS_LINK, 0); EP 转 LN 后 (TS1 Link,0 x2) 我方以 TS2 响应
                    if (ev_ts1_link0) st <= S_CFG_LN;
                    if (ev_ts2_link2) begin
                        st <= S_COMPLETE; cpl_ts2_sent = 8'd0;
                    end
                end

                S_CFG_LN: begin
                    if (ev_ts2_link2) begin
                        st <= S_COMPLETE; cpl_ts2_sent = 8'd0;
                    end
                end

                S_COMPLETE: begin
                    // Spec 4.2.6.3.5: 收到 8 个连续匹配 TS2 且首个之后发满 16 个 TS2
                    if (cpl_ts2_sent >= 8'd16) st <= S_L0;   // EP 已见 >=8 匹配 TS2
                end

                S_L0: begin
                    // 可选 +TEST_REC: CfgRd 验证通过且 ACK 发完后主动发起 Recovery.RcvrLock
                    if ($test$plusargs("TEST_REC") && dll_active && !rec_done &&
                        tx_step == 5'd1 && cfgd_ok && !dll_send && !tlpx_pend && !ack_pend &&
                        dll_gap >= 10'd180 && q_wr == q_rd) begin
                        $display("[%t] RESP: +TEST_REC initiating Recovery.RcvrLock (TS1 Link=%02x Lane=00)", $time, AS_LINK);
                        st <= S_REC_LOCK;
                        rec_ts_cnt = 8'd0;
                    end
                end

                S_REC_LOCK: begin
                    if ((ev_ts1_link0 || ev_ts2_link2) && rec_ts_cnt >= 8'd10) begin
                        st <= S_REC_CFG;
                        rec_ts_cnt = 8'd0;
                    end
                end

                S_REC_CFG: begin
                    if (ev_ts2_match8 && rec_ts_cnt >= 8'd16) begin
                        $display("[%t] RESP: +TEST_REC Recovery done -> back to L0", $time);
                        st <= S_L0;
                        rec_done = 1'b1;
                        dll_gap  = 10'd0;
                    end
                end
                default: st <= S_EI;
            endcase

            // ---------- E55 表驱动序列推进 (每拍一次; 响应由 rx 解析侧置位) ----------
            if ((sw_mode || sw_solo) && dll_active && e55_active)
                e55_engine;

            // ---------- 发送填充 ----------
            if (q_wr == q_rd) begin
                case (st)
                    S_POLL_T1:  enqueue_ts(K_PAD, K_PAD, TS1_ID);
                    S_CFG_T2:   enqueue_ts(K_PAD, K_PAD, TS2_ID);
                    S_CFG_LW1:  enqueue_ts(AS_LINK, K_PAD, TS1_ID);
                    S_CFG_LW2:  enqueue_ts(AS_LINK, 8'h00, TS1_ID);
                    S_CFG_LN:   enqueue_ts(AS_LINK, 8'h00, TS2_ID);
                    S_COMPLETE: begin
                        enqueue_ts(AS_LINK, 8'h00, TS2_ID);
                        cpl_ts2_sent = cpl_ts2_sent + 8'd1;
                    end
                    S_REC_LOCK: begin
                        enqueue_ts(AS_LINK, 8'h00, TS1_ID);
                        rec_ts_cnt = rec_ts_cnt + 8'd1;
                    end
                    S_REC_CFG: begin
                        enqueue_ts(AS_LINK, 8'h00, TS2_ID);
                        rec_ts_cnt = rec_ts_cnt + 8'd1;
                    end
                    S_L0: begin
                        // ---- DLL 帧调度 (优先于空闲; 队列 32 深可容 20 字节 TLP) ----
                        if (dll_send) begin
                            // 帧前插入 SKP OS: COM 复位对端解扰器, 保证帧首相位对齐
                            enqueue_sym(8'hBC, 1'b1, 1'b0, 1'b0);
                            enqueue_sym(8'h1C, 1'b1, 1'b0, 1'b0);
                            enqueue_sym(8'h1C, 1'b1, 1'b0, 1'b0);
                            enqueue_sym(8'h1C, 1'b1, 1'b0, 1'b0);
                            tx_skp_cnt = 40'd0;
                            if (dll_sel_tlp && tlpx_pend) begin
                                for (n = 0; n < tlpx_len; n = n + 1)
                                    enqueue_sym(tlpx_mem[n][7:0], tlpx_mem[n][8], 1'b1, 1'b0);
                                tlpx_pend = 0;
                                dll_sel_tlp = 0;
                                dll_send = 0;
                                dll_gap = 0;
                            end else begin
                                // DLLP 帧: SDP(K) b0..b5 END(K) (Spec 4.2.2: 8b/10b 8 符号)
                                enqueue_sym(8'h5C, 1'b1, 1'b0, 1'b0);
                                enqueue_sym(dll_frame[7:0],   1'b0, 1'b1, 1'b0);
                                enqueue_sym(dll_frame[15:8],  1'b0, 1'b1, 1'b0);
                                enqueue_sym(dll_frame[23:16], 1'b0, 1'b1, 1'b0);
                                enqueue_sym(dll_frame[31:24], 1'b0, 1'b1, 1'b0);
                                enqueue_sym(dll_frame[39:32], 1'b0, 1'b1, 1'b0);
                                enqueue_sym(dll_frame[47:40], 1'b0, 1'b1, 1'b0);
                                enqueue_sym(8'hFD, 1'b1, 1'b1, 1'b0);
                                dll_send = 0;
                                dll_gap = 0;
                            end
                        end else if (dll_gap < 10'd200) begin
                            dll_gap = dll_gap + 10'd1;
                            // 间隙发扰码空闲 (线不得静默: EP 的解扰器在持续推进)
                            enqueue_sym(8'h00, 1'b0, 1'b1, 1'b0);
                            enqueue_sym(8'h00, 1'b0, 1'b1, 1'b0);
                        end else if (!dll_active) begin
                            // FC 初始化调度
                            dll_send = 1;
                            dll_sel_tlp = 0;
                            dll_gap = 0;
                            if (!dll_fi1_sent) begin
                                // InitFC1 轮播 P->NP->Cpl (E42: P/NP HdrFC=08h,
                                // CPL 无限信用 HdrFC=00/Dat=000)
                                dll_frame = mk_dllp_bits(
                                    (dll_ch == 2'd0) ? 8'h40 :
                                    (dll_ch == 2'd1) ? 8'h50 : 8'h60,
                                    (dll_ch == 2'd2) ? 12'h000 : 12'h008,
                                    (dll_ch == 2'd2) ? 12'h000 : 12'h1B5);
                                dll_ch = dll_ch + 2'd1;
                                if (dll_ch == 2'd3) begin
                                    dll_fi1_sent = 1;      // 三件套发完一轮
                                    dll_ch = 2'd0;         // FI2 从 P 重新轮播
                                end
                            end else if (ep_fc1_bm == 3'b111 && !dll_fi2_sent) begin
                                // FI1 完成 -> FI2: InitFC2 轮播 (E42 同布局)
                                dll_frame = mk_dllp_bits(
                                    (dll_ch == 2'd0) ? 8'hC0 :
                                    (dll_ch == 2'd1) ? 8'hD0 : 8'hE0,
                                    (dll_ch == 2'd2) ? 12'h000 : 12'h008,
                                    (dll_ch == 2'd2) ? 12'h000 : 12'h1B5);
                                dll_ch = dll_ch + 2'd1;
                                if (dll_ch == 2'd3) dll_fi2_sent = 1;
                            end else if (ep_ifc2_seen) begin
                                dll_active = 1;
                                dll_send = 0;
                                $display("[%t] STUB: DLL DL_ACTIVE (EP FI2 received)", $time);
                            end else begin
                                dll_send = 0;   // 条件未齐, 回到等待
                            end
                        end else begin
                            // DL 激活: RC 事务序列推进 (一帧/步, 帧完 gap 后进下一步)
                            if (ack_pend) begin
                                // E55 离线分析修复: ACK 优先于下一条请求 (原条件 !tlpx_pend
                                // 会被 e55_engine 立即置位的 tlpx_pend 永久饿死, 触发 512 拍超时重放)
                                // ACK DLLP: type=00, seq 在 {b2[3:0],b3} (勘误 E30,
                                // 与 dl_rx 出/入向新布局及 RP 实测帧一致)
                                dll_frame = mk_dllp_bits(8'h00, 12'h000, ack_seq);
                                ack_pend = 0;
                                dll_send = 1;
                                dll_sel_tlp = 0;
                                dll_gap  = 0;
                            end else if (sw_solo) begin
                                // ============ +SOLO: 只有交换机 (下行无设备) ============
                                // E55 离线复现: 主机先读 up Type1 学习 Primary, 写 up 0x18=0007_0501,
                                // 再访问 bus5 dev0 (down0) 的 0x44/0x04; 全部走表驱动断言
                                case (sw_step)
                                    8'd0: begin
                                        e55_start_solo;
                                        sw_step = 8'd1;
                                    end
                                    8'd1: if (e55_done) sw_step = 8'd2;
                                    default: ;   // PASS/FAIL 由 e55_finish 输出
                                endcase
                            end else if (sw_mode) begin
                                // ================= +SWITCH 枚举序列 =================
                                // 说明: 配置写后按固定时钟数等待 (CfgWr 完成是 posted,
                                // 不参与 tag 校验), 再发下一条, 避免依赖计数。
                                // 前置 (E53): 先读上行端口自己 (Type0 bus{b}), 真实主机
                                // 也一样; 上行端口据此学习 Primary Bus, 之后的
                                // down/EP 总线号都相对它平移。
                                if (sw_pre == 8'd0) begin
                                    mk_req(8'h04, {bb, 8'h00, 8'h00, 8'h00}, 8'h41, 32'h0, 1'b0);
                                    sw_pre = 8'd1;
                                    $display("[%t] SW: CfgRd0 bus%0d dev0 (tag41, up Type1 local, learn Primary)",
                                             $time, bb);
                                end else if (sw_pre == 8'd1) begin
                                    if (sw_up_ok) sw_pre = 8'd2;
                                end else if (sw_cfg < 4'd8) begin
                                    // E54: 模拟主机/固件写 0x18 给三个桥分配总线号
                                    case (sw_cfg)
                                        4'd0: begin
                                            mk_req(8'h44, {bb, 8'h00, 8'h00, 8'h18}, 8'h00, sw_18_up(bb), 1'b1);
                                            sw_cfg = 4'd1; sw_dly = 16'd0;
                                            $display("[%t] SW: CfgWr0 bus%0d dev0 0x18 = %08x (up pri/sec/sub)",
                                                     $time, bb, sw_18_up(bb));
                                        end
                                        4'd1: if (sw_dly < 16'd3000) sw_dly = sw_dly + 16'd1;
                                              else begin sw_dly = 16'd0; sw_cfg = 4'd2; end
                                        4'd2: begin
                                            mk_req(8'h45, {(bb + 8'd1), 8'h00, 8'h00, 8'h18}, 8'h00, sw_18_d0(bb), 1'b1);
                                            sw_cfg = 4'd3; sw_dly = 16'd0;
                                            $display("[%t] SW: CfgWr1 bus%0d dev0 0x18 = %08x (down0 pri/sec/sub)",
                                                     $time, bb + 8'd1, sw_18_d0(bb));
                                        end
                                        4'd3: if (sw_dly < 16'd3000) sw_dly = sw_dly + 16'd1;
                                              else begin sw_dly = 16'd0; sw_cfg = 4'd4; end
                                        4'd4: begin
                                            mk_req(8'h45, {(bb + 8'd1), 8'h08, 8'h00, 8'h18}, 8'h00, sw_18_d1(bb), 1'b1);
                                            sw_cfg = 4'd5; sw_dly = 16'd0;
                                            $display("[%t] SW: CfgWr1 bus%0d dev1 0x18 = %08x (down1 pri/sec/sub)",
                                                     $time, bb + 8'd1, sw_18_d1(bb));
                                        end
                                        4'd5: if (sw_dly < 16'd3000) sw_dly = sw_dly + 16'd1;
                                              else begin sw_dly = 16'd0; sw_cfg = 4'd6; end
                                        4'd6: begin
                                            mk_req(8'h04, {bb, 8'h00, 8'h00, 8'h18}, 8'h42, 32'h0, 1'b0);
                                            sw_cfg = 4'd7; sw_dly = 16'd0;
                                            $display("[%t] SW: CfgRd0 bus%0d dev0 0x18 (tag42, 读回分配值)",
                                                     $time, bb);
                                        end
                                        4'd7: if (sw_18_ok) sw_cfg = 4'd8;
                                              else if (sw_dly >= 16'd8000) begin
                                                  $display("[%t] SW: FAIL 0x18 读回超时", $time);
                                                  sw_cfg = 4'd8;
                                              end else sw_dly = sw_dly + 16'd1;
                                        default: sw_cfg = 4'd8;
                                    endcase
                                end else
                                case (sw_step)
                                    // --- EP0 (bus2 dev0): 开 MemSpace/BusMaster + 装 BAR0 ---
                                    8'd0: begin
                                        mk_req(8'h45, {(bb + 8'd2), 8'h00, 8'h00, 8'h04},
                                               8'h00, 32'h0000_0006, 1'b1);
                                        sw_step = 8'd1; sw_dly = 8'd0;
                                        $display("[%t] SW: CfgWr1 bus%0d dev0 Command=0x0006", $time, bb + 8'd2);
                                    end
                                    8'd1: if (sw_dly < 16'd3000) sw_dly = sw_dly + 16'd1;
                                          else begin sw_dly = 16'd0; sw_step = 8'd2; end
                                    8'd2: begin
                                        mk_req(8'h45, {(bb + 8'd2), 8'h00, 8'h00, 8'h10},
                                               8'h00, 32'hDFB0_0000, 1'b1);
                                        sw_step = 8'd3; sw_dly = 8'd0;
                                        $display("[%t] SW: CfgWr1 bus%0d dev0 BAR0=DFB00000", $time, bb + 8'd2);
                                    end
                                    8'd3: if (sw_dly < 16'd3000) sw_dly = sw_dly + 16'd1;
                                          else begin sw_dly = 16'd0; sw_step = 8'd4; end
                                    // --- EP1 (bus3 dev0) ---
                                    8'd4: begin
                                        mk_req(8'h45, {(bb + 8'd3), 8'h00, 8'h00, 8'h04},
                                               8'h00, 32'h0000_0006, 1'b1);
                                        sw_step = 8'd5; sw_dly = 8'd0;
                                        $display("[%t] SW: CfgWr1 bus%0d dev0 Command=0x0006", $time, bb + 8'd3);
                                    end
                                    8'd5: if (sw_dly < 16'd3000) sw_dly = sw_dly + 16'd1;
                                          else begin sw_dly = 16'd0; sw_step = 8'd6; end
                                    8'd6: begin
                                        mk_req(8'h45, {(bb + 8'd3), 8'h00, 8'h00, 8'h10},
                                               8'h00, 32'hDFB0_1000, 1'b1);
                                        sw_step = 8'd7; sw_dly = 8'd0;
                                        $display("[%t] SW: CfgWr1 bus%0d dev0 BAR0=DFB01000", $time, bb + 8'd3);
                                    end
                                    8'd7: if (sw_dly < 16'd3000) sw_dly = sw_dly + 16'd1;
                                          else begin sw_dly = 16'd0; sw_step = 8'd8; end
                                    // --- 配置读: EP0 / EP1 / down0 / down1 ---
                                    8'd8: begin
                                        mk_req(8'h05, {(bb + 8'd2), 8'h00, 8'h00, 8'h00}, 8'h11, 32'h0, 1'b0);
                                        sw_step = 8'd9;
                                        $display("[%t] SW: CfgRd1 bus%0d dev0 (tag11, EP0)", $time, bb + 8'd2);
                                    end
                                    8'd9: if (sw_ep0_ok) sw_step = 8'd10;
                                    8'd10: begin
                                        mk_req(8'h05, {(bb + 8'd3), 8'h00, 8'h00, 8'h00}, 8'h13, 32'h0, 1'b0);
                                        sw_step = 8'd11;
                                        $display("[%t] SW: CfgRd1 bus%0d dev0 (tag13, EP1)", $time, bb + 8'd3);
                                    end
                                    8'd11: if (sw_ep1_ok) sw_step = 8'd12;
                                    8'd12: begin
                                        mk_req(8'h05, {(bb + 8'd1), 8'h00, 8'h00, 8'h00}, 8'h14, 32'h0, 1'b0);
                                        sw_step = 8'd13;
                                        $display("[%t] SW: CfgRd1 bus%0d dev0 (tag14, down0 Type1)", $time, bb + 8'd1);
                                    end
                                    8'd13: if (sw_d0_ok) sw_step = 8'd14;
                                    8'd14: begin
                                        mk_req(8'h05, {(bb + 8'd1), 8'h08, 8'h00, 8'h00}, 8'h15, 32'h0, 1'b0);
                                        sw_step = 8'd15;
                                        $display("[%t] SW: CfgRd1 bus%0d dev1 (tag15, down1 Type1)", $time, bb + 8'd1);
                                    end
                                    8'd15: if (sw_d1_ok) sw_step = 8'd16;
                                    // --- 内存读写: 两窗口隔离 ---
                                    8'd16: begin
                                        mk_req(8'h40, 32'hDFB0_0000, 8'h00, 32'hA5A5_1234, 1'b1);
                                        sw_step = 8'd17; sw_dly = 8'd0;
                                        $display("[%t] SW: MemWr EP0 BAR0[0] = A5A51234", $time);
                                    end
                                    8'd17: if (sw_dly < 16'd3000) sw_dly = sw_dly + 16'd1;
                                          else begin sw_dly = 16'd0; sw_step = 8'd18; end
                                    8'd18: begin
                                        mk_req(8'h00, 32'hDFB0_0000, 8'h16, 32'h0, 1'b0);
                                        sw_step = 8'd19;
                                        $display("[%t] SW: MemRd EP0 BAR0[0] (tag16)", $time);
                                    end
                                    8'd19: if (sw_mem0_ok) sw_step = 8'd20;
                                    8'd20: begin
                                        mk_req(8'h00, 32'hDFB0_1000, 8'h17, 32'h0, 1'b0);
                                        sw_step = 8'd21;
                                        $display("[%t] SW: MemRd EP1 BAR0[0] (tag17, 应仍为 DEAD0000)", $time);
                                    end
                                    8'd21: if (sw_mem1_ok) sw_step = 8'd22;
                                    8'd22: begin
                                        mk_req(8'h40, 32'hDFB0_1000, 8'h00, 32'h5A5A_5678, 1'b1);
                                        sw_step = 8'd23; sw_dly = 8'd0;
                                        $display("[%t] SW: MemWr EP1 BAR0[0] = 5A5A5678", $time);
                                    end
                                    8'd23: if (sw_dly < 16'd3000) sw_dly = sw_dly + 16'd1;
                                          else begin sw_dly = 16'd0; sw_step = 8'd24; end
                                    8'd24: begin
                                        mk_req(8'h00, 32'hDFB0_1000, 8'h18, 32'h0, 1'b0);
                                        sw_step = 8'd25;
                                        $display("[%t] SW: MemRd EP1 BAR0[0] (tag18)", $time);
                                    end
                                    8'd25: if (sw_mem1b_ok) sw_step = 8'd26;
                                    // --- 窗口外访问 -> UR ---
                                    8'd26: begin
                                        mk_req(8'h00, 32'hDEAD_0000, 8'h19, 32'h0, 1'b0);
                                        sw_step = 8'd27;
                                        $display("[%t] SW: MemRd 0xDEAD0000 (tag19, 期望 UR)", $time);
                                    end
                                    8'd27: if (sw_ur_ok) sw_step = 8'd28;
                                    // --- MSI: 配 EP0 能力寄存器, 敲 BAR0 word15 触发 MSI ---
                                    8'd28: begin
                                        mk_req(8'h45, {(bb + 8'd2), 8'h00, 8'h00, 8'h50},
                                               8'h00, 32'h0001_6005, 1'b1);
                                        sw_step = 8'd29; sw_dly = 8'd0;
                                        $display("[%t] SW: CfgWr1 bus%0d dev0 MsgCtrl=0x00016005", $time, bb + 8'd2);
                                    end
                                    8'd29: if (sw_dly < 16'd3000) sw_dly = sw_dly + 16'd1;
                                          else begin sw_dly = 16'd0; sw_step = 8'd30; end
                                    8'd30: begin
                                        mk_req(8'h45, {(bb + 8'd2), 8'h00, 8'h00, 8'h54},
                                               8'h00, MSI_ADDR, 1'b1);
                                        sw_step = 8'd31; sw_dly = 8'd0;
                                        $display("[%t] SW: CfgWr1 bus%0d dev0 MsgAddrLo=%08x", $time, bb + 8'd2, MSI_ADDR);
                                    end
                                    8'd31: if (sw_dly < 16'd3000) sw_dly = sw_dly + 16'd1;
                                          else begin sw_dly = 16'd0; sw_step = 8'd32; end
                                    8'd32: begin
                                        mk_req(8'h45, {(bb + 8'd2), 8'h00, 8'h00, 8'h58},
                                               8'h00, {16'h0000, MSI_DATA}, 1'b1);
                                        sw_step = 8'd33; sw_dly = 8'd0;
                                        $display("[%t] SW: CfgWr1 bus%0d dev0 MsgData=0x%04x", $time, bb + 8'd2, MSI_DATA);
                                    end
                                    8'd33: if (sw_dly < 16'd3000) sw_dly = sw_dly + 16'd1;
                                          else begin sw_dly = 16'd0; sw_step = 8'd34; end
                                    8'd34: begin
                                        mk_req(8'h45, {(bb + 8'd2), 8'h00, 8'h00, 8'h5C},
                                               8'h00, 32'h0, 1'b1);
                                        sw_step = 8'd35; sw_dly = 8'd0;
                                        $display("[%t] SW: CfgWr1 bus%0d dev0 reserved 0x5C (RO 0)", $time, bb + 8'd2);
                                    end
                                    8'd35: if (sw_dly < 16'd3000) sw_dly = sw_dly + 16'd1;
                                          else begin sw_dly = 16'd0; sw_step = 8'd36; end
                                    8'd36: begin
                                        mk_req(8'h40, 32'hDFB0_003C, 8'h00, 32'hCAFE_0001, 1'b1);
                                        sw_step = 8'd37; sw_dly = 8'd0;
                                        $display("[%t] SW: MemWr EP0 doorbell (BAR0 word15) -> 期望 MSI", $time);
                                    end
                                    8'd37: if (sw_dly < 16'd6000) sw_dly = sw_dly + 16'd1;
                                          else begin sw_dly = 16'd0; sw_step = 8'd38; end
                                    8'd38: if (sw_msi_ok) sw_step = 8'd39;
                                    8'd39: begin
                                        e55_start_switch;
                                        sw_step = 8'd40;
                                        $display("[%t] SW: E55 启动 (down0 bus%0d dev0 0x44/0x04 写读, 14 笔)",
                                                 $time, bb + 8'd1);
                                    end
                                    8'd40: if (e55_done) sw_step = 8'd41;
                                    default: ;   // PASS/FAIL 由 e55_finish 输出
                                endcase
                            end else if (tx_step == 5'd0) begin
                                dll_cfgrd = 1;
                                mk_req(8'h04, 32'h0000_0000, 8'h00, 32'h0, 1'b0);
                                tx_step = 5'd1;
                                $display("[%t] STUB: CfgRd0 sent (seq=%0d)", $time, dll_seq-12'd1);
                            end else if (tx_step == 5'd1 && cfgd_ok) begin
                                // E49: Command 复位=0x0000, 先写 0x0006 使能 MemSpace+BusMaster
                                mk_req(8'h44, 32'h0000_0004, 8'h00, 32'h0000_0006, 1'b1);
                                tx_step = 5'd2;
                                $display("[%t] STUB: CfgWr Command=0x0006 (Mem+BM En)", $time);
                            end else if (tx_step == 5'd2) begin
                                // E52: MSI Cap 移至 0x50..0x5C (无重叠)
                                mk_req(8'h44, 32'h0000_0050, 8'h00, 32'h0001_6005, 1'b1);
                                tx_step = 5'd3;
                                $display("[%t] STUB: CfgWr MsgCtrl En (0x50)", $time);
                            end else if (tx_step == 5'd3) begin
                                mk_req(8'h44, 32'h0000_0054, 8'h00, MSI_ADDR, 1'b1);
                                tx_step = 5'd4;
                                $display("[%t] STUB: CfgWr MsgAddrLo (0x54)", $time);
                            end else if (tx_step == 5'd4) begin
                                mk_req(8'h44, 32'h0000_0058, 8'h00, {16'h0000, MSI_DATA}, 1'b1);
                                tx_step = 5'd5;
                                $display("[%t] STUB: CfgWr MsgData (0x58)", $time);
                            end else if (tx_step == 5'd5) begin
                                mk_req(8'h44, 32'h0000_005C, 8'h00, 32'h0, 1'b1);
                                tx_step = 5'd6;
                                $display("[%t] STUB: CfgWr reserved 0x5C (RO 0)", $time);
                            end else if (tx_step == 5'd6) begin
                                mk_req(8'h40, 32'h0000_003C, 8'h00, 32'hCAFE_0001, 1'b1);
                                tx_step = 5'd7;
                                $display("[%t] STUB: MemWr doorbell (BAR0 word15 = CAFE_0001)", $time);
                            end else if (tx_step == 5'd7) begin
                                mk_req(8'h00, 32'h0000_003C, 8'h01, 32'h0, 1'b0);
                                tx_step = 5'd8;
                                $display("[%t] STUB: MemRd BAR0 word15 (tag1)", $time);
                            end else if (tx_step == 5'd8 && memrd_ok) begin
                                // E41: BAR0 Sizing 探测 (写 FFFFFFFF -> 读回 FFFFF000)
                                mk_req(8'h44, 32'h0000_0010, 8'h02, 32'hFFFF_FFFF, 1'b1);
                                tx_step = 5'd9;
                                $display("[%t] STUB: CfgWr BAR0 sizing (0x10 = FFFF_FFFF)", $time);
                            end else if (tx_step == 5'd9) begin
                                // E51: 写扩展空间 0x110 不得污染基本空间 0x10 (BAR0)!
                                mk_req(8'h44, 32'h0000_0110, 8'h05, 32'h1234_5678, 1'b1);
                                tx_step = 5'd10;
                                $display("[%t] STUB: CfgWr Ext 0x110 (must not clobber BAR0)", $time);
                            end else if (tx_step == 5'd10) begin
                                mk_req(8'h04, 32'h0000_0010, 8'h02, 32'h0, 1'b0);
                                tx_step = 5'd11;
                                $display("[%t] STUB: CfgRd BAR0 mask (tag2)", $time);
                            end else if (tx_step == 5'd11 && bar_size_ok) begin
                                // E51: 读扩展空间 0x100 须返回 0x0000_0000 (绝不混叠回 0x00 VID/DID!)
                                mk_req(8'h04, 32'h0000_0100, 8'h05, 32'h0, 1'b0);
                                tx_step = 5'd12;
                                $display("[%t] STUB: CfgRd Ext 0x100 (tag5, expect 0000_0000)", $time);
                            end else if (tx_step == 5'd12 && ext_cfg_ok) begin
                                // E49: Expansion ROM BAR (0x30) 写 FFFFFFFF -> 必须读回 00000000
                                mk_req(8'h44, 32'h0000_0030, 8'h04, 32'hFFFF_FFFF, 1'b1);
                                tx_step = 5'd13;
                                $display("[%t] STUB: CfgWr ROM BAR (0x30 = FFFF_FFFF, expect RO 0)", $time);
                            end else if (tx_step == 5'd13) begin
                                mk_req(8'h04, 32'h0000_0030, 8'h04, 32'h0, 1'b0);
                                tx_step = 5'd14;
                                $display("[%t] STUB: CfgRd ROM BAR (tag4)", $time);
                            end else if (tx_step == 5'd14 && ro_bar_ok) begin
                                // E39/E52: 扫描 Function 1 -> 须回 Cpl(UR), BC=4, CplID=00:00.0 (自身 BDF)
                                mk_req(8'h04, 32'h0001_0000, 8'h03, 32'h0, 1'b0);
                                tx_step = 5'd15;
                                $display("[%t] STUB: CfgRd0 Fn=1 (expect UR, tag3)", $time);
                            end
                            if (!dll_send) begin
                                if (tlpx_pend) begin
                                    // 本拍有 TLP 待发 (ACK/DLLP 调度优先于 TLP; 见 dll_sel_tlp)
                                    dll_send = 1;
                                    dll_sel_tlp = 1;
                                    dll_gap = 0;
                                end else if (tx_skp_cnt >= 40'd1350 && dll_gap >= 10'd200) begin
                                    enqueue_sym(K_COM, 1'b1, 1'b0, 1'b0);
                                    enqueue_sym(K_SKP, 1'b1, 1'b0, 1'b0);
                                    enqueue_sym(K_SKP, 1'b1, 1'b0, 1'b0);
                                    enqueue_sym(K_SKP, 1'b1, 1'b0, 1'b0);
                                    tx_skp_cnt = 40'd0;
                                end else if (dll_gap >= 10'd200) begin
                                    enqueue_sym(8'h00, 1'b0, 1'b1, 1'b0);
                                    enqueue_sym(8'h00, 1'b0, 1'b1, 1'b0);
                                end else begin
                                    dll_gap = dll_gap + 10'd1;
                                end
                            end
                        end
                    end
                    default: ;
                endcase
            end

            // ---------- 发送弹出 ----------
            if (st == S_EI) begin
                pipe_tx_data      <= 16'h0000;
                pipe_tx_charisk   <= 2'b00;
                pipe_tx_elec_idle <= 1'b1;
            end else begin
                pipe_tx_elec_idle <= 1'b0;
                if (q_rd != q_wr) begin
                    pipe_tx_data    <= q[q_rd][7:0];
                    pipe_tx_charisk <= {q[q_rd][8], q[q_rd][8]};
                    q_rd = (q_rd + 1) & 31;
                    if (1) begin
                        pipe_tx_data[15:8] <= q[q_rd][7:0];
                        pipe_tx_charisk[1] <= q[q_rd][8];
                        q_rd = (q_rd + 1) & 31;
                    end
                end
            end
        end
    end

endmodule
