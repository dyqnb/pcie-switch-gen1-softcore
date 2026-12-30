`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// tl_cfg.v -- TL 配置空间 + 8 深 RX 请求 FIFO + TLP 分类/组装 (严格对齐 PCIe 2.0)
//
// 勘误 E46 (真机 BIOS 卡死根因 #1):
//   入口新增 8 深入站 TLP FIFO (与 dl_fc 通告的 OUR_HDR_NP=8 严格匹配, 永不溢出),
//   主机背靠背流水发多条 CfgRd0/CfgWr0 时绝不静默丢弃 (消除 ila9/10 实测 rx=45/tx=41).
// 勘误 E49 (真机 BIOS 卡死根因 #2):
//   Type0 配置空间改为严格写白名单: BAR1..BAR5 (0x14..0x24)、Expansion ROM BAR
//   (0x30)、CardBus CIS (0x28) 与全部 Cap 头均严格只读 0 (防止 BIOS 探测写 FFFFFFFF
//   后误读出非法 BAR 或可启动 Option ROM 导致开机挂死); Command 复位值改 0x0000.
// 勘误 E50/E51/E52 (ila11 真机死循环抓现行根因修复):
//   E50: PCIe TLP 数据载荷为 Little-Endian (Spec §2.2.1: byte0=data[7:0] 先上链路;
//        仅 Header 及 4DW 地址为 Big-Endian)。原实现将 CplD/CfgWr/MemWr/MSI 数据全部
//        反序, 导致主机读出错误 VID/CapPtr/BAR0(0x00F0_FFFF 误判为 I/O BAR)且无法写 Command.
//   E51: CfgRd0/CfgWr0 的 ExtReg[3:0] 位于 Byte10[3:0] = cur_hdr[83:80] (Spec Fig 2-17),
//        原 cur_hdr[87:84] 恒 0 导致 0x100..0xFFC 全部混叠回 0x00..0xFF, 触发 BIOS 扩展
//        能力链读 0x100 返非零乱码并陷入 0x0FFF 跨 Function 死循环 (ila11 实锤).
//   E52: MSI Cap 移至 0x50..0x5F (0x40 PM -> 0x50 MSI -> 0x60 PCIe v2 0x60..0x9B), 消除
//        原 0x80 MSI 与 PCIe Cap v2 DevCap2(0x84)/DevCtl2(0x88)/LinkCap2(0x8C) 重叠;
//        UR 响应按 Spec §2.2.9 填写目标 CompleterID 与 ByteCount=4.
//-----------------------------------------------------------------------------
module tl_cfg #(
    parameter [15:0] VENDOR_ID = 16'h10EE,
    parameter [15:0] DEVICE_ID = 16'h8010,
    parameter [7:0]  REV_ID    = 8'h00,
    parameter [31:0] BAR0_MASK = 32'hFFFF_F000   // 4KB 32-bit Non-Prefetchable Mem BAR
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        link_up,
    input  wire        dl_active,
    // dl_rx 递交 (3DW 头, 单拍脉冲; 头后数据 4DW)
    input  wire        rx_tlp_vld,
    input  wire [11:0] rx_tlp_seq,
    input  wire [95:0] rx_tlp_hdr,
    input  wire [127:0] rx_tlp_dw,
    // dl_tx 加载接口 (ld_rdy 电平, ld_vld 单拍, ld_type: 0=Cpl 1=Posted)
    output reg         ld_vld,
    output reg  [95:0] ld_hdr,
    output reg  [127:0] ld_data,
    output reg  [2:0]  ld_ndw,
    output reg  [1:0]  ld_type,
    input  wire        ld_rdy,
    // 入站 TLP 从 rq 弹出(消费)时释放信用元数据 (单拍, 0=P 1=NP 2=Cpl)
    output reg         rc_rel_vld,
    output reg  [1:0]  rc_rel_ch,
    output reg         rc_rel_has_data,
    output reg  [5:0]  rc_rel_ndw,
    // 用户 BAR0 接口 (读写 tl_bar0; rdata 同步读, 晚 1 拍)
    input  wire [31:0] bar0_rdata,
    output reg         bar0_we,
    output reg  [31:0] bar0_wdata,
    output reg  [3:0]  bar0_wbe,
    output reg  [9:0]  bar0_addr,
    // 用户 MSI 请求 (单拍脉冲)
    input  wire        msi_req
);
    // ------------------------------------------------------------------
    // E46: 8 深入站 TLP FIFO (消除背靠背流水请求丢包) + 1 拍寄存解码级 (保时序)
    // ------------------------------------------------------------------
    (* ram_style = "distributed" *) reg [95:0]  rq_hdr [0:7];
    (* ram_style = "distributed" *) reg [127:0] rq_dw  [0:7];
    reg [3:0]   rq_wr, rq_rd;
    wire        rq_empty = (rq_wr == rq_rd);
    wire        rq_full  = (rq_wr[3] != rq_rd[3]) && (rq_wr[2:0] == rq_rd[2:0]);

    reg         cur_vld;
    reg [95:0]  cur_hdr;
    reg [127:0] cur_dw;

    // ------------------------------------------------------------------
    // Type0 配置空间: 4-bit 字节使能标准同步 BRAM 模板
    // ------------------------------------------------------------------
    (* ram_style = "block" *) reg [31:0] cfg [0:63];

    reg [5:0]  cfg_ra;
    reg [3:0]  cfg_we;
    reg [5:0]  cfg_wa;
    reg [31:0] cfg_wdata;
    reg [31:0] cfg_rdata;

    // 控制位影子寄存器
    reg        cmd_mem_en;             // Command.MemSpaceEnable (0x04 bit 1, 复位 0)
    reg [19:0] bar0_base;              // BAR0[31:12] 基址
    reg        msi_en;                 // MSI MsgCtrl.MSIEnable  (0x50 bit 16)
    reg [31:0] msg_addr_lo;            // MSI MsgAddrLo          (0x54)
    reg [15:0] msg_data;               // MSI MsgData            (0x58[15:0])
    reg [15:0] completer_id;           // E40: 从 Cfg TLP 捕获 {Bus, Dev, Fn}

    // 响应/组装寄存器
    reg         cfg_pend;
    reg [2:0]   cpl_ndw_q;
    reg [95:0]  cpl_hdr_q;
    reg [127:0] cpl_data_q;
    reg         fetch_pend;
    reg         fetch_d2;
    reg         fetch_bar;
    reg         bar0_in_rng_q;         // BAR0 演示寄存器仅 64B, 其余 4KB 内偏移读 0
    reg         cfg_in_rng_q;
    // [v1.1/B4] MSI pending 计数 (饱和, 支持连续门铃/背压滞留; 禁能清空)
    reg [3:0]   msi_pend_cnt;
    wire        msi_pend = (msi_pend_cnt != 4'd0);
    wire [95:0] msi_hdr_w = {msg_addr_lo[7:0], msg_addr_lo[15:8],
                             msg_addr_lo[23:16], msg_addr_lo[31:24],
                             8'h0F, 8'h00, completer_id[7:0], completer_id[15:8],
                             8'h01, 8'h00, 8'h00, 8'h40};
    wire [127:0] msi_data_w = {96'd0, 16'h0000, msg_data[15:0]};

    // ---- 信用释放元数据: 在 rq 弹出时解码 (独立于 dl_rx 接收) ----
    wire        rq_pop       = !cur_vld && !rq_empty && !fetch_pend && !fetch_d2 && !cfg_pend;
    wire [95:0] rq_rel_hdr   = rq_hdr[rq_rd[2:0]];
    wire [4:0]  rq_rel_type  = rq_rel_hdr[4:0];
    wire        rq_rel_has_d = rq_rel_hdr[6];
    wire [9:0]  rq_rel_len   = {rq_rel_hdr[17:16], rq_rel_hdr[31:24]};
    wire        rq_rel_cpl   = (rq_rel_type == 5'b01010);
    wire        rq_rel_post  = (rq_rel_hdr[4:3] == 2'b10) ||
                               ((rq_rel_type == 5'b00000) && rq_rel_has_d);
    wire [1:0]  rq_rel_ch_w  = rq_rel_cpl ? 2'd2 : (rq_rel_post ? 2'd0 : 2'd1);
    // 硬件最大 4DW/信用单位; 超边界帧按 4DW 上限归还避免信用通告溢出
    wire [5:0]  rq_rel_ndw_w = !rq_rel_has_d ? 6'd0 :
                               ((rq_rel_len > 10'd4) ? 6'd4 : {2'b00, rq_rel_len[3:0]});

    // 输出槽保持握手 (ld_vld/ld_* 保持至 ld_vld && ld_rdy)
    wire ld_take      = ld_vld && ld_rdy;
    wire ld_slot_free = !ld_vld || ld_rdy;

    // 调试统计
    reg [15:0] stat_cfgrd, stat_cfgwr, stat_memrd, stat_memwr;
    reg [15:0] stat_cpld,  stat_cplw,  stat_ur,    stat_msi;

    integer i;
    initial begin
        for (i = 0; i < 64; i = i + 1) cfg[i] = 32'd0;
        // Type0 标准头 (0x00..0x3C) -- E49: Command 复位=0x0000, BAR1..5/ROM 恒 0
        cfg[0]  = {DEVICE_ID, VENDOR_ID};    // 0x00 VID/DID (RO)
        cfg[1]  = 32'h0010_0000;             // 0x04 Status(CapList=1) | Command=0x0000
        cfg[2]  = {24'h120000, REV_ID};      // 0x08 Class=Processing Accelerator | RevID (RO)
        cfg[3]  = 32'h0000_0000;             // 0x0C HeaderType=0 (Type0, Single-Function)
        cfg[4]  = 32'h0000_0000;             // 0x10 BAR0 (32-bit Non-Prefetch Mem, 4KB)
        // cfg[5..9] = BAR1..BAR5 = 0 (RO); cfg[10] = CardBus = 0 (RO); cfg[12] = ROM BAR = 0 (RO)
        cfg[11] = {DEVICE_ID, VENDOR_ID};    // 0x2C Subsystem ID / Subsystem VID (RO)
        cfg[13] = 32'h0000_0040;             // 0x34 Capabilities Pointer -> 0x40 (RO)
        cfg[15] = 32'h0000_0100;             // 0x3C IntPin=INTA(1,RO) | IntLine=0(RW)
        // 0x40: Power Management Capability (ID=01h, Next=50h, Ver=1.2)
        cfg[16] = 32'h0003_5001;             // 0x40 PMC | Next=0x50 | ID=0x01 (RO)
        cfg[17] = 32'h0000_0008;             // 0x44 PMCSR (No_Soft_Reset=1)
        // 0x50: MSI Capability (ID=05h, Next=60h, 32-bit only, MSIEnable=0; E52 无重叠)
        cfg[20] = 32'h0000_6005;             // 0x50 MsgCtrl(32-bit only,En=0) | Next=60 | ID=05
        // cfg[21..22] = 0x54 MsgAddrLo / 0x58 MsgData; 0x5C reserved RO 0 (32-bit MSI)
        // 0x60: PCIe Capability (ID=10h, Next=00h, Ver=2, Endpoint, 占 0x60..0x9B)
        cfg[24] = 32'h0002_0010;             // 0x60 PCIeCap(v2,EP) | Next=0x00 | ID=0x10 (RO)
        cfg[25] = 32'h0000_8000;             // 0x64 DevCap (MPS=128B, RoleBasedErr=1) (RO)
        cfg[26] = 32'h0000_2810;             // 0x68 DevSta | DevCtl (MRRS=512B, RO, NS)
        cfg[27] = 32'h0000_0011;             // 0x6C LinkCap (MaxWidth=x1, MaxSpeed=2.5GT/s, ASPM=0) (RO)
        cfg[28] = 32'h0011_0000;             // 0x70 LinkSta(x1, 2.5GT/s) | LinkCtl
        // cfg[29..32] = 0x74..0x80 Slot/Root 保留 0 (RO)
        // cfg[33..34] = 0x84 DevCap2 / 0x88 DevCtl2 = 0 (RO)
        cfg[35] = 32'h0000_0002;             // 0x8C LinkCap2 (Supported Speeds: 2.5GT/s) (RO)
        cfg[36] = 32'h0000_0001;             // 0x90 LinkSta2 | LinkCtl2 (Target=2.5GT/s)
    end

    always @(posedge clk) begin
        if (cfg_we[0]) cfg[cfg_wa][7:0]   <= cfg_wdata[7:0];
        if (cfg_we[1]) cfg[cfg_wa][15:8]  <= cfg_wdata[15:8];
        if (cfg_we[2]) cfg[cfg_wa][23:16] <= cfg_wdata[23:16];
        if (cfg_we[3]) cfg[cfg_wa][31:24] <= cfg_wdata[31:24];
        cfg_rdata <= cfg[cfg_ra];
    end

    // ------------------------------------------------------------------
    // 入站 TLP 解析 (基于纯寄存器 cur_hdr / cur_dw)
    // ------------------------------------------------------------------
    wire [7:0]  ftype      = cur_hdr[7:0];
    wire [2:0]  req_tc     = cur_hdr[14:12];
    wire [1:0]  req_attr   = cur_hdr[21:20];
    wire [7:0]  req_id_hi  = cur_hdr[39:32];
    wire [7:0]  req_id_lo  = cur_hdr[47:40];
    wire [7:0]  req_tag    = cur_hdr[55:48];
    wire [3:0]  first_be   = cur_hdr[59:56];
    wire [3:0]  last_be    = cur_hdr[63:60];

    wire        is_4dw     = ftype[5];
    wire        is_cfgrd0  = (ftype == 8'h04);
    wire        is_cfgwr0  = (ftype == 8'h44);
    wire        is_memrd   = (ftype == 8'h00) || (ftype == 8'h20);
    wire        is_memwr   = (ftype == 8'h40) || (ftype == 8'h60);
    wire        is_other_np = (ftype == 8'h05) || (ftype == 8'h45) ||
                              (ftype == 8'h02) || (ftype == 8'h42) ||
                              (ftype == 8'h22) || (ftype == 8'h62);

    // [v1.1] 协议合法性校验:
    //   * Length[9:0] 与头/载荷一致性已由 dl_rx 保证, 这里再限制本 IP 支持范围
    //     (配置请求 3DW+Length=1DW; 内存请求仅 3DW+Length=1DW; 4DW 地址不支持)
    //   * Memory 1DW 请求 FirstBE 必须为连续合法字节使能
    wire [9:0]  req_len    = {cur_hdr[17:16], cur_hdr[31:24]};
    wire        req_is_cfg = (ftype[4:1] == 4'b0010);   // Type0/Type1, 任意 Fmt
    wire        cfg_req_ok = (is_cfgrd0 || is_cfgwr0) && !is_4dw &&
                             (req_len == 10'd1);
    // [v1.1/B1] 1DW 请求 FirstBE 全 16 种合法 (含非连续 0101/1010/1001/1011/1101
    // 以及 0000 zero-length read); Length=1DW 隐含 LastBE=0000
    wire        mem_req_ok = !is_4dw && (req_len == 10'd1);

    wire [7:0]  cfg_bus    = cur_hdr[71:64];
    wire [7:0]  cfg_devfn  = cur_hdr[79:72];
    // E51: Spec Fig 2-17: Byte10={Rsvd[7:4], ExtReg[3:0]} -> cur_hdr[83:80]
    wire [9:0]  cfg_off    = {cur_hdr[83:80], cur_hdr[95:90]};
    wire        cfg_in_rng = (cfg_off[9:6] == 4'd0);

    // Header DW2 与 4DW 地址 (DW3) 为 Big-Endian; TLP 数据载荷为 Little-Endian (E50)
    wire [31:0] hdr_dw2    = {cur_hdr[71:64], cur_hdr[79:72],
                              cur_hdr[87:80], cur_hdr[95:88]};
    wire [31:0] dw3_be     = {cur_dw[7:0],   cur_dw[15:8],
                              cur_dw[23:16], cur_dw[31:24]};
    wire [31:0] mem_addr    = is_4dw ? dw3_be  : hdr_dw2;
    wire [31:0] mem_addr_hi = is_4dw ? hdr_dw2 : 32'd0;
    wire [31:0] wr_data     = (is_memwr && is_4dw) ? cur_dw[63:32] : cur_dw[31:0];

    // BAR0 命中: 需 Command.MemSpaceEn=1 且高 32 位为 0; bar0_base==0 时兼容未配 BAR 仿真
    wire        bar_hit    = cmd_mem_en && (mem_addr_hi == 32'd0) &&
                             ((bar0_base == 20'd0) || (mem_addr[31:12] == bar0_base));

    // UR 判定: 非法配置请求 / 目标 DevFn!=0 的 Type0 Cfg (本 EP 仅 dev0 fn0) /
    //          未命中 BAR0 或格式不支持的 MemRd / 未知 NP (含 3DW/4DW IO, Type1 Cfg)
    wire        ur_req     = (req_is_cfg && !(cfg_req_ok && (cfg_devfn == 8'd0))) ||
                             (is_memrd && (!bar_hit || !mem_req_ok)) ||
                             is_other_np;

    function [7:0] calc_bc_1dw;
        input [3:0] fbe;
        begin
            casez (fbe)
                4'b1??1: calc_bc_1dw = 8'd4;
                4'b01?1: calc_bc_1dw = 8'd3;
                4'b1?10: calc_bc_1dw = 8'd3;
                4'b0011: calc_bc_1dw = 8'd2;
                4'b0110: calc_bc_1dw = 8'd2;
                4'b1100: calc_bc_1dw = 8'd2;
                default: calc_bc_1dw = 8'd1;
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

    wire [7:0]  mem_bc  = calc_bc_1dw(first_be);
    wire [7:0]  mem_la  = {1'b0, mem_addr[6:2], calc_la_lo(first_be)};
    wire [7:0]  cpl_b1  = {1'b0, req_tc, 4'b0000};
    wire [7:0]  cpl_b2  = {2'b00, req_attr, 4'b0000};
    // 本 EP 的自身 BDF: 仅 dev0 fn0。成功 Cpl 与 Type0 配置类 UR 的 CompleterID
    // 必须是自身 BDF, 不能用请求里的目标 DevFn (否则 dev!=0 的非法 Cfg 会冒出
    // "幽灵设备" CompleterID); Type1 Cfg 的 Bus 字段是下游总线号, 其 UR 用已学到
    // 的 completer_id; 非配置 UR 同样用 completer_id。
    wire        is_cfg0  = req_is_cfg && !ftype[0];
    wire [15:0] self_cid = {cfg_bus, 8'h00};
    wire [15:0] ur_cid   = is_cfg0 ? self_cid : completer_id;
    // UR ByteCount/LowerAddress: 1DW MemRd (含 3DW/4DW 与全 FirstBE) 按
    // §2.3.1.1 填 mem_bc/mem_la; 其余 UR 与非 1DW MemRd 边界固定 BC=4/LA=0
    wire        ur_memrd_1dw = is_memrd && (req_len == 10'd1);
    wire [7:0]  ur_bc    = ur_memrd_1dw ? mem_bc : 8'h04;
    wire [7:0]  ur_la    = ur_memrd_1dw ? mem_la : 8'h00;

    // ---- E49/E52: 严格写白名单 (未列出寄存器如 BAR1..5 / ROM BAR 一律只读) ----
    reg [3:0]  w_be_wl;
    reg [31:0] w_data_wl;
    always @(*) begin
        w_be_wl   = 4'b0000;
        w_data_wl = wr_data;
        if (cfg_in_rng) begin
            case (cfg_off[5:0])
                6'd1: begin   // 0x04 Command[15:0] RW (无 IO BAR -> bit0 RO 0), Status RO
                    // 掩码 0x0546 (bit0 I/O Enable RO 0: 本 EP 无 I/O BAR;
                    // 交换机 Type1 端口有 I/O 窗口, 用 0x0547, 见 switch_cfg_type1.v)
                    w_be_wl   = {2'b00, first_be[1:0]};
                    w_data_wl = {16'h0010, wr_data[15:0] & 16'h0546};
                end
                6'd3: begin   // 0x0C CacheLineSize[7:0] RW, HeaderType RO
                    w_be_wl   = {3'b000, first_be[0]};
                    w_data_wl = {24'd0, wr_data[7:0]};
                end
                6'd4: begin   // 0x10 BAR0: 4KB 写掩码 FFFFF000
                    w_be_wl   = first_be;
                    w_data_wl = wr_data & BAR0_MASK;
                end
                6'd15: begin  // 0x3C IntLine[7:0] RW, IntPin=1 RO
                    w_be_wl   = {3'b000, first_be[0]};
                    w_data_wl = {24'h000001, wr_data[7:0]};
                end
                6'd17: begin  // 0x44 PMCSR: PowerState[1:0] RW, NoSoftReset=1 RO
                    w_be_wl   = {3'b000, first_be[0]};
                    w_data_wl = {24'd0, 4'h0, 1'b1, 1'b0, wr_data[1:0]};
                end
                6'd20: begin  // 0x50 MSI MsgCtrl[31:16] RW (32-bit MSI: 64bit capable bit23 = 0), Cap/Next=0x6005 RO
                    w_be_wl   = {first_be[3:2], 2'b00};
                    w_data_wl = {8'h00, 1'b0, wr_data[22:20], 3'b000, wr_data[16], 16'h6005};
                end
                6'd21: begin  // 0x54 MSI MsgAddrLo[31:2] RW
                    w_be_wl   = first_be;
                    w_data_wl = wr_data & 32'hFFFF_FFFC;
                end
                6'd22: begin  // 0x58 MSI MsgData[15:0] RW (32-bit MSI layout; 0x5C reserved RO 0)
                    w_be_wl   = {2'b00, first_be[1:0]};
                    w_data_wl = {16'd0, wr_data[15:0]};
                end
                6'd26: begin  // 0x68 DevCtl[15:0] RW, DevSta RO
                    w_be_wl   = {2'b00, first_be[1:0]};
                    w_data_wl = {16'd0, wr_data[15:0] & 16'h7CFF};
                end
                6'd28: begin  // 0x70 LinkCtl[15:0] RW (ASPM=0 -> bit1:0 RO 0), LinkSta RO
                    w_be_wl   = {2'b00, first_be[1:0]};
                    w_data_wl = {16'h0011, wr_data[15:0] & 16'h00C8};
                end
                default: begin
                    w_be_wl   = 4'b0000;   // BAR1..5, ROM BAR, Cap 头, Cap2 等一律 RO
                    w_data_wl = 32'd0;
                end
            endcase
        end
    end

    wire [31:0] fetch_data = fetch_bar ? (bar0_in_rng_q ? bar0_rdata : 32'd0) :
                             (cfg_in_rng_q ? cfg_rdata : 32'd0);

    // MSI 入账 (门铃请求且使能) / 出账 (成功装载进 ld 槽位); 同拍禁用写不得发旧 MSI
    wire        msi_disable_now = cur_vld && is_cfgwr0 && (cfg_off[5:0] == 6'd20) &&
                                  first_be[2] && !wr_data[16];
    wire        msi_enq  = msi_req && msi_en && !msi_disable_now;
    wire        msi_emit = ld_slot_free && !cfg_pend && msi_en && !msi_disable_now &&
                           ((msi_pend_cnt != 4'd0) || msi_req);

    // ------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rq_wr <= 4'd0; rq_rd <= 4'd0;
            cur_vld <= 1'b0; cur_hdr <= 96'd0; cur_dw <= 128'd0;
            cfg_pend <= 1'b0; cpl_ndw_q <= 3'd0; cpl_hdr_q <= 96'd0; cpl_data_q <= 128'd0;
            fetch_pend <= 1'b0; fetch_d2 <= 1'b0; fetch_bar <= 1'b0;
            bar0_in_rng_q <= 1'b1; cfg_in_rng_q <= 1'b1;
            msi_pend_cnt <= 4'd0;
            ld_vld <= 1'b0; ld_hdr <= 96'd0; ld_data <= 128'd0;
            ld_ndw <= 3'd0; ld_type <= 2'd0;
            rc_rel_vld <= 1'b0; rc_rel_ch <= 2'd0;
            rc_rel_has_data <= 1'b0; rc_rel_ndw <= 6'd0;
            bar0_wdata <= 32'd0; bar0_wbe <= 4'b0000; bar0_we <= 1'b0; bar0_addr <= 10'd0;
            cfg_we <= 4'b0000; cfg_wa <= 6'd0; cfg_wdata <= 32'd0; cfg_ra <= 6'd0;
            cmd_mem_en <= 1'b0;              // E49: Spec 复位 Command.MemSpaceEn=0
            bar0_base  <= 20'd0;
            msi_en <= 1'b0;
            msg_addr_lo <= 32'd0; msg_data <= 16'd0;
            completer_id <= 16'd0;
            stat_cfgrd <= 16'd0; stat_cfgwr <= 16'd0;
            stat_memrd <= 16'd0; stat_memwr <= 16'd0;
            stat_cpld  <= 16'd0; stat_cplw  <= 16'd0;
            stat_ur    <= 16'd0; stat_msi   <= 16'd0;
        end else begin
            if (ld_take) ld_vld <= 1'b0;
            rc_rel_vld <= 1'b0;
            bar0_we <= 1'b0;
            cfg_we  <= 4'b0000;

            if (!link_up || !dl_active) begin
                rq_wr <= 4'd0; rq_rd <= 4'd0; cur_vld <= 1'b0;
                cfg_pend <= 1'b0;
                fetch_pend <= 1'b0;
                fetch_d2 <= 1'b0;
                msi_pend_cnt <= 4'd0;
                ld_vld <= 1'b0;
                ld_hdr <= 96'd0; ld_data <= 128'd0;
                ld_ndw <= 3'd0; ld_type <= 2'd0;
                rc_rel_vld <= 1'b0;
            end else begin
                // ---- [Stage 0] 入站 TLP 始终入 8 深 FIFO (满且同拍弹出一条时不丢) ----
                if (rx_tlp_vld && (!rq_full || rq_pop)) begin
                    rq_hdr[rq_wr[2:0]] <= rx_tlp_hdr;
                    rq_dw[rq_wr[2:0]]  <= rx_tlp_dw;
                    rq_wr              <= rq_wr + 4'd1;
                end

                // ---- [Stage 1] 消费空闲时弹出一条到纯寄存器 cur_hdr/cur_dw ----
                if (rq_pop) begin
                    cur_hdr <= rq_hdr[rq_rd[2:0]];
                    cur_dw  <= rq_dw[rq_rd[2:0]];
                    cur_vld <= 1'b1;
                    rq_rd   <= rq_rd + 4'd1;
                    // 槽位已释放: 产生信用释放元数据供 dl_fc (下一拍计入)
                    rc_rel_vld      <= 1'b1;
                    rc_rel_ch       <= rq_rel_ch_w;
                    rc_rel_has_data <= rq_rel_has_d;
                    rc_rel_ndw      <= rq_rel_ndw_w;
                end

                // ---- [Stage 2] 入站 TLP 分类与执行 (纯寄存器出发) ----
                if (cur_vld) begin
                    cur_vld <= 1'b0;
                    if (ur_req) begin
                        stat_ur    <= stat_ur + 16'd1;
                        cpl_hdr_q  <= {ur_la, req_tag, req_id_lo, req_id_hi,
                                       ur_bc, 8'h20, ur_cid[7:0], ur_cid[15:8],
                                       8'h00, cpl_b2, cpl_b1, 8'h0A};
                        cpl_ndw_q  <= 3'd0;
                        cpl_data_q <= 128'd0;
                        cfg_pend   <= 1'b1;
                    end else if (is_cfgrd0) begin
                        stat_cfgrd   <= stat_cfgrd + 16'd1;
                        completer_id <= self_cid;
                        cpl_hdr_q    <= {8'h00, req_tag, req_id_lo, req_id_hi,
                                         8'h04, 8'h00, self_cid[7:0], self_cid[15:8],
                                         8'h01, cpl_b2, cpl_b1, 8'h4A};
                        cpl_ndw_q    <= 3'd1;
                        cfg_ra       <= cfg_off[5:0];
                        cfg_in_rng_q <= cfg_in_rng;
                        fetch_bar    <= 1'b0;
                        fetch_pend   <= 1'b1;
                    end else if (is_cfgwr0) begin
                        stat_cfgwr   <= stat_cfgwr + 16'd1;
                        completer_id <= self_cid;
                        stat_cplw    <= stat_cplw + 16'd1;
                        cpl_hdr_q    <= {8'h00, req_tag, req_id_lo, req_id_hi,
                                         8'h04, 8'h00, self_cid[7:0], self_cid[15:8],
                                         8'h00, cpl_b2, cpl_b1, 8'h0A};
                        cpl_ndw_q    <= 3'd0;
                        cpl_data_q   <= 128'd0;
                        cfg_pend     <= 1'b1;
                        if (w_be_wl != 4'b0000) begin
                            cfg_we    <= w_be_wl;
                            cfg_wa    <= cfg_off[5:0];
                            cfg_wdata <= w_data_wl;
                            if (cfg_off[5:0] == 6'd1 && first_be[0])
                                cmd_mem_en <= wr_data[1];
                            if (cfg_off[5:0] == 6'd4) begin
                                if (first_be[1]) bar0_base[3:0]   <= wr_data[15:12];
                                if (first_be[2]) bar0_base[11:4]  <= wr_data[23:16];
                                if (first_be[3]) bar0_base[19:12] <= wr_data[31:24];
                            end
                            if (cfg_off[5:0] == 6'd20 && first_be[2])
                                msi_en <= wr_data[16];
                            if (cfg_off[5:0] == 6'd21) begin
                                if (first_be[0]) msg_addr_lo[7:0]   <= {wr_data[7:2], 2'b00};
                                if (first_be[1]) msg_addr_lo[15:8]  <= wr_data[15:8];
                                if (first_be[2]) msg_addr_lo[23:16] <= wr_data[23:16];
                                if (first_be[3]) msg_addr_lo[31:24] <= wr_data[31:24];
                            end
                            if (cfg_off[5:0] == 6'd22) begin
                                if (first_be[0]) msg_data[7:0]  <= wr_data[7:0];
                                if (first_be[1]) msg_data[15:8] <= wr_data[15:8];
                            end
                        end
                    end else if (is_memrd) begin
                        stat_memrd <= stat_memrd + 16'd1;
                        cpl_hdr_q  <= {mem_la, req_tag, req_id_lo, req_id_hi,
                                       mem_bc, 8'h00, completer_id[7:0], completer_id[15:8],
                                       8'h01, cpl_b2, cpl_b1, 8'h4A};
                        cpl_ndw_q  <= 3'd1;
                        bar0_addr  <= mem_addr[11:2];
                        bar0_in_rng_q <= (mem_addr[11:6] == 6'd0);
                        fetch_bar  <= 1'b1;
                        fetch_pend <= 1'b1;
                    end else if (is_memwr && bar_hit && mem_req_ok &&
                                 (mem_addr[11:6] == 6'd0)) begin
                        // BAR0 演示寄存器仅 64B (word0..15); 0x40..0xFFC 写丢弃,
                        // 防止 addr[3:0] 回绕别名与越界 doorbell 误触发 MSI
                        stat_memwr <= stat_memwr + 16'd1;
                        bar0_we    <= 1'b1;
                        bar0_addr  <= mem_addr[11:2];
                        bar0_wdata <= wr_data;
                        bar0_wbe   <= first_be;
                    end
                end

                // ---- [Stage 3..4] 同步 RAM 读数据 -> 装配 CplD (E50: Little-Endian 线序) ----
                if (fetch_pend && !fetch_d2) begin
                    fetch_d2 <= 1'b1;
                end else if (fetch_d2) begin
                    cpl_data_q <= {96'd0, fetch_data};
                    cfg_pend   <= 1'b1;
                    fetch_pend <= 1'b0;
                    fetch_d2   <= 1'b0;
                end

                // ---- MSI pending 计数 (B4): 入账/成功装载出账/禁能清空 ----
                if (!msi_en) begin
                    msi_pend_cnt <= 4'd0;
                end else begin
                    case ({msi_enq, msi_emit})
                        2'b10: if (msi_pend_cnt != 4'hF)
                                   msi_pend_cnt <= msi_pend_cnt + 4'd1;
                        2'b01: msi_pend_cnt <= msi_pend_cnt - 4'd1;
                        default: ;   // 00 保持; 11 同拍入账并直接装载, 净变化 0
                    endcase
                end

                // ---- 发送仲裁: Cpl/CplD 优先, MSI 次之; 输出寄存器保持到 ld_vld && ld_rdy ----
                if (ld_slot_free) begin
                    if (cfg_pend) begin
                        ld_hdr   <= cpl_hdr_q;
                        ld_data  <= cpl_data_q;
                        ld_ndw   <= cpl_ndw_q;
                        ld_type  <= 2'd0;
                        ld_vld   <= 1'b1;
                        cfg_pend <= 1'b0;
                        if (cpl_ndw_q != 3'd0) stat_cpld <= stat_cpld + 16'd1;
                    end else if (msi_emit) begin
                        ld_hdr   <= msi_hdr_w;
                        ld_data  <= msi_data_w;
                        ld_ndw   <= 3'd1;
                        ld_type  <= 2'd1;
                        ld_vld   <= 1'b1;
                        stat_msi <= stat_msi + 16'd1;
                    end
                end
            end
        end
    end

endmodule
