`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// switch_cfg_type1.v -- PCIe 交换机端口 Type1 配置空间 (64 x 32bit, 0x000..0x0FF)
//
// 设计要点:
//   * 只实现 0x00..0xFF (DW 0..63)；DW >= 64 一律读 0 (同 EP tl_cfg E51)。
//   * 严格写白名单 (未列出的字节只读), 防止主机用 FFFFFFFF 探测把窗口/Command
//     写坏; 与 tl_cfg 的 E49 处理同思路。
//   * 路由字段 (sec/sub/窗口基址) 以寄存器输出, 主机改写后立即生效。
//     Primary 由上层实时给出 (只读)。
//   * E54: Secondary/Subordinate 复位值 = 0 (标准 PCI-to-PCI 桥复位态),
//     **必须由主机/固件通过 0x18 写入分配**。旧版 E53 在复位时预填
//     Sec=Primary+1 / Sub=Primary+3, 真实主机把上行端口放在 bus1 时
//     预填成 2..4, 与 PCH 既有根端口总线 2/3 重叠; Linux
//     pci_scan_bridge_extend() 会把它当成"固件已配置", 复用别的根端口的
//     bus2 且不建立 dev->subordinate, 导致主机枚举时挂死。
//     复位为 0 后主机会把整棵桥树当作未配置并动态分配互不冲突的总线号。
//   * E55 (2026-12-15, 修复冷启动 POST 挂死隐患):
//     1) PMCSR 写逻辑修正: bit1 不再恒 1, bit3 No_Soft_Reset 保持 1,
//        PowerState 取 wdata[1:0] (与 tl_cfg.v 一致)。旧实现在主机写
//        D0(0) 后读回 D3hot(2), BIOS 轮询 PowerState 可能卡死。
//     2) 所有可写字段改为带 rst_n 复位的独立寄存器; 旧实现 cfg[] 仅 initial
//        初始化, PERST/热重启后保留上次会话写入的总线号/Command/窗口。
//     3) 0x20 MemBase/Limit 复位改为禁用态 0x0000FFF0 (base 0xFFF0 > limit 0),
//        旧实现复位即启用 0xDFB00000-0xDFBFFFFF 1MB 窗口, 非标准。
//     4) 0x1C IO Base/Limit 与 0x24 PrefBase/Limit 按标准白名单可写,
//        保留位 (低 4 bit) 读 0; Command 的 IO Enable (bit0) 在桥上是 RW,
//        写掩码 0x0547 (旧版 0x0546 读回与主机写入不一致)。
//        0x7C LinkCap2 修正为 0x0000_0002 (bit1 = 2.5GT/s 支持; bit0 为保留)。
//     5) 0xE0/0xE4 窗口按 4KB 粒度掩码 (低 12 bit 恒 0), 避免读回非对齐基址。
//   * 厂商窗口寄存器 (M1 路由用):
//       0xE0 / 0xE4 (DW 56/57): WIN0 / WIN1，复位 0xDFB00000 / 0xDFB01000。
//       0xE8 (DW 58) bit0 RO: 两窗口基址相同。上行端口仅在唯一命中时转发。
//       偏移均为字节地址，4KB 窗口按 base[31:12] 比较。
//
// 字节序: 配置空间按 little-endian dword 读出, byte(4i)=dword[7:0]。
// 寄存器顺序按 PCIe 规范: 0x58 DevCtl(低16)/DevSta(高16); 0x60 LinkCtl(低16)/
// LinkSta(高16) (Control 在低地址, Status 在高地址)。
//-----------------------------------------------------------------------------
module switch_cfg_type1 #(
    parameter [15:0] VENDOR_ID    = 16'h10EE,
    parameter [15:0] DEVICE_ID    = 16'h8011,
    parameter [7:0]  REV_ID       = 8'h01,
    parameter [2:0]  DEV_NUM      = 3'd0,
    parameter [3:0]  PORT_TYPE    = 4'h5,          // 5=upstream, 6=downstream
    parameter [11:0] MEM_BASE_MB  = 12'hFFF,       // 1MB 粒度; 复位 base>limit = 禁用
    parameter [11:0] MEM_LIMIT_MB = 12'h000,
    parameter [31:0] WIN0_DEF     = 32'hDFB0_0000,
    parameter [31:0] WIN1_DEF     = 32'hDFB0_1000
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [7:0]  pri_bus,        // Primary Bus (只读, 实时)

    // 本地配置访问 (DW 索引, 0..1023; 只有 0..63 有效)
    input  wire        acc_vld,        // 单拍
    input  wire        acc_wr,
    input  wire [9:0]  acc_off,
    input  wire [31:0] acc_wdata,
    input  wire [3:0]  acc_be,
    output reg  [31:0] acc_rdata,      // acc_off 之后第 1 拍有效

    // 路由输出
    output wire [7:0]  o_pri,
    output wire [7:0]  o_sec,
    output wire [7:0]  o_sub,
    output wire [11:0] o_mb,
    output wire [11:0] o_ml,
    output wire [31:0] o_w0,
    output wire [31:0] o_w1
);
    localparam [31:0] PCIE_CAP = {8'h00, PORT_TYPE, 4'h2, 8'h00, 8'h10};
    localparam [31:0] MEM_RST  = {MEM_LIMIT_MB, 4'h0, MEM_BASE_MB, 4'h0};

    wire in_rng = (acc_off[9:6] == 4'd0);

    // ---- 可写字段 (全部带 rst_n 复位, E55) ----
    reg [15:0] cmd_q;      // 0x04 Command (Status=0x0010 只读)
    reg [7:0]  cl_q;       // 0x0C CacheLineSize
    reg [7:0]  sec_q;      // 0x18 Secondary Bus
    reg [7:0]  sub_q;      // 0x1A Subordinate Bus
    reg [15:0] iob_q;      // 0x1C I/O Base/Limit (低 16 位; secondary status 只读 0)
    reg [31:0] mem_q;      // 0x20 MemBase/MemLimit
    reg [31:0] pref_q;     // 0x24 PrefBase/Limit (32-bit, 禁用态 0x0000FFF0)
    reg [7:0]  intl_q;     // 0x3C Interrupt Line
    reg [1:0]  pwr_q;      // 0x44 PMCSR PowerState (No_Soft_Reset=1)
    reg [15:0] devctl_q;   // 0x58 DevCtl (DevSta=0 只读)
    reg [15:0] linkctl_q;  // 0x60 LinkCtl (LinkSta=0x0011 只读)
    reg [31:0] win0_q;     // 0xE0 WIN0 base[31:12]
    reg [31:0] win1_q;     // 0xE4 WIN1 base[31:12]

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cmd_q     <= 16'h0000;
            cl_q      <= 8'h00;
            sec_q     <= 8'h00;
            sub_q     <= 8'h00;
            iob_q     <= 16'h00F0;
            mem_q     <= MEM_RST;
            pref_q    <= 32'h0000_FFF0;
            intl_q    <= 8'h00;
            pwr_q     <= 2'b00;
            devctl_q  <= 16'h2810;
            linkctl_q <= 16'h0000;
            win0_q    <= WIN0_DEF & 32'hFFFF_F000;
            win1_q    <= WIN1_DEF & 32'hFFFF_F000;
        end else if (acc_vld && acc_wr && in_rng) begin
            case (acc_off[5:0])
                6'd1: begin                        // 0x04 Command[15:0] (Type1: IO/Mem/BM/SERR/INTx)
                    if (acc_be[0]) cmd_q[7:0]  <= acc_wdata[7:0]  & 8'h47;
                    if (acc_be[1]) cmd_q[15:8] <= acc_wdata[15:8] & 8'h05;
                end
                6'd3: begin                        // 0x0C CacheLineSize
                    if (acc_be[0]) cl_q <= acc_wdata[7:0];
                end
                6'd6: begin                        // 0x18 Secondary/Subordinate
                    if (acc_be[1]) sec_q <= acc_wdata[15:8];
                    if (acc_be[2]) sub_q <= acc_wdata[23:16];
                end
                6'd7: begin                        // 0x1C IO Base/Limit low16 (F0F0)
                    if (acc_be[0]) iob_q[7:0]  <= acc_wdata[7:0]  & 8'hF0;
                    if (acc_be[1]) iob_q[15:8] <= acc_wdata[15:8] & 8'hF0;
                end
                6'd8: begin                        // 0x20 MemBase/MemLimit (1MB)
                    if (acc_be[0]) mem_q[7:0]   <= {acc_wdata[7:4],   4'h0};
                    if (acc_be[1]) mem_q[15:8]  <= acc_wdata[15:8];
                    if (acc_be[2]) mem_q[23:16] <= {acc_wdata[23:20], 4'h0};
                    if (acc_be[3]) mem_q[31:24] <= acc_wdata[31:24];
                end
                6'd9: begin                        // 0x24 PrefBase/Limit (32-bit, 4'h0)
                    if (acc_be[0]) pref_q[7:0]   <= {acc_wdata[7:4],   4'h0};
                    if (acc_be[1]) pref_q[15:8]  <= acc_wdata[15:8];
                    if (acc_be[2]) pref_q[23:16] <= {acc_wdata[23:20], 4'h0};
                    if (acc_be[3]) pref_q[31:24] <= acc_wdata[31:24];
                end
                6'd15: begin                       // 0x3C Interrupt Line
                    if (acc_be[0]) intl_q <= acc_wdata[7:0];
                end
                6'd17: begin                       // 0x44 PMCSR
                    if (acc_be[0]) pwr_q <= acc_wdata[1:0];
                end
                6'd22: begin                       // 0x58 DevCtl[15:0]
                    if (acc_be[0]) devctl_q[7:0]  <= acc_wdata[7:0];
                    if (acc_be[1]) devctl_q[15:8] <= acc_wdata[15:8] & 8'h7C;
                end
                6'd24: begin                       // 0x60 LinkCtl[15:0]
                    if (acc_be[0]) linkctl_q[7:0]  <= acc_wdata[7:0] & 8'hC8;
                end
                6'd56: begin                       // 0xE0 WIN0 (4KB 粒度)
                    if (acc_be[0]) win0_q[7:0]   <= 8'h00;
                    if (acc_be[1]) win0_q[15:8]  <= acc_wdata[15:8] & 8'hF0;
                    if (acc_be[2]) win0_q[23:16] <= acc_wdata[23:16];
                    if (acc_be[3]) win0_q[31:24] <= acc_wdata[31:24];
                end
                6'd57: begin                       // 0xE4 WIN1
                    if (acc_be[0]) win1_q[7:0]   <= 8'h00;
                    if (acc_be[1]) win1_q[15:8]  <= acc_wdata[15:8] & 8'hF0;
                    if (acc_be[2]) win1_q[23:16] <= acc_wdata[23:16];
                    if (acc_be[3]) win1_q[31:24] <= acc_wdata[31:24];
                end
                default: ;
            endcase
        end
    end

    // ---- 读 (组合译码 + 同步寄存 1 拍; 未实现偏移读 0) ----
    reg [31:0] rdata;
    always @(*) begin
        rdata = 32'd0;
        if (in_rng) begin
            case (acc_off[5:0])
                6'd0:  rdata = {DEVICE_ID, VENDOR_ID};                  // 0x00 VID/DID
                6'd1:  rdata = {16'h0010, cmd_q};                       // 0x04 Status|Command
                6'd2:  rdata = {8'h06, 8'h04, 8'h00, REV_ID};           // 0x08 Class|Rev (桥)
                6'd3:  rdata = {8'h00, 8'h01, 8'h00, cl_q};             // 0x0C CacheLine|HdrType
                6'd6:  rdata = {8'h00, sub_q, sec_q, pri_bus};          // 0x18 Pri(RO)|Sec|Sub
                6'd7:  rdata = {16'h0000, iob_q};                       // 0x1C IO Base/Limit | SecSta=0
                6'd8:  rdata = mem_q;                                   // 0x20 MemBase|MemLimit
                6'd9:  rdata = pref_q;                                  // 0x24 PrefBase|PrefLimit (32-bit)
                6'd13: rdata = 32'h0000_0040;                           // 0x34 CapPtr -> 0x40
                6'd15: rdata = {24'h000001, intl_q};                    // 0x3C IntPin=INTA|IntLine
                6'd16: rdata = 32'h0003_5001;                           // 0x40 PM cap, Next=0x50
                6'd17: rdata = {24'd0, 4'h0, 1'b1, 1'b0, pwr_q};        // 0x44 PMCSR (NSR=1)
                6'd20: rdata = PCIE_CAP;                                // 0x50 PCIe cap: Type/CapVer
                6'd21: rdata = 32'h0000_8000;                           // 0x54 DevCap (MPS=128B)
                6'd22: rdata = {16'h0000, devctl_q};                    // 0x58 DevCtl|DevSta=0
                6'd23: rdata = 32'h0000_0011;                           // 0x5C LinkCap x1 2.5GT/s
                6'd24: rdata = {16'h0011, linkctl_q};                   // 0x60 LinkCtl|LinkSta=0x0011
                6'd31: rdata = 32'h0000_0002;                           // 0x7C LinkCap2 (2.5GT/s = bit1)
                6'd32: rdata = 32'h0000_0001;                           // 0x80 LinkCtl2 (Target=2.5GT/s)
                6'd56: rdata = win0_q;                                  // 0xE0 WIN0
                6'd57: rdata = win1_q;                                  // 0xE4 WIN1
                6'd58: rdata = {31'd0, (win0_q == win1_q)};             // 0xE8 RO bit0: 窗口重叠
                default: rdata = 32'd0;
            endcase
        end
    end

    always @(posedge clk) begin
        acc_rdata <= rdata;
    end

    assign o_pri = pri_bus;
    assign o_sec = sec_q;
    assign o_sub = sub_q;
    assign o_mb  = mem_q[15:4];
    assign o_ml  = mem_q[31:20];
    assign o_w0  = win0_q;
    assign o_w1  = win1_q;

endmodule
