//-----------------------------------------------------------------------------
// pcie_ep_params.vh -- PCIe EP 软核全局常量（Verilog-2001 宏）
//
// 仅包含常量定义，不含任何逻辑。所有取值出处：
//   - K 码 / 有序集标识 : PCI Express Base Spec 2.0  Table 4-1, 4.2.4.1, 4.2.4.4
//   - LTSSM 状态编码    : UG477 Table 2-11 (pl_ltssm_state)，与 Spec Figure 4-11 对应
//-----------------------------------------------------------------------------
`ifndef PCIE_EP_PARAMS_VH
`define PCIE_EP_PARAMS_VH

// ---------------------------------------------------------------------------
// 特殊符号 K 码 (Spec 2.0 Table 4-1)
// ---------------------------------------------------------------------------
`define PCIE_COM         8'hBC   // K28.5  COM   帧同步/有序集起始
`define PCIE_STP         8'hFB   // K27.7  STP   TLP 起始
`define PCIE_SDP         8'h5C   // K28.2  SDP   DLLP 起始
`define PCIE_END         8'hFD   // K29.7  END   TLP/DLLP 结束
`define PCIE_EDB         8'hFE   // K30.7  EDB   被废弃 TLP 结束
`define PCIE_PAD         8'hF7   // K23.7  PAD   TS 中 Link/Lane 号的 "未定" 值
`define PCIE_SKP         8'h1C   // K28.0  SKP   时钟容差补偿
`define PCIE_FTS         8'h3C   // K28.1  FTS
`define PCIE_IDL         8'h7C   // K28.3  IDL   仅用于 EIOS
`define PCIE_EIE         8'hFC   // K28.7  EIE   2.5GT/s 不用

// ---------------------------------------------------------------------------
// 有序集标识 (Spec 2.0 4.2.4.1 / 4.2.4.4)
// ---------------------------------------------------------------------------
`define PCIE_TS1_ID      8'h4A   // D10.2  TS1 标识 (符号 6-15)
`define PCIE_TS1_ID_INV  8'hB5   // D21.5  极性反转时 TS1 标识的解码结果
`define PCIE_TS2_ID      8'h45   // D5.2   TS2 标识 (符号 6-15)
`define PCIE_TS2_ID_INV  8'hBA   // D26.5  极性反转时 TS2 标识的解码结果

// 有序集长度
`define PCIE_TS_LEN       16     // TS1/TS2 : 16 符号
`define PCIE_EIOS_LEN      4     // EIOS    : COM IDL IDL IDL
`define PCIE_SKP_TX_LEN    4     // 发送 SKP 有序集 : COM SKP SKP SKP

// ---------------------------------------------------------------------------
// TS 字段 (Spec 2.0 Table 4-2 / 4-3)
// ---------------------------------------------------------------------------
// 符号 5 : Training Control 位
`define TC_HOT_RESET     0
`define TC_DISABLE_LINK  1
`define TC_LOOPBACK      2
`define TC_DIS_SCRAMBLE  3
`define TC_COMPLIANCE_RX 4      // 仅 TS1
// 符号 4 : Data Rate Identifier 位
`define DRI_GEN1         1      // 支持 2.5 GT/s
`define DRI_GEN2         2      // 支持 5.0 GT/s
`define DRI_AUTO         6      // Autonomous change / upconfigure / de-emphasis
`define DRI_SPEED_CHANGE 7      // speed_change 请求

// 训练控制位图 (符号 5) 的字段排列: {compliance_rx, dis_scramble, loopback, disable_link, hot_reset}
`define TCW_HOT_RESET     0
`define TCW_DISABLE_LINK  1
`define TCW_LOOPBACK      2
`define TCW_DIS_SCRAMBLE  3
`define TCW_COMPLIANCE_RX 4

// ---------------------------------------------------------------------------
// LTSSM 状态编码 (UG477 Table 2-11)
// ---------------------------------------------------------------------------
`define LT_DETECT_QUIET      6'h00
`define LT_DETECT_ACTIVE     6'h02
`define LT_POLLING_ACTIVE    6'h04
`define LT_POLLING_CONFIG    6'h05
`define LT_POLLING_COMPLIANCE 6'h08
`define LT_CFG_LW_START      6'h0B
`define LT_CFG_LW_ACCEPT     6'h0D
`define LT_CFG_LN_WAIT       6'h0F
`define LT_CFG_LN_ACCEPT     6'h10
`define LT_CFG_COMPLETE      6'h11
`define LT_CFG_IDLE          6'h15
`define LT_L0                6'h16
`define LT_RECOVERY_LOCK     6'h1C
`define LT_RECOVERY_CFG      6'h1D
`define LT_RECOVERY_IDLE     6'h20
`define LT_HOT_RESET         6'h21
`define LT_DISABLED          6'h22

// ---------------------------------------------------------------------------
// PIPE powerdown 编码
// ---------------------------------------------------------------------------
`define PD_P0           2'b00
`define PD_P1           2'b10

// PIPE rxstatus 编码 (Xilinx 核心约定, UG477 Table H-5)
`define RS_OK           3'b000
`define RS_SKP_ADDED    3'b001
`define RS_SKP_REMOVED  3'b010
`define RS_RX_DETECTED  3'b011
`define RS_8B10B_ERR    3'b100
`define RS_BUF_OVF      3'b101
`define RS_BUF_UNF      3'b110
`define RS_DISP_ERR     3'b111

// ---------------------------------------------------------------------------
// 超时 (Spec 2.0 4.2.6)，单位：pipe_clk 周期 @125MHz (8ns)
// ---------------------------------------------------------------------------
`define T_12MS        24'd1_500_000
`define T_24MS        24'd3_000_000
`define T_48MS        24'd6_000_000
`define T_2MS         24'd250_000
`define T_128US       24'd16_000

// 训练计数门限 (Spec 2.0 4.2.6)
`define N_TS1_POLLING_MIN   1024  // Polling.Active: 至少发送 1024 个 TS1
`define N_TS_RX_MATCH          8  // "连续 8 个 TS1/TS2"
`define N_TS_TX_AFTER_RX      16  // "收到第一个后至少再发 16 个"
`define N_IDLE_SYM             8  // "连续 8 个符号时间的 Idle"
`define N_IDLE_TX_AFTER_RX    16  // Idle: 收到后至少再发 16 个
`define N_TS_DISABLE_TX_MIN    16  // Disabled: 发 16~32 个 TS1(Disable Link)

// 发送 SKP 有序集调度门限 (符号数)。Spec 4.2.7: 间隔 1180~1538 符号时间。
// 取 1350：门限触发时若 TLP(MPS=128B, 链路上 148 符号) 正在进行则顺延，
// 1350+148=1498 <= 1538，仍满足上限。
`define SKP_SCHED_SYMS      1350

`endif // PCIE_EP_PARAMS_VH
