# design_g1 — PCIe Gen1 x1 软核 Endpoint（v1.1 开发中）

vibecoding 设计的 **Gen1 (2.5 GT/s) x1** PCIe Endpoint 软核，16-bit PIPE @125MHz，目标器件
XC7A35T-FGG484。v1.0 已归档并可上板枚举；本目录是 **v1.1** 的开发工作区。

> 注：本文件是 `design_g1` 工作区 README 的发布副本说明；本仓库仅包含 `src/` 与 switch 相关回归
> （`dl_test`、`dl_rx_test`、`dl_tx_test`、`ep_tl_test`、`dl_fc_test`、`np_tx_test`），
> 未包含 `constraints/`、`proj/`、`docs/`、`gt_top/`、`pipe_top/`。

> 为什么单独开 `design_g1`：`archive/pcie_ep_gen1_v1.0` 是只读归档，
> 且它的工程脚本按 `design/src` 布局写死。这里保持 `src/` 布局，便于与
> `design_g2` 对照移植勘误。

## 1. 当前状态（v1.1-L）

| 能力 | 状态 |
|---|---|
| 2.5GT/s x1 训练 / 枚举 / BAR0 / MSI | ✅ 继承 v1.0；2026-12-17 离线复查把 MSI 统一为 32-bit 能力布局（见下） |
| **NP 发送（MemRd / CfgRd）** | ✅ 新增（Gen2 E64 回移） |
| Data 信用按 `ceil(ndw/4)` 记账 | ✅ 新增（E48 / E68） |
| Cpl 不计入接收信用归还 | ✅ 新增（E64） |
| 协议加固（离线复查） | ✅ `dl_rx` 帧长/Length 精确一致（≤4DW、4DW 头 ≤3DW，否则 NAK）；3DW+Length=1DW 校验；`tl_bar0` 4-bit 字节写使能；`dl_tx` 信用门控；第二轮：`dl_tx` Data 信用按载荷 DW（4DW 无载荷头不扣信用）、配置仅接受 `devfn==0` 且 CompleterID=自身 BDF、4DW IO 回 UR、BAR0 ≥64B 读 0/写丢弃且 doorbell 精确 `0x3C` |
| 第三轮离线修复（2026-12-19） | ✅ A1/A2 UR MemRd BC/LA（仅 1DW 按 FirstBE；4DW 头同规则；Length>1DW 固定 BC=4/LA=0）；B1 全 16 种 FirstBE（含非连续与 `0000`；`0000` MemRd 返回 BAR0 数据、`0000` MemWr 只触发 `bar0_we` 且 `wbe=0000` 不改字节）；B2/B3 `REPLAY_TO=512`（1024 ST，Table 3-4 窗口 711..1422 ST）及末符号计时/重放重启/Recovery 冻结/ACK 重启；B4 MSI pending 4-bit 饱和计数（上限 15，连续门铃/净 0/禁能清零/同拍不发旧 MSI/组合头数据）；B5 `dl_rx` 2 槽判决队列（保序/累计，满溢保留旧队列丢新判决，重发可恢复）；`dl_fc` 仅注释修正（无限信用与 §2.6.1 一致） |
| 32-bit MSI（离线复查） | ✅ `0x50` MsgCtrl bit23 固定 0、`0x54` MsgAddrLo、`0x58` MsgData、`0x5C` RO 0；仅发 3DW posted MemWr；MSI 禁用同拍不发旧中断、`!msi_en` 清 pending；连续门铃按 `msi_pend_cnt[3:0]` 饱和累计（上限 15） |
| 仿真回归 | ✅ `dl_test`/`pipe_top`/`gt_top`/`np_tx_test`/`dl_tx_test`/`dl_fc_test`/`dl_rx_test`/`ep_tl_test` 全 PASS（最新 2026-12-19 快照：dl_tx T8–T11、dl_rx T8–T11/B5、ep_tl T4/T5b–d/T7/T8；switch 侧 `tl_test` T24/T25a–f、`switch_test` 三模式、`fabric_test`/`cfg_type1_test` 均 PASS） |
| 上板 | ⏳ 待做（本轮未做任何板级操作） |
| DMA / 4KB 环回（路线 F） | ⏳ 待做 |

详细改动与证据见 `design_switch/docs/03_verification_and_board.md`（原 `design_g1/docs/` 未随本仓库发布）。

## 2. 目录

```
design_g1/
├─ src/
│  ├─ common/    pcie_ep_params.vh, pcie_scr_func.vh
│  ├─ dl/        dl_fc / dl_rx / dl_tx / dl_top (+ dl_crc.vh)
│  ├─ mac/       ltssm / frame_enc / frame_dec / ts_gen / ts_chk / pcie_ep_mac
│  ├─ tl/        tl_cfg (Type0 配置) / tl_bar0
│  ├─ phy/       gt_glue / pipe_clock / pipe_wrapper
│  └─ top/       pcie_ep_top
└─ sim/
   ├─ dl_test/     DLL 全栈（EP vs 行为 RC stub）
   ├─ dl_rx_test/  DLL 接收协议单测（帧长/Length/4DW-NAK/LCRC，离线新增）
   ├─ ep_tl_test/  EP TL 协议/MSI/字节写单测（离线新增）
   ├─ dl_tx_test/  重放/超时/NAK/信用门控单测
   ├─ dl_fc_test/  流控信用/UpdateFC 单测
   └─ np_tx_test/  dl_tx NP 发送单元测试（新增）
```

## 3. 跑仿真

```powershell
$env:XILINX_VIVADO='C:\Xilinx\Vivado\2019.1'
# 注意：Vivado 2019.1 的 bin 里没有 tclsh，用 vivado -mode batch 跑 run.tcl
vivado -mode batch -source design_g1/sim/dl_test/tcl/run.tcl
vivado -mode batch -source design_g1/sim/dl_rx_test/tcl/run.tcl
vivado -mode batch -source design_g1/sim/ep_tl_test/tcl/run.tcl
vivado -mode batch -source design_g1/sim/np_tx_test/tcl/run.tcl
vivado -mode batch -source design_g1/sim/dl_tx_test/tcl/run.tcl
vivado -mode batch -source design_g1/sim/dl_fc_test/tcl/run.tcl
# gt_top / pipe_top 回归未随本仓库发布
```

> `run.bat` 依赖系统 `tclsh`；没有时直接用上面的 `vivado -mode batch` 方式。

## 4. 综合 / 实现

```powershell
# design_g1/proj 未随本仓库发布；综合/实现请使用交换机工程的脚本（见仓库根 README）
$env:SW_TOP='switch_top'; $env:PCIE_WORK="$PWD\design_switch\proj\work_demo"
.\design_switch\proj\run.bat impl
```

`design_g1` 独立工程脚本（含 `nodbg` 裁剪选项）未随本仓库发布；交换机工程的综合/实现会复用 `design_g1/src/`。

## 5. 使用边界

- 最大载荷 **4DW（16B）**：`dl_rx` 捕获 64B、`rx_tlp_dw` 为 128bit、重传槽 36B。
  主机若按 MPS=128B 发起大块写入会越界，**只用 4B/8B/16B MMIO 或 ≤16B 事务**。
  `DevCap` 仍按 MPS=128B 上报（未修改）；DLL 层对 >4DW 载荷或 Length/帧长不匹配的 TLP 直接 NAK，
  不再静默截断。4DW 头的第 4 头 DW 占数据区低 DW，因此 4DW 头 TLP 载荷上限为 3DW。
- 4DW（64-bit）地址不支持：MemRd → UR，MemWr → 丢弃；配置请求必须 3DW + Length=1DW；
  Mem 请求必须 3DW + Length=1DW，FirstBE 接受全 16 种（含非连续 `0101/1010/1001/1011/1101` 与 `0000`）：
  `0000` MemRd 返回 BAR0 数据（BC 按 `calc_bc_1dw` 默认值 1、LA 低位 0），`0000` MemWr 触发
  `bar0_we=1` 但 `bar0_wbe=0000` 不改写字节；长度/4DW 不符仍回 UR 或丢弃。
  UR MemRd 仅 1DW 请求按 FirstBE 填 BC/LA（3DW 与 4DW 头一致），Length>1DW 及其他 UR 固定 BC=4/LA=0。
- MSI 仅 32-bit 能力布局：`0x50` MsgCtrl（bit23=0，Enable=bit16）、`0x54` MsgAddrLo、
  `0x58` MsgData[15:0]、`0x5C` 保留 RO 0；不支持 64-bit MSI / MSI-X；只发 3DW posted MemWr。
  BAR0 word15（offset `0x3C`）doorbell 只认全字写（WBE=`4'hF`）且地址精确为 `10'h00F`，部分字节写不触发。
- MSI pending 使用 4-bit 饱和计数（上限 15，保留兼容 wire `msi_pend`）：连续门铃在背压下可累计，
  同一拍入账/出账净 0；禁能同拍不发旧 MSI，`!msi_en` 清零；计数已为 15 时新增门铃被丢弃（饱和边界）。
- 重放 `REPLAY_TO` 默认 512 拍 @125MHz = 1024 ST（落在 Spec 2.0 Table 3-4 MPS=128B x1 窗口 711..1422 ST 内）；
  从 TLP 末符号启动计时，重放首帧末符号重置重启，Recovery 冻结保持，ACK 重启；重传缓冲仍为 4×36B。
- `dl_rx` 判决队列为 2 槽（`arm_*`+`arm2_*`）：保持 ACK/NAK 顺序与累计语义；两槽满且无弹出为溢出边界，
  保留旧队列、丢弃新判决（TLP 仍已交付 TL，重发不重复交付、仅补发 ACK，不保证零丢失）。
- 仅文档化的使用边界：`dl_tx unack_cnt<2`；`frame_dec` 对帧内 SKP 的鲁棒性处理；`dl_fc` 无限信用实现与
  Spec 2.0 §2.6.1 一致（仅修正注释）；`Command` 写掩码 `0x0546`（EP 无 I/O BAR，bit0 RO 0）与 Type1 `0x0547` 有意不同。
- Type0 配置只应答目标 `devfn==0`（dev!=0/fn=0 或 fn!=0 均回 UR，CompleterID 为自身 BDF）；
  3DW/4DW IO（`0x02/0x42/0x22/0x62`）与 Type1 Cfg 回 UR；`Command` 写掩码 `0x0546`（无 I/O BAR，bit0 RO 0）。
- BAR0 窗口声明 4KB 但演示寄存器仅 64B：offset `0x40..0xFFC` 读 0/写丢弃，不镜像回绕，
  不会误触发 doorbell/MSI。
- 仅 **1 lane / 2.5GT/s**，不支持 5GT/s、ASPM、SR-IOV、热插拔。
- 配置空间为演示用 Type0 + PM + MSI + PCIe Cap，未做完整协议一致性测试。
- Cpl ByteCount：Memory Read Completion 按 FirstBE 计算 1DW 字节数；其他 Completion（含无数据
  CfgWr Cpl/UR）按 Spec 2.0 p.81 固定填 4，无数据 Cpl 的 Length=0 正确。
- Message 仅支持 Type[4:0]=`10000`（Msg/MsgD），其他 Type 未实现/未验证。
- 未做长时间压力/掉链自恢复（v1.0 只做过开机枚举）；2026-12-17 两轮与 2026-12-19 第三轮离线复查
  均未做任何板级操作。v1.1-L RTL（含第三轮最终快照）已随 `design_switch` 两个镜像离线重跑综合/实现
  （见 `design_switch/docs/03_verification_and_board.md` §3/§8.9.10），`design_g1` 独立工程尚未重跑。
