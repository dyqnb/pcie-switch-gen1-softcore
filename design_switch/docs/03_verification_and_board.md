# 三端口交换机 M1 验证报告与使用边界

发布副本说明：本仓库为开发工作区 2026-12-29 最新 RTL 的净版副本；仅包含 switch 源码、switch 相关仿真、约束、构建脚本与设计文档。
原始构建产物、板级日志/ILA 数据、调试脚本及工作区其它目录未随本仓库发布；文中指向这些内容的路径仅作历史记录，本机绝对路径已脱敏为相对路径或通用 Vivado 路径。

版本：v1.9（2026-12-29，最新 RTL 相对 2026-12-19 快照的改动：上行桥仅接受 DevFn=0 的 Type 0 本地配置、指向 Primary 的 Type1 回 UR；
下行端口掉链时尚未与 DL 握手的 Cfg/MemRd 回 UR、posted 写丢弃；EP 主动 MemRd 本地回 UR；上行桥 0xE8 只读 bit0 指示窗口重叠；
Icarus Verilog 回归通过 TL T0–T31、配置空间、交换矩阵与 FAST_SIM=1 三模式；历史实现/位流不含本轮变更，E55 写挂起根因仍待查）
v1.8 为 2026-12-19（第三轮离线协议/RTL 修复 A1/A2、B1–B5 与低风险组合；全量仿真回归 PASS，
并按最终 RTL 快照离线重新综合/实现两个交付目标；全程无任何板级操作，最新结果见 §3 与 §8.9.10）；
v1.7 为 2026-12-18（**离线重新综合/实现**：把 12-17 两轮协议/RTL 修复首次纳入 `switch_top` 与
`switch_only_top`，刷新面积、时序、BRAM 与 bitstream 数字；全程未做任何板级操作）；
v1.6 为 2026-12-17（**第二轮离线** RTL 深度复查：`dl_tx` 4DW 无载荷头 TLP 的 Data 信用记账修正、
`tl_cfg` 配置目标 DevFn/CompleterID 校验与 4DW IO UR、BAR0 仅 64B 寄存器且越界不别名回绕/doorbell 精确定位、
死线清理与单测扩展；全程未做任何板级操作）；
v1.5 为 2026-12-17（第一轮**离线**协议符合性 / RTL / 仿真复查：dl_rx 帧长与 Length 一致性、tl 请求合法性、
信用释放与重放超时、fabric round-robin、32-bit MSI 能力布局统一，以及新增单测；全程未做任何板级操作）；
v1.4 为 2026-12-16（E54/E55 上板热测记录、配置写后主机硬挂取证、E55 重新实现数字；§8.9 为新增）；
v1.3 为 2026-12-15（E55：Type1 配置空间复位/PMCSR/写掩码修复与 17 项仿真回归）；
v1.2 为 2026-12-15（E54：Type1 桥 Sec/Sub 复位为 0、由主机写 0x18 动态分配）；
v1.1 为 2026-12-14（E53 修复 + 上板记录 §8）；v1.0 为 2026-12-13 的仿真+实现结论。
范围：`switch_core` / `switch_top`，3 个端口（1 上行 GT + 2 下行 PIPE）+ 2 个片内 Gen1 EP。
本文所有数字均来自本仓库内的仿真日志与 Vivado 报告，未做外推；未执行的项目在 §7 / §8.8 明确标注为未执行。
**§8.9.7 / §8.9.8 的离线复查当时没有重新综合/实现；2026-12-18 与 2026-12-19 分别离线重跑两个交付目标
（12-19 为纳入第三轮修复后的最终 RTL 快照），最新面积/时序/bitstream 见 §3.1–§3.4 与 §8.9.10
（仍无任何板级操作，结果只来自 Vivado 实现报告）。**

---

## 1. 交付物清单

| 类别 | 路径 |
|---|---|
| 端口 TL（路由 / UR / Type1→Type0 / 本地配置） | `rtl/port/switch_port_tl.v` |
| Type1 配置空间 + 4KB 窗口寄存器 | `rtl/tl/switch_cfg_type1.v` |
| 3×3 交换矩阵 | `rtl/fabric/switch_fabric.v` |
| 片内 Gen1 EP（MAC + Type0 + BAR0 + MSI doorbell） | `rtl/ep/ep_softcore.v` |
| 3 端口 + 2 EP 主体（PIPE 外露，`WITH_EP` 可选） | `rtl/top/switch_core.v` |
| 板级顶层：带 2 个 EP（demo 镜像） | `rtl/top/switch_top.v` |
| 板级顶层：只有交换机（switch_only 镜像） | `rtl/top/switch_only_top.v` |
| 约束 | `constraints/switch_a35t.xdc` |
| 综合/实现脚本 | `proj/make_proj.tcl`、`proj/run.bat` |
| JTAG 修复脚本（本机环境，可选） | `proj/jtag_fix.ps1` |
| TL 单元测试（T0–T31） | `sim/tl_test/`（`run.bat`，历史日志 `run_pre.log` 仅至 T25） |
| 全栈链路 + 端到端测试 | `sim/switch_test/`（`run.bat`，最新日志 `run_pre.log`） |
| DLL 接收协议/2 槽判决队列单元测试 | `../design_g1/sim/dl_rx_test/`（最新日志 `tmp/simulate.log`） |
| EP TL 协议/MSI/全 16 FirstBE 单元测试 | `../design_g1/sim/ep_tl_test/`（最新日志 `tmp/simulate.log`） |
| DL TX 重放/定时单元测试（T8–T11） | `../design_g1/sim/dl_tx_test/`（最新日志 `tmp/simulate.log`） |
| 流控信用单元测试 | `../design_g1/sim/dl_fc_test/`（最新日志 `tmp/simulate.log`） |
| NP 发送单元测试 | `../design_g1/sim/np_tx_test/`（最新日志 `tmp/simulate.log`） |
| 交换矩阵单元测试 | `sim/fabric_test/`（最新日志 `tmp/simulate.log`） |
| Type1 配置空间单元测试 | `sim/cfg_type1_test/`（最新日志 `tmp/simulate.log`） |

共享源（**2026-12-17 离线复查已修改，不再是“未修改”**）：
`../design_g1/src/mac/*`、`../design_g1/src/dl/*`、`../design_g1/src/tl/tl_cfg.v`、
`../design_g1/src/tl/tl_bar0.v`、`../design_g1/src/phy/*`（Gen1 v1.1-L）以及 `rtl/ep/ep_softcore.v`。
本次离线复查的修改点：`dl_rx.v`（帧长/Length 一致性、4DW 载荷上限）、`dl_tx.v`（信用门控/drain 记账、
`REPLAY_TO=4000`；该值在第三轮按 Spec Table 3-4 改为 `512` 拍 = 1024 ST，见 §2.6/§8.9.10）、`dl_fc.v`（信用元数据核对）、`tl_cfg.v`（32-bit MSI 布局、请求合法性、MSI 使能门控）、
`tl_bar0.v`/`pcie_ep_top.v`/`ep_softcore.v`（4-bit 字节写使能与 doorbell 全字门控）、
`switch_port_tl.v`（协议合法性、释放元数据、4DW 头第 4DW 转发、清理未用线 `b_ndw`）、`switch_fabric.v`（每输出 round-robin）。
第二轮离线复查又修改：`../design_g1/src/dl/dl_tx.v`（Data 信用按载荷 DW 计算，4DW 无载荷头不扣 Data 信用）、
`../design_g1/src/tl/tl_cfg.v`（配置目标 DevFn!=0 回 UR、CompleterID 用自身 BDF、4DW IO 回 UR、BAR0 ≥64B 读 0/写丢弃）、
`../design_g1/src/top/pcie_ep_top.v` 与 `rtl/ep/ep_softcore.v`（doorbell 用完整 10-bit 地址比较），
以及对应测试台 `tb_ep_tl.v`/`tb_np_tx.v`/`tb_dl_tx.v`/`tb_dl_test.v`/`rc_dll_stub.v`（注释同步）。
第三轮离线复查（2026-12-19）又修改：`../design_g1/src/tl/tl_cfg.v`（A1/A2 UR MemRd BC/LA、
B1 全 16 种 FirstBE 与 `0000` 语义、B4 MSI 4-bit 饱和 pending 计数）、`../design_g1/src/dl/dl_tx.v`
（B2/B3 `REPLAY_TO=512` 与末符号计时/重放重启/Recovery 冻结/ACK 重启）、`../design_g1/src/dl/dl_rx.v`
（B5 2 槽判决队列与溢出边界）、`../design_g1/src/dl/dl_fc.v`（仅注释修正，逻辑不变）、
`rtl/port/switch_port_tl.v`（A/B 通路 UR BC/LA、B 通路 `!link_up` 仅 Cfg/MemRd 回 UR 且 `b_local` 优先），
以及测试台 `tb_dl_tx.v`/`tb_dl_rx.v`/`tb_ep_tl.v`/`tb_switch_tl.v`。
`../design_g2/` 与 `design/` 未改动；`src/` 目录仍是 M0 面积校准快照，**不参与本工程构建**。
`../design_g2_old_skeleton/` 为旧的未纳入构建目录，本轮未改动。

---

## 2. 仿真证据

### 2.1 TL 级单元测试（`sim/tl_test`）

当前 Icarus Verilog 回归通过 T0–T31。T0、T18、T19、T26 和 RC 桩均使用 Type 0 访问上行桥自身，访问下行桥仍用 Type 1。

- T27 检查指向上行 Primary 的 Type 1 读写返回 UR，并回读确认 0x18 未变。
- T28 检查 EP 主动 MemRd 的本地 UR、Requester、Tag、BC 和 LA。
- T29 检查窗口重叠状态、读 UR、写丢弃和消除冲突。
- T30 在输出反压时混合 MemRd、MemWr、CfgWr，掉链一拍后恢复，检查各 Tag 和旧写。
- T31 在 tq 满、B 通路等待、矩阵有待发写时掉链，同时阻塞返回路径至 fq 满。检查 6 个 Tag 各返回一次 UR，恢复后仅新写可下发。

历史记录中，T0–T23（24 项）加第三轮 T24、T25a–f 全部 PASS（最新 `run_pre.log`：`SW_TL_RESULT: PASS`，
`RESULT: PASS`），覆盖：本地 Type1 配置读/写、Type1→Type0 改写、
窗口 0/1 命中、窗口外 UR、入站 FIFO 背压不丢包、tq/fq 双向交叉、Cpl 反向转发、统计计数，
以及 E55 配置空间回归：
- 复位默认值：`0x1C=0x00F0`、`0x20=0x0000FFF0`、`0x24=0x0000FFF0`、`0x44=0x00000008`、
  `0x58=0x00002810`、`0x60=0x00110000`、`0x7C=0x00000002`；
- PMCSR 写 D0/D1/D2/D3 读回 `0x8/0x9/0xA/0xB`（No_Soft_Reset 恒 1，写高位被忽略）；
- 写白名单/掩码：Command `0x0547`、DevCtl `0x7CFF`、LinkCtl `0x00C8`、IO/Pref 窗口、只读 Cap/LinkCap；
- 字节/字/双字配置写（含 `0x18` partial BE、`0x20`/`0xE0` 低位保留、`0xE0` 非对齐写被对齐）；
- `rst_n` 复位后 up 与 down0/down1 可写字段全部恢复默认（含再分配 0x18 后的 0x20/0x18 回读）；
- 下行 Secondary 总线上非 0 devfn 的配置请求返回 UR、不转发到 EP；devfn=0 仍正常改写 Type0 转发
  （防止 EP 对 dev1..31 也应答而产生 ghost 设备）；
- 离线复查新增 T17–T23：
  - T17/T18：TL 消费 FIFO 时 `rc_rel_*` 信用释放元数据（通道 P/NP/Cpl、Header/Data 计数），
    CplD 头字段/ByteCount/FirstBE 校验，CfgWr 无数据 Cpl（Length=0、BC=4）；
  - T19：背靠背 CfgWr `0x45` + CfgRd `0x05`（同拍连续 RX，不得丢包）；
  - T20：`ld_rdy=0` 持续背压，8 深入站 FIFO 装满后全部回放不丢，`ld_vld` 保持；
  - T21：非法 Length/4DW 请求（Cfg Length=2 → UR；4DW 配置/内存读 → UR；4DW MemWr → posted 丢弃）；
  - T22：下行端口链路侧收到非法 Cfg 请求 → 回本链路 UR（不误转矩阵）；
  - T23：Msg/MsgD（4DW 头）路由边界——up A 通路收到的 Msg/MsgD 丢弃（无 Cpl/不转发/不计 UR）；
    down0 A 通路收到的 MsgD（4DW 头 + 1DW 载荷）和 Msg（4DW 头无载荷）上行到 up，头/数据保持，
    `ndw` 分别带上第 4 头 DW+载荷（=2）与仅第 4 头 DW（=1），信用释放按 Posted(P) 归还
    （MsgD rel_hd=1、rel_ndw=1；Msg rel_hd=0、rel_ndw=0）。
  - 第三轮新增 T24 / T25a–f（2026-12-19，日志 `run_pre.log`）：
    - T24：A 通路 1DW MemRd UR 全 16 种 FirstBE（3DW/4DW 头），BC 按 FirstBE 计 1DW 字节数、
      LA=`{addr[6:2], calc_la_lo}`；Length=2 MemRd UR 固定 BC=4/LA=0；`stat_ur` 逐项 +1；
    - T25a–f：三端口可控 `link_up`。T25a down0 `link_up=0` 时本地 Type1 配置读仍返回 CplD
      （`8012_10EE`）且不计 UR；T25b Secondary 总线 Type1 Cfg 回 UR（BC=4/LA=0）；T25c 非本地
      devfn 回 UR；T25d down0 3DW MemRd 全 16 FirstBE 回 UR（BC/LA 按 FirstBE），Length=2 固定
      BC=4/LA=0；T25e `!link_up` 时 posted MemWr/Msg/Cpl/IO 全部丢弃，无上行/下行发送、无 UR 与
      转发统计变化；T25f 恢复 `link_up=1` 后 MemRd 正常转发（下行 NP）且 Cpl 回上行、无多余包。

> E54 新增 T0：复位后 up 0x18 读回 `0x0000_0000`；主机写 0x18 后 up 读回 `0x0003_0100`
> （pri0/sec1/sub3）、down0 `0x0002_0201`、down1 `0x0003_0301`；随后 T1–T10 全部断言不变。
> E53 断言保留：T3 d0 bus = 0x02，即 Type1→Type0 改写**保留 Bus 号**、只清 DevFn。

### 2.2 全栈测试（`sim/switch_test`）

拓扑：行为级 mini-RC（`rc_dll_stub`，`+SWITCH` 序列）
`<=PIPE=>` `switch_core` `<=PIPE=>` EP0/EP1（真实 Gen1 MAC+TL，无 GT）。

结果（历史 `run_msi_gate.log`；2026-12-19 最终快照已重跑为 `run_pre.log`，三模式 `RESULT: PASS`；`SW_TL_E2E: PASS`，最新见 §2.6）：

| 步骤 | 检查项 | 实测 |
|---|---|---|
| L1 | up / d0 / d1 / ep0 / ep1 五条链路进 L0 | 1309 个 pipe_clk 全部 L0 |
| L2 | `CfgRd1 bus2 dev0`（EP0，经 Type1→Type0 改写） | `8010_10EE` |
| L3 | `CfgRd1 bus3 dev0`（EP1） | `8011_10EE` |
| L4 | `CfgRd1 bus1 dev0`（down0 自身 Type1） | `8012_10EE` |
| L5 | `CfgRd1 bus1 dev1`（down1 自身 Type1） | `8013_10EE` |
| L6 | MemWr/MemRd EP0 @`0xDFB0_0000` | 写 `A5A5_1234`，读回一致 |
| L7 | MemRd EP1 @`0xDFB0_1000`（窗口隔离） | 仍为 `DEAD_0000`（未被 EP0 写入影响） |
| L8 | MemWr/MemRd EP1 @`0xDFB0_1000` | 写 `5A5A_5678`，读回一致 |
| L9 | MemRd `0xDEAD_0000`（两窗口之外） | Cpl(UR)，Status=`0x20`，BC=4 |
| L10 | EP0 MSI：敲门铃后上送 posted MemWr（32-bit MSI 布局：MsgCtrl `0x50`、MsgAddrLo `0x54`、MsgData `0x58`、`0x5C` RO 0） | addr=`C000_0000`，data=`0x00A5` |

补充：改 RC 桩后重跑 `../design_g1/sim/dl_test` 回归，`SIM_RESULT: PASS P4x`，
默认（非 `+SWITCH`）流程未受影响（当时日志 `run_msi_gate.log`；2026-12-19 最终快照重跑日志为 `tmp/simulate.log`，见 §2.6）。

> E54 更新：RC 桩 `+SWITCH` 序列在枚举前模拟主机写三个桥的 0x18
> （`iso`：up `0003_0100`、down0 `0002_0201`、down1 `0003_0301`；
> `demo` 带 `+SW_BUS1`：up `0004_0201`、down0 `0003_0302`、down1 `0004_0402`），
> 并回读 up 0x18 校验通过（`sw_18_ok`）后才进入 EP/窗口用例；三模式仍全部 PASS。
>
> E55 后重跑：`solo` / `iso` / `demo` 三模式仍全部 `MODE ...: PASS`、`RESULT: PASS`
> （`SW_LINK: PASS`、`SW_TL_E2E: PASS`）；下行端口本地 Type1 配置与 EP Type0 应答不变。

### 2.3 上板参数（FAST_SIM=0）复测

上面的 2.2 用 `FAST_SIM=1`（LTSSM 定时器 ÷2000、跳过 12 ms Detect.Quiet）。
为排除"仿真参数与上板不一致"的疑问，用**与 bitstream 相同的定时参数**重跑同一场景
（`xvlog -d SW_RT`，`FAST_SIM=0`）：

| 检查项 | 实测 |
|---|---|
| 5 条链路进 L0 | 1,508,693 pipe_clk = **12.07 ms**（符合 Spec 的 12 ms Detect.Quiet） |
| EP0/EP1 枚举、窗口读写、UR、MSI | 全部 PASS（`SW_TL_E2E: PASS @ 12.38 ms`） |
| 总结结果 | `RESULT: PASS` |

`solo` 模式（`switch_only` 镜像）同样用上板参数跑了一遍：

| 检查项 | 实测 |
|---|---|
| 上行链路进 L0 | 1,508,693 pipe_clk = 12.07 ms |
| 下行保持 Detect | PASS（`d0=d1=0`，无假 link up） |
| 上行 Type1 本地应答 | PASS（`10EE:8011`） |
| 总结结果 | `RESULT: PASS`（`SW_SOLO_LINK: PASS (up L0 @1508693 clk, down stays Detect)`） |

结论：链路训练、枚举/读写/MSI 不依赖缩短的超时，上板同款参数下同样成立。

> 注：本节为 E55 阶段的 FAST_SIM=0 结果；2026-12-17 离线修改与 2026-12-19 最终快照
> （§8.9.7～§8.9.10）后只重跑了默认 FAST_SIM=1 的 `switch_test`（最新 `run_pre.log`，三模式 PASS），
> **最终快照未重跑 FAST_SIM=0**。

### 2.4 三种模式（对应两个构建目标）

`sim/switch_test` 一次跑三种配置，`RESULT: PASS` 要求三者全过：

| 模式 | DUT | 通过判据 | 实测 |
|---|---|---|---|
| `solo` | `switch_core(WITH_EP=0)`，下行 PIPE 空闲 | 上行 L0；下行保持 Detect；上行 Type1 本地应答 | `SW_SOLO_LINK: PASS (up L0 @1307 clk, down stays Detect)`、`SW_SOLO: PASS (... CplD = 8011_10EE)` |
| `iso` | `switch_core(WITH_EP=0)` + TB 侧 2 个 `ep_softcore` | 5 链路 L0 + 完整 E2E | `SW_LINK: PASS`（1309 clk）、`SW_TL_E2E: PASS` |
| `demo` | `switch_core(WITH_EP=1)`（上板镜像） | 同 `iso` | `SW_LINK: PASS`、`SW_TL_E2E: PASS` |

要点：
- `solo` 证明**没有下行设备时交换机自身可用**，且下行不会"假 link up"（这是 switch_only 上板的前提）。
- `iso` 证明 3 端口交换功能（路由 / Type1→Type0 / 窗口 / UR / MSI）不依赖 EP 是否在片内。
- `demo` 与 `iso` 结果一致 → 说明 `WITH_EP` 拆分没有改变交换行为。

### 2.5 离线协议/RTL 复查新增测试与回归（2026-12-17）

> 本节及 §8.9.7 全部为**离线**工作：未执行 ssh、ping、JTAG、ILA dump 或任何板卡操作；
> 不改变 §8 中“配置写路径未过关”的结论。

1. **`design_g1/sim/dl_rx_test`**（当时首轮日志 `run_out.txt`：`SIM_RESULT: PASS dl_rx (len/4DW-NAK/LCRC)`；第三轮扩展 T8–T11 后最新 `tmp/simulate.log` 见 §2.6）：
   - 合法 3DW MemRd/MemWr（seq0/1 连续）→ ACK；
   - Length=2 但只带 1DW 数据 → NAK，随后 seq2 恢复 ACK（`stat_tlp_bad` +1）；
   - Length=0 却带数据 → NAK；Length=5（>4DW）→ NAK；4DW 头 + Length=4（载荷 >3DW）→ NAK；
   - 边界：3DW 头 Length=4 → ACK；4DW 头 Length=3 → ACK；
   - 无数据 TLP 帧长必须精确（3DW 头 18B / 4DW 头 22B），多 1 字节 → NAK；
   - 坏 LCRC → NAK，后续有效序号恢复 ACK；Length=1 多 1 字节 → NAK 后恢复；
   - 逐项校验 DLLP type/seq/CRC16，`stat_tlp_ok/stat_tlp_bad` 计数一致。
2. **`design_g1/sim/ep_tl_test`**（`run_msi_gate.log`：`SIM_RESULT: PASS ep_tl`）：
   - T1：CfgRd0 读 VID/DID；T2：Command=0x0006 回读 `0x0010_0006`；T3：BAR0 读写；
   - T4：BAR0 4-bit 字节写使能（`1000/0011/0001/1110`）、非法 FBE MemWr 丢弃、MemRd UR；
   - T5：32-bit MSI 布局（`0x50` 清 bit23、`0x54` MsgAddrLo、`0x58` MsgData、`0x5C` RO 0），
     doorbell 部分字节写不触发、仅全字写触发一条 posted MemWr（addr=`FEE0_0004`、data=`0xABCD`），
     且无重复 MSI；
   - T6：配置写白名单/BAR0 掩码/ExtReg 0x110 不混叠/Fn!=0 与 Type1 Cfg → UR/Length=2 → UR/
     4DW MemRd → UR/4DW MemWr → 丢弃。
3. **第一轮回归证据（2026-12-17 当时 RTL 快照；最新最终快照见 §2.6）**：

| 测试 | 日志 | 结果 |
|---|---|---|
| `design_switch/sim/tl_test` | `run_t23.log` | `SW_TL_RESULT: PASS`（T0–T23，24 项） |
| `design_switch/sim/switch_test` | `run_msi_gate.log` | `solo`/`iso`/`demo` 均 `PASS`，`RESULT: PASS` |
| `design_g1/sim/dl_test` | `run_msi_gate.log` | `SIM_RESULT: PASS P4x` |
| `design_g1/sim/gt_top` `+SCENARIO=cfg_rd` | `run_cfgrd_msi_gate.log` | `SIM_RESULT: PASS cfg_rd`，`RUN_EXIT=0` |
| `design_g1/sim/pipe_top` | `run_msi_gate.log` | `SIM_RESULT: PASS link_up stable`，`RUN_EXIT=0` |
| `design_g1/sim/np_tx_test` | `run_after_dl.log` | `SIM_RESULT: PASS np_tx (credit gating + drain accounting)` |
| `design_g1/sim/dl_tx_test` | `tmp/simulate.log` | `SIM_RESULT: PASS dl_tx_replay` |
| `design_g1/sim/dl_fc_test` | `tmp/simulate.log` | `SIM_RESULT: PASS dl_fc` |
| `design_switch/sim/fabric_test` | `tmp/simulate.log` | `SIM_RESULT: PASS fabric` |
| `design_switch/sim/cfg_type1_test` | `tmp/simulate.log` | `SIM_RESULT: PASS cfg_type1` |

> 32-bit MSI 布局已同步到 `rc_dll_stub.v`（`+SWITCH` 序列与 P4x）和 `tb_gt_top.v`（新增对 `0x5C`
> 写 `0xFFFF_FFFF` 后读回 0 的第 4 条配置写，等待阈值由 8 改为 9）；不再声明 64-bit MSI capable。

4. **第二轮离线复查新增/扩展测试（2026-12-17，v1.6）**：
   - `ep_tl_test` 扩展 T7/T8：`dev!=0, fn=0` 的 CfgRd0/CfgWr0 回 UR 且 CompleterID 为自身 BDF
     (`bus=0, devfn=0`)、不得改写 Command；Type1 Cfg UR 的 CompleterID 校验；4DW IO Read/Write
     (`0x22`/`0x62`) 与 3DW IO Read (`0x02`) 回 UR 且 ByteCount=4；BAR0 offset ≥64B
     (`0x40`/`0x7C`/`0xFFC`) 写丢弃、读回 0、不触发 MSI、不污染 word15（无 `addr[3:0]` 镜像）。
     日志 `run_round2.log`：`SIM_RESULT: PASS ep_tl`。
   - `np_tx_test` 扩展 4DW 头用例：4DW 无载荷头（`ndw=1` 仅含第 4 头 DW）在 `np_avail=0` 时仍可加载、
     `drain_cred=0`；4DW 头 + 1DW/3DW 载荷（`ndw=2/4`）各消耗 1 个 Data 信用，`p_avail=0` 时被门控。
     日志 `run_round2.log`：`SIM_RESULT: PASS np_tx`。
   - `dl_tx_test` 扩展 seq7：4DW 无载荷头 `ndw=1` 在 `cpl_avail=0` 时可加载、`drain_cred=0`、帧长 24B。
     日志 `run_round2.log`：`SIM_RESULT: PASS dl_tx_replay`。
   - `gt_top` 测试台勘误（不涉及 RTL）：
     (a) Xilinx RC BFM 默认 `COMPLETER_ID_CFG=16'h01A0`（目标 devfn=0xA0≠0）只是占位值，
     `tl_cfg` 严格只应答 `devfn==0` 后会正确返回 UR；因此在 `tb_gt_top.v` 的 `cfg_rd` 场景发送请求前设置
     `RP.tx_usrapp.COMPLETER_ID_CFG = 16'h0100`（目标 01:00.0）。
     (b) doorbell 的 MemWr32 地址由 `32'h1111_113C` 改为 `32'h1111_103C`：word15 的 BAR0 偏移应为 `0x03C`，
     原地址偏移 `0x13C` 在 BAR0 64B 门控后会正确丢弃（旧 RTL 靠 `addr[3:0]` 64B 镜像别名才误触发）。
   - 第二轮 RTL 全量回归（全部日志 `*_round2.log`）：`dl_rx_test`、`np_tx_test`、`dl_tx_test`、
     `dl_fc_test`、`ep_tl_test`、`tl_test`（T0–T23）、`switch_test`（`solo`/`iso`/`demo`）、
     `dl_test`、`pipe_top`、`gt_top +SCENARIO=cfg_rd`、`fabric_test`、`cfg_type1_test` 均 PASS，
     明细见 §8.9.8。

### 2.6 第三轮离线 RTL 修复专项验证与最终快照全量回归（2026-12-19）

> 本节全部为离线仿真证据（无 ssh/ping/JTAG/ILA/烧写）；RTL 最终修改时间为 2026-12-18 23:34–23:38，
> 下列所有日志时间均晚于该修改并对应同一最终 RTL 快照（`proj/round2_snapshot.sha256`，见 §8.9.10）。
> 仿真 PASS 不构成对上板写路径安全的证明，E55 硬挂根因仍未定位（§4 第 14 条 / §8.9.6）。

**修复专项测试（详见 `../design_g1/docs/02_v11_implementation.md` §4.3）**：

| 测试 | 新增/扩展覆盖 | 实测结果（最新日志） |
|---|---|---|
| `../design_g1/sim/dl_tx_test`（`tmp/simulate.log`） | T8 默认 `REPLAY_TO=512`、末符号前不计时；T9 Recovery 冻结 80 拍；T10 重放期间累计 ACK 重启；T11 多帧重放/末符号重置/ACK | `SIM_RESULT: PASS dl_tx_replay (timeout/NAK/cumulative-ACK/mid-replay-ACK/REPLAY_TIMER)`；T8 `xfer->rpgo=513`、`last_sym->replay_first=534` 拍=1068 ST；T9 `xfer->rpgo=593`（+80）、`last_sym->replay_first=1228 ST`（+160）；T10 `ack->rpgo=513`；T11 首超时 513、A→B 首符号 20 拍、replay#2/#3 均 513 拍 |
| `../design_g1/sim/dl_rx_test`（`tmp/simulate.log`） | T8 4DW 无数据帧 22B ACK / 多 1B NAK；T9 ACK 输出背压下 3 TLP + FC/ACK/NAK DLLP；T10 坏 LCRC seq14 → NAK(seq13) 先于 ACK14/15 保序；T11 两槽满溢出边界与重发恢复 | `SIM_RESULT: PASS dl_rx (len/4DW-NAK/LCRC/B5-queue)`；T11 中 seq19 判决丢弃、旧队列保留 seq17/18，重发 seq19 仅补发 ACK19（不重复交付 TL） |
| `../design_g1/sim/ep_tl_test`（`tmp/simulate.log`） | T4 全 16 种 FirstBE 字节写/读回/BC/LA（含 `0000`：写不改字节、读返回 BAR0 数据）；T5b 背压下连续 3 次门铃（ld 槽 1 条 + `msi_pend_cnt=2`，释放后共发 3 条 MSI）；T5c Cpl 背压保持；T5d 禁能同拍竞态/清零/重使能不补旧 MSI/新门铃仅 1 条；T7/T8 保留 | `SIM_RESULT: PASS ep_tl`（日志无 FAIL） |
| `sim/tl_test`（`run_pre.log`） | T24 A 通路 1DW MemRd UR 全 16 FirstBE（3DW/4DW）+ len>1 边界；T25a–f 三端口可控 `link_up`：本地 Type1、Secondary/非本地 devfn UR、B 通路 MemRd UR BC/LA、`!link_up` posted 丢弃、恢复转发 | `SW_TL_RESULT: PASS`，`RESULT: PASS` |

**最终快照全量回归日志（均 PASS，无板级操作）**：

| 测试 | 最新日志 | 结果 |
|---|---|---|
| `sim/tl_test` | `run_pre.log`（00:34:43） | `SW_TL_RESULT: PASS`，`RESULT: PASS` |
| `sim/switch_test` | `run_pre.log`（00:35:57） | `MODE solo: PASS`、`MODE iso: PASS`、`MODE demo: PASS`，`RESULT: PASS` |
| `sim/fabric_test` | `tmp/simulate.log`（00:33:54） | `SIM_RESULT: PASS fabric (route/backpressure/throughput/fairness)` |
| `sim/cfg_type1_test` | `tmp/simulate.log`（00:33:52） | `SIM_RESULT: PASS cfg_type1 (reset/wl/be/ro/range/route/rst)` |
| `../design_g1/sim/ep_tl_test` | `tmp/simulate.log`（00:33:45） | `SIM_RESULT: PASS ep_tl` |
| `../design_g1/sim/dl_rx_test` | `tmp/simulate.log`（00:32:35） | `SIM_RESULT: PASS dl_rx (len/4DW-NAK/LCRC/B5-queue)` |
| `../design_g1/sim/dl_tx_test` | `tmp/simulate.log`（00:19:49） | `SIM_RESULT: PASS dl_tx_replay (timeout/NAK/cumulative-ACK/mid-replay-ACK/REPLAY_TIMER)` |
| `../design_g1/sim/dl_fc_test` | `tmp/simulate.log`（00:33:53） | `SIM_RESULT: PASS dl_fc (init/credits/updatefc-rr/recovery/infinite)` |
| `../design_g1/sim/np_tx_test` | `tmp/simulate.log`（00:33:52） | `SIM_RESULT: PASS np_tx (credit gating + drain accounting)` |
| `../design_g1/sim/dl_test` | `tmp/simulate.log`（00:34:51） | `SIM_RESULT: PASS P4x (CfgRd CplD + CfgWr Cpl + BAR0 读回 + MSI posted MemWr 全验证)` |
| `../design_g1/sim/pipe_top` | `tmp/xsim/simulate.log`（00:35:42） | `SIM_RESULT: PASS link_up stable + observation done` |
| `../design_g1/sim/gt_top +SCENARIO=cfg_rd` | `tmp/xsim/simulate.log`（00:39:17） | `SIM_RESULT: PASS cfg_rd: VID+ExtCfg(0x100)+Cmd+MemRd+MSI burst via real GT (E50/E51/E52 OK)` |

---

## 3. 综合与实现结果

器件：`xc7a35tfgg484-2`（与板卡速度等级一致；`proj/run.bat impl`）。

> 本节最新数字为 **2026-12-19 离线重新综合/实现**（纳入第三轮 A1/A2、B1–B5 与低风险 RTL 修复的
> 最终 RTL 快照，报告位于 `proj/work_r2` / `proj/work_r2_iso`，见 §8.9.10）。E55 基线与
> 2026-12-18 第二轮实现（§8.9.9）仅作历史对照：
> demo LUT 18,381 → 19,376 → **19,384**（相对 E55 +1,003）、FF 19,010 → 19,487 → 19,497、
> WNS +0.106 → +0.320 → **+0.138**；
> iso LUT 6,592 → 6,790 → **6,859**（相对 E55 +267）、FF 6,456 → 6,565 → 6,593、
> WNS +0.455 → +0.212 → **+0.296**。
> 相对 12-18 第二轮：demo LUT +8（+0.04%）、FF +10、WNS −0.182（仍为正）；iso LUT +69（+1.0%）、
> FF +28、WNS +0.084。两目标仍满足时序，demo LUT 余量约 **6.81%**（1,416 LUT）、iso 余约 67.02%。

### 3.1 两个构建目标

| 目标 | 顶层 | LUT (Logic + Memory) | 时序 @125MHz | bitstream |
|---|---|---:|---|---|
| `switch_demo` | `switch_top` | **17,922 + 1,462 = 19,384（93.19%）** | WNS +0.138 / WHS +0.036 | `proj/work_r2/.../impl_1/switch_top.bit`（2,192,118 B） |
| `switch_only` | `switch_only_top` | **6,045 + 814 = 6,859（32.98%）** | WNS +0.296 / WHS +0.036 | `proj/work_r2_iso/.../impl_1/switch_only_top.bit`（2,192,123 B） |

> **6,859 这个数不能当成"3 端口交换机全功能面积"**：本镜像下行 PIPE 没有对端，
> `rx_elec_idle` 恒 1 被综合当成常量，两个下行 MAC 的接收通路被裁掉
> （`u_dl_rx` → 13 LUT、`dl_top` → 13 LUT，`frame_dec` 整体消失，down MAC 2,818/2,813 → 1,091/1,089）。
> 也就是说它等价于"有 1 条活链路 + 2 个空端口"。
>
> 三个端口都真正带链路的面积（2026-12-19 最终快照综合分层报告，见 §3.2）：
> 3 × MAC（2,839 / 2,818 / 2,813 = 8,470）+ 3 × 端口 TL（1,384 / 1,426 / 1,464 = 4,274）
> + 矩阵 234 + PHY 41 = **13,019 LUT（62.6%）**，与 `u_core − 2 × EP`（19,398 − 6,404 = 12,994）相互印证。
> 这是"3 端口全活"的参考值，不是某个 bitstream 的实测值。
> 结论：**"3 端口 ≤ 1 万 LUT" 的目标仍未达成**，差距约 3.0k，需单独的架构瘦身取舍。

### 3.2 demo 镜像的分层拆分（线上）

分层（2026-12-19 最终快照综合后，`proj/work_r2/util_synth_hier.rpt`；顶层合计 19,468 LUT / 19,626 FF）：

| 模块 | LUT | FF |
|---|---:|---:|
| `u_mac_up`（up 端口 MAC） | 2,839 | 2,395 |
| `u_mac_d0` / `u_mac_d1`（down MAC，DOWNSTREAM=1） | 2,818 / 2,813 | 2,393 / 2,392 |
| `g_ep0.u_ep0` / `g_ep1.u_ep1`（整个 EP：MAC + Type0 + BAR0） | 3,208 / 3,196 | 3,664 / 3,664 |
| `u_port_up`（端口 TL） | 1,384 | 1,443 |
| `u_port_d0` / `u_port_d1` | 1,426 / 1,464 | 1,436 / 1,436 |
| `u_fab`（矩阵） | 234 | 686 |
| `u_phy`（gt_glue） | 41 | 116 |

> EP 被抽成 `ep_softcore` 后，分层报告里一个小格是整个 EP（≈3.2k）：EP0 由 MAC 2,565、
> Type0 配置 611、BAR0 32 组成（2,565 + 611 + 32 = 3,208）；EP1 为 MAC 2,553 + 配置 611 + BAR0 32 = 3,196。
> 因此"3 端口全活、不含 EP"的面积 = `u_core` 19,398 − (3,208 + 3,196 = 6,404) = **12,994 LUT（62.5%）**，
> 与 §3.1 按模块相加的 13,019 相互印证。
> 注：实现后顶层为 19,384 LUT / 19,497 FF，低于综合后 19,468 / 19,626。

**与预算的差异（必须如实说明）**：`docs/01_resource_and_rate_plan.md` 与 `02_architecture.md` 给 M1 预算为
"3 端口 + 2 EP ≈ 16.3k~16.5k LUT"，最新实现 **19,384（超 16.3k 约 18.9%、超 16.5k 约 17.5%）**。原因是 5 个 MAC 合计
13,588 LUT（2,839 + 2,818 + 2,813 + 2,565 + 2,553；另 2 个 EP 各有 tl_cfg 611 + bar0 32），3 个端口 TL 合计 4,274 LUT，
均高于评估时的单位成本假设。结果仍然可实现、时序可收敛，但 LUT 余量只剩约 **6.81%**（1,416 LUT），见 §4 风险条目。

### 3.3 面积实验：`AreaOptimized_high`（省 1,419 LUT，但 WNS 只剩 1 ps，不交付）

命令：`$env:SW_SYNTH_DIRECTIVE='AreaOptimized_high'` + `switch_top`（工程 `proj/work_opt2`）。

| 阶段 | 结果 |
|---|---|
| 综合 | **17,121 LUT（82.31%）**，比默认策略 −1,571（−8.4%） |
| 实现（布线 `Default`） | **17,181 LUT（82.60%）**、19,180 FF、WNS **+0.001** / WHS +0.004、bitstream 2,192,118 B |
| 实现（布线 `AggressiveExplore`） | 在 route `Phase 11 Incr Placement Change` 崩溃（`EXCEPTION_ACCESS_VIOLATION`，`work_opt2/.../impl_1/hs_err_pid23344.log`），无 bitstream |
| 结论 | 面积 −1,419（−7.6%，相对 E53 基线 18.6k），但 WNS 只剩 **1 ps**，不具备交付价值；E55 当时交付 18,381 LUT / WNS +0.106；当前最终快照 19,384 LUT / +0.138 见 §3.1 |

> 注：本面积实验使用 E55 时期 RTL；2026-12-18 与 2026-12-19 未对该路线重跑，最新默认策略结果见 §3.1 / §8.9.10。

说明：
- 17,181 是**实现后**的 Slice LUTs（`work_opt2/util_impl.rpt`），与综合的 17,121 相差 60，
  说明面积优化的收益是真实的，不是综合数字幻觉。
- WNS +0.001 ns 只够"报告为正"，不能当余量用：任何 LUT/走线变化都可能翻负。
  如果后续需要腾面积（加 ILA、加统计），可以拿这条路线，但必须重新做时序签核。
- 崩溃与布线策略相关：`AggressiveExplore` 崩、`Default` 能过；崩溃只影响重跑，
  `proj/resume_impl.tcl` 可在不重综合的前提下从指定步骤续跑（`$env:RESET='1'`、`$env:ROUTE_DIRECTIVE=...`）。
- `switch_only` 也用这个策略，面积小、只有 1 条活链路，正常收敛（E53 时 WNS +0.202）并出了 bitstream。

### 3.4 实现基线对照（2026-12-19 最新 / E55 历史）

| 镜像/报告 | 顶层 | LUT（含 Distributed RAM） | FF | BRAM Tile | WNS / WHS (ns) | bitstream |
|---|---|---:|---:|---:|---|---|
| `proj/work_r2/util_impl.rpt` | `switch_top` | **19,384**（17,922 + 1,462） | 19,497 | 3.5 | +0.138 / +0.036 | 2,192,118 B |
| `proj/work_r2_iso/util_impl.rpt` | `switch_only_top` | **6,859**（6,045 + 814） | 6,593 | 0.5 | +0.296 / +0.036 | 2,192,123 B |
| `proj/work/util_impl.rpt`（E55 历史） | `switch_top` | 18,381（16,919 + 1,462） | 19,010 | 3.5 | +0.106 / +0.031 | 2,192,118 B |
| `proj/work_iso/util_impl.rpt`（E55 历史） | `switch_only_top` | 6,592（5,778 + 814） | 6,456 | 0.5 | +0.455 / +0.036 | 2,192,123 B |
| `proj/work_dbg/util_impl.rpt`（E55 历史，未重跑） | `switch_dbg_top` | 11,923（10,789 + 1,134） | 12,897 | 40.5（含 ILA） | +0.125 / +0.033 | 2,192,122 B |

> 前两行是 2026-12-19 最终快照离线重跑（纳入第三轮 RTL 修复）；E55 两行保留作历史对照，差异与原因见 §8.9.10。
> `switch_dbg_top` 是带 `ila_link` 的调试镜像，暂停使用、不进交付，且 **2026-12-18 / 12-19 未重跑**，
> 其行仍为 E55 历史报告，不代表当前 RTL 快照。
> 最新 `switch_only` 的 6,859 同样因下行无对端被常量折叠，不能当作 3 端口全活面积。
> 以上数字均未做任何板级验证。

---

## 4. 使用边界（硬边界）

1. **Gen1 x1 2.5 GT/s 固定**。up 端口仍是 16-bit @125 MHz 的 Gen1 MAC，不支持 Gen2/速率切换；
   `powerdown`/rate 相关行为与 `design_g1` v1.1 一致。
2. **下行端口只到 PIPE**。down0/down1 没有 GT：本板（A35T + 1 个 GTP）无法接外部真实 EP，
   也不能跨板级连接；EP 必须在同一片 FPGA 内（`WITH_EP=1` 片内直连，或用户自建 PIPE 对端）。
   `switch_only` 镜像把下行 PIPE 外露但**悬空**，down0/down1 会停在 Detect（预期，不是故障）。
3. **TLP 数据通路最大 4DW（16B）**（3DW 头 + 最多 4DW 数据）。
   - 4DW（64-bit 地址）内存请求：读 → 本地 Cpl(UR)；写 → **丢弃**（不回 Cpl）。
   - 任何 >16B 的 MemWr：**DLL 接收层直接 NAK，不再静默截断**（`dl_rx.v` 只接受
     3DW 头 `1..4DW`、4DW 头 `1..3DW` 载荷且帧长与 Length 精确匹配的 TLP；无数据帧长必须为
     18B/22B；超界 Length/多余字节/坏 LCRC 均 NAK 并等待重放恢复）。
   - **4DW 头的第 4 个头 DW 在 16-bit 数据通路上占数据区低 DW**：因此转发 4DW 头 TLP 时
     `ndw` 计入该 DW（无载荷 = 1，有载荷 = 1 + 载荷 DW，最大 4）；4DW 头 TLP 的载荷上限因此为 3DW。
     `dl_rx_test` 覆盖 3DW len=4 ACK、4DW hdr len=3 ACK、4DW hdr len=4 NAK 的边界。
   - 配置请求必须是 **3DW 头 + Length=1DW**；内存请求必须是 **3DW 头 + Length=1DW**；
     Mem 请求 FirstBE **接受全部 16 种**（含非连续 `0101/1010/1001/1011/1101` 与 `0000`，
     B1 已删除连续 BE 收窄；只支持 1DW 传输）。`0000` MemRd 返回 BAR0 数据
     （BC 按 `calc_bc_1dw` 默认值 1、LA 低位 0）；`0000` MemWr 触发 `bar0_we=1` 且
     `bar0_wbe=0000`，不改写任何字节，也不满足全字门铃条件。
     非法配置/4DW/长度不符的内存读回 UR，非法内存写按 posted 丢弃；doorbell 写入要求 `wbe==4'hF`（全字写）。
   - **UR MemRd 的 ByteCount/Lower Address（A1/A2）**：仅 1DW `MemRd`（`is_memrd && req_len==1`；
     A/B 通路分别为 `ismem && !dat && len==1`）时 BC=`mem_bc`（按 FirstBE 计 1DW 字节数）、
     byte11=`mem_la`（3DW/4DW 头一致）；Length>1DW MemRd UR 及其他类型 UR 固定 BC=4、byte11=0。
   - `DevCap` 仍按 MPS=128B 上报（未修改），但硬件只保证 ≤16B 事务；这是**已知边界而非承诺**。
4. **地址窗口是 4KB 粒度**，默认 `0xDFB0_0000`（down0）、`0xDFB0_1000`（down1）。
   主机须把 EP 的 BAR0 枚举到与窗口一致的地址，否则读写会落到错误的 EP 或被 UR。
   窗口寄存器在 up 端口 Type1 空间的字节偏移 0xE0 / 0xE4（`base[31:12]`），运行时可改写。
5. **总线号由主机/固件动态分配**（E54）：所有 Type1 桥的 Secondary/Subordinate 复位值为 0；
   主机写 0x18 后立即生效（up 的 Primary 由链路 Type0 学习，down 的 Primary 跟随 up.Secondary）。
   枚举完成后不支持热插拔/总线号重分配，无 AER/DPC/ATS/ACS/VC/SR-IOV；多级交换机级联不支持。
   `switch_only` 镜像中 down 链路未训练，主机扫描 down 下游总线会得到 UR（不会挂起等超时）。
6. **配置请求**：up 端口只对 `Type0(bus==primary, devfn==0)` 或 `bus==primary` 的请求做本地应答（Type1），
   其他 devfn 回 Cpl(UR)；`bus==d0_pri` 时按**设备号** `devfn[7:3]` 送 down0/down1。
   Function > 0 一律 UR（每个端口只有 fn0）。下行端口只在 `bus==o_sec` 且 **devfn==0** 时
   改写 Type0 转发给 EP；devfn≠0 一律回 UR，防止 EP 对 dev1..31 也应答而在主机侧产生 ghost 设备。
7. **Msg/MsgD 只支持 Type[4:0]=`10000`**（短路由/厂商自定义消息中的这一种；实用于 EP MSI 的
   3DW posted MemWr 与 MsgD 转发）。行为：up 端口 A 通路收到的 Msg/MsgD 直接丢弃（不应答、不返回 UR）；
   down 端口收到的 Msg/MsgD（4DW 头）向 up 方向转发并保留头/载荷，不做下游→下游 P2P。
   其他 Message Type（`10001..10111`）不支持/未验证。
   主机不会向下游发 Cpl/Msg；若发生，up 端口直接丢弃。down 端口收到的 Cpl 与 posted MemWr
   向 up 方向转发（不做下游→下游 P2P 交换）；**down 端口链路侧主动发起的 NP 请求（如外部 EP 的
   MemRd/CfgRd）不在 up 端口 B 通路转发范围，会被静默丢弃**（片内自制 EP 无 DMA、不发 MemRd，
   所以当前 `switch_demo` 集成不受影响；接外部 EP 时这是使用边界）。
8. **请求侧只用 3DW 地址**；Tag 8 bit，未实现 Extended Tag（8-bit/10-bit）。
9. **无 DMA / 无 4KB 块回读 / 无 EP 间 P2P 直通**（后续路线 F 才做）。
10. **面积余量按镜像分别看（2026-12-19 最终快照离线实现）**：`switch_demo` 19,384 LUT（93.19%，余约 6.81%
    = 1,416 LUT，WNS +0.138 / WHS +0.036）；`switch_only` 6,859 LUT（32.98%，余约 67.02%，WNS +0.296 / WHS +0.036，
    但下行接收链路被裁，见 §3.1）。两个都是"可工作但很紧/或很宽松"的实测状态：demo 再加端口、ILA、
    统计或换更大的 FIFO 已很难放下；改 RTL 后必须重跑 `proj/run.bat impl` 确认 LUT 与时序（两个目标各跑一次）。
11. **交付镜像不含 ILA**（BRAM 只剩 3.5 tile 可用，且 LUT 余量不足）。调试镜像
    `switch_dbg_top` + `ila_link` 只在 `SW_DBG=1` 时加入 `proj/work_dbg`，不影响交付镜像与面积数字。
12. **单时钟域**：所有 5 个 MAC/端口/fabric 都在 `pipe_clk`（125 MHz）下，
    没有异步 CDC 路径（GT 内部除外）。
13. **`switch_only` 镜像里下行是"空端口"**：接收侧恒空闲、下行链路停在 Detect，
    主机能看到 up 桥以及 down0/down1 两个本地 Type1 桥，但在 down 桥下游总线读不到 EP（回 UR）；
    `0xE0/0xE4` 窗口寄存器仍可编程，但没有下游设备可路由（写出去只会被丢弃/UR）。
    具体 BDF 取决于主机/固件分配的总线号，这是调试顺序，不是缺陷。
14. **配置写路径尚未在真实主机上证明安全**：E54 冷启动、E55 在线写 PMCSR/Command 之后都出现主机硬挂
    （§8.9.2 / §8.9.5，后者发生在 2026-12-16 08:37:55，主机无 panic 日志）。在拿到 TL 侧 ILA 证据、
    定位触发点之前：不要用 `switch_only` / `switch_demo` 位流做 reboot 或配置写序列，
    FPGA 保持安全 EP 位流；仿真 PASS 不能当作上板写路径 PASS。
    **2026-12-17～19 三轮离线复查均未做任何板级操作，也未闭环该挂死根因。**
15. **MSI 仅支持 32-bit MSI Capability，不支持 MSI-X/64-bit MSI**：配置布局统一为
    `0x50` MsgCtrl（64-bit capable bit23 固定 0，MSI Enable 为 bit16，MultiMsgCap=0，Next=0）、
    `0x54` MsgAddrLo（低 2 bit 强制 0）、`0x58` MsgData[15:0]、`0x5C` 保留只读 0。
    硬件只产生 3DW（32-bit 地址）Posted MemWr。doorbell 只在 BAR0 word15（offset `0x3C`）
    全字写（WBE=4'hF，且地址精确等于 `10'h00F`）时触发。
    **B4 MSI pending**：`msi_pend_cnt[3:0]` 饱和计数（上限 15，保留兼容 wire `msi_pend`）。
    连续门铃在输出背压下可累计最多 15 条；同一拍入账/出账净变化 0；禁用同拍（`msi_disable_now`）
    不发旧 MSI；`!msi_en` 清零计数；MSI 头/数据组合生成。**饱和边界**：计数已为 15 时新增门铃
    在入账拍被丢弃（不再增加、不另发），主机需保持 MSI 使能并及时消费。
16. **Cpl ByteCount/无数据 Cpl 规则**：依据 Spec 2.0 p.81，Memory Read Completion 的 ByteCount
    按 §2.3.1.1 计算（本设计按 FirstBE 计算 1DW 字节数，含 `0000` 时 `calc_bc_1dw` 默认值 1）；
    其他类型 Completion 的 ByteCount 必须为 4。UR 的 MemRd 仅 1DW 请求按同一 `mem_bc`/`mem_la`
    填写（A1/A2），Length>1DW MemRd UR 及其他 UR 固定 BC=4/byte11=0。
    因此 CfgWr 的无数据 Cpl/UR（Length=0）填 BC=`8'h04` 合规，不是缺陷。
17. **重放与信用（B2/B3，2026-12-19 更新）**：`REPLAY_TO` 默认 **512 拍** @125MHz = **1024 ST**
    （= 4.096µs），落在 Spec 2.0 Table 3-4 中 MPS=128B x1 的重放定时窗口 **711..1422 ST** 内
    （原 4000 拍 = 32µs 是旧值，已替换）。计时在 TLP **末符号**启动（末符号前不计时）；
    重放首帧末符号重置并重启；Recovery 期间冻结保持（退出后继续，延迟等于冻结拍数）；
    ACK 重启计时（含重放期间累计 ACK）。
    接收 TLP 的信用在 TL 消费 FIFO 时通过 `rc_rel_*` 元数据释放
    （头信用 P/NP/Cpl = 2/4/2 匹配 8 深 FIFO，数据信用每单位 4DW、单 TLP ≤4DW）。
    重放缓冲仍是 4×36B，未扩展到 640B；`dl_tx unack_cnt<2` 为文档化使用边界，未改 RTL。
18. **交换矩阵仲裁**：每个输出端口独立 round-robin（`rr0/rr1/rr2`，授权后轮转到下一输入），
    并显式用输出槽空闲 `f0/f1/f2` 门控，避免持续高优先级流量饿死低优先级输入；
    吞吐仍为每输出每 2 拍 1 TLP。
19. **离线复查不替代一致性测试/上板**：新增测试只证明所列仿真场景 PASS；
    未运行 PCI-SIG 一致性套件，未做 128B 载荷、1 小时压力或真实主机写序列验证。
20. **EP BAR0 演示寄存器只有 64B（16×32bit）**：BAR0 仍声明 4KB 窗口（`BAR0_MASK=0xFFFF_F000`），
    但 `tl_bar0` 只实现 word0..15。第二轮离线复查后，offset `0x40..0xFFC` 的 MemWr 被丢弃、
    MemRd 返回 CplD 数据 0（**不再按 64B 镜像回绕到 word0..15**），且只有 offset `0x3C` 的全字写
    才触发 doorbell/MSI；`0x7C/0xFC/...` 等 `addr[3:0]==F` 的高位偏移不会再误触发 MSI。
21. **EP Type0 仅应答 Dev=0/Fn=0**：目标 `devfn!=0` 的 CfgRd0/CfgWr0 以及 3DW/4DW IO 请求
    （`0x02/0x42/0x22/0x62`）、Type1 配置请求均回 Cpl(UR)，CompleterID 使用 EP 自身 BDF
    （Type0 用 `{目标总线号, 8'h00}`，修复前 `dev!=0, fn=0` 会被误应答并冒出带目标 DevFn 的
    CompleterID）。非 MemRd 的 UR ByteCount 固定为 4。
22. **`Command` 写掩码差异是有意的**：EP `tl_cfg` 用 `0x0546`（bit0 I/O Enable 固定 RO 0，
    因为 EP 无 I/O BAR），交换机 Type1 端口 `switch_cfg_type1` 用 `0x0547`（桥有 I/O 窗口）。
    两者都保留 MemSpaceEn/BusMaster/SERR/InterruptDisable 等位。
23. **`ltssm` 仍是简化实现**：未实现 Compliance 分支，部分 Detect/Polling/Recovery 超时是简化值；
    本轮复核未改这部分，属已知边界（未做 PCI-SIG LTSSM 一致性验证）。
24. **B5 `dl_rx` 2 槽判决队列与溢出边界**：判决缓存为 `arm_*` + `arm2_*` 两槽，
    `arm_pop = arm_vld && !ack_req && !nak_pend`，保持 ACK/NAK 顺序与累计语义。
    **溢出边界**：ACK 输出寄存器被阻塞且两槽均满时，新判决被丢弃，但 TLP 仍已交付 TL；
    旧队列（槽 1/2）保留不覆盖；对端重发该 TLP 时不再重复交付 TL，仅补发 ACK 以恢复。
    不保证零丢失，不应在未流控/长期背压的链路上依赖该队列。
25. **B 通路 `!link_up` 低风险分支**：下行端口未训练（无对端）时，`b_local` 本地 Type1 配置读写
    分支优先于 `!link_up`，仍能本地完成且不计 UR；其余请求仅配置（`b_iscfg`）与内存读
    （`b_ismem && !b_dat`）回 `b_cpl_ur` + `b_ev_ur`（`P_PF` 经矩阵回上行方向），
    posted MemWr、Msg、Cpl、IO 等转 `P_IDLE` 丢弃。此行为已在 T25a–f 验证，非通用桥接能力。
26. **其它文档化边界（不改 RTL）**：`frame_dec` 对帧内 SKP 仅作为鲁棒性边界记录；
    `dl_fc` 无限信用实现与 Spec 2.0 §2.6.1 一致，仅修正 `dl_fc.v` L21 注释，RTL 逻辑不变。

---

## 5. 上板步骤

### 5.1 第一步：`switch_only` 镜像（只有交换机）

对应构建目标 `switch_only_top`（`WITH_EP=0`），用来先确认交换机自身在真实主机上可用。

1. 烧写 `switch_only_top.bit`。
2. `led_link` 应亮（本镜像只表示**上行链路** L0）。下行 `d0/d1` 没有对端，停在 Detect 是**预期行为**。
3. 主机 `lspci` 应看到：
   - 根端口下的 up 桥：`10EE:8011`（PCI-to-PCI bridge，Header Type=0x01）。
   - up 桥下游总线上的 down0/down1：dev0=`10EE:8012`、dev1=`10EE:8013`（Type1 桥）。
   - 具体总线号由主机/固件分配；示例为 `01:00.0`（up）、`02:00.0`（down0）、`02:00.1`（down1）。
   - `setpci -s <up_bdf> 0x18.l` 应读出主机写入的值（示例 pri=1/sec=2/sub=4 → `0x00040201`），
     不再是 RTL 预填的默认值。
4. 配置空间读写：`setpci -s <up_bdf> 0x04.w=0x0006`，读回一致。
5. 窗口寄存器：`setpci -s <up_bdf> 0xE0.l` 读到默认 `0xDFB00000`；
   写一个新基址再读回，确认可编程（只影响路由，不影响本镜像的上行枚举）。
6. 本镜像**不应出现** EP（`10EE:8010` / 第二个 `10EE:8011`）；若出现，说明路由/总线号配置有问题。
7. 通过后换 `switch_demo` 镜像（§5.2）。

### 5.2 第二步：`switch_demo` 镜像（交换机 + 2 个片内 EP）

1. 烧写 `switch_top.bit`（Vivado Hardware Manager，或 `write_cfgmem` 固化）。
2. 观察 `led_link`：5 条链路都进 L0 后应亮。
3. 主机 `lspci` 期望看到 **5 个设备**（总线号由固件/内核分配，示例为 up=1、down=2、EP0=3、EP1=4）：
   - `01:00.0` — up 端口 Type1（`10EE:8011`）
   - `02:00.0` / `02:00.1` — down0 / down1 Type1（`10EE:8012` / `10EE:8013`）
   - `03:00.0` — EP0（`10EE:8010`）；`04:00.0` — EP1（`10EE:8011`）

   > 注：EP1 与 up 端口当前共用 `DEVICE_ID=0x8011`（BDF 不同，功能无影响，只是不好区分）。
   > 若要区分请改 `switch_core.v` 中 `u_ep1` 的 `DEVICE_ID` 后重跑仿真与实现。
4. 对 EP 的 BDF 分别 `setpci -s <bdf> COMMAND=0x6`，再读写 BAR0：
   EP0 走 `0xDFB0_0000`，EP1 走 `0xDFB0_1000`。若 Linux 分配的 BAR 与窗口不一致，
   先按 §4 第 4 条改写上行端口 `0xE0/0xE4`。
5. 跨端口测试：写 EP0 的 BAR0 word0，确认 EP1 不被影响（窗口隔离）。
6. MSI：向 EP0 的 BAR0 word15（offset `0x3C`）写任意值（全字写，WBE=F；部分字节写不触发），主机应收到 MSI。
   需先把 32-bit MSI Cap 配好：`0x50` MsgCtrl（MSI Enable=bit16，64-bit capable 恒 0）、`0x54` MsgAddrLo、
   `0x58` MsgData[15:0]（`0x5C` 保留只读 0，无 MSI-X）。**此项与以下步骤均尚未执行。**
7. 压力：1 小时循环 MemWr/MemRd + MSI，统计 UR/超时。**此项尚未执行**。

> 上板验证的判定标准：`/sys/bus/pci/devices/<bdf>/config` 首字节能否读出，
> 而不只是 `lspci` 有无输出或链路 `DLActive`。
> 未执行的部分不会写成已通过。

---

## 6. 复现命令

```powershell
$env:XILINX_VIVADO='C:\Xilinx\Vivado\2019.1'

# TL 单测
.\design_switch\sim\tl_test\run.bat

# 全栈链路 + 端到端（自动 +SWITCH）
.\design_switch\sim\switch_test\run.bat

# 同上，但用上板同款定时参数（FAST_SIM=0，约 12 ms 才到 L0，跑得慢）
$env:SW_FAST_SIM='0'; .\design_switch\sim\switch_test\run.bat

# 只跑某些模式（子集）
$env:SW_MODES='solo'; .\design_switch\sim\switch_test\run.bat

# Gen1 EP 回归（确认 RC 桩改动无副作用）
vivado -mode batch -nojournal -nolog -source .\design_g1\sim\dl_test\tcl\run.tcl

# 离线复查新增：DLL 接收协议单测 / EP TL 协议单测
vivado -mode batch -nojournal -nolog -source .\design_g1\sim\dl_rx_test\tcl\run.tcl
vivado -mode batch -nojournal -nolog -source .\design_g1\sim\ep_tl_test\tcl\run.tcl

# 其它模块级回归
vivado -mode batch -nojournal -nolog -source .\design_g1\sim\np_tx_test\tcl\run.tcl
vivado -mode batch -nojournal -nolog -source .\design_g1\sim\dl_tx_test\tcl\run.tcl
vivado -mode batch -nojournal -nolog -source .\design_g1\sim\dl_fc_test\tcl\run.tcl
vivado -mode batch -nojournal -nolog -source .\design_switch\sim\fabric_test\tcl\run.tcl
vivado -mode batch -nojournal -nolog -source .\design_switch\sim\cfg_type1_test\tcl\run.tcl
# gt_top / pipe_top 等 EP 独立 PHY 回归未随本仓库发布

# switch_only 镜像：综合 / 实现 / bitstream（当前证据目录 work_r2_iso）
$env:SW_TOP='switch_only_top'; $env:PCIE_WORK="$PWD\design_switch\proj\work_r2_iso"
.\design_switch\proj\run.bat impl

# switch_demo 镜像（当前证据目录 work_r2）
$env:SW_TOP='switch_top'; $env:PCIE_WORK="$PWD\design_switch\proj\work_r2"
.\design_switch\proj\run.bat impl

# 调试镜像（含 ILA，不进交付）
$env:SW_DBG='1'; $env:SW_TOP='switch_dbg_top'; $env:PCIE_WORK='...\proj\work_dbg'
```

烧写（本机已验证；**2026-12-17 离线复查未执行，且当前禁止对 `switch_*` 位流写配置/重启**）：

```powershell
& 'C:\Xilinx\Vivado\2019.1\bin\xsdb.bat' flash.tcl
# flash.tcl: connect; targets 1; fpga -file ...\switch_only_top.bit
```

---

## 7. 已知限制与下一步

| 项 | 状态 |
|---|---|
| 端到端枚举 / 跨窗口读写 / UR / MSI（仿真，FAST_SIM=1） | 已通过 |
| 离线协议/RTL 复查与新增单测（2026-12-17） | 已通过（`dl_rx_test`、`ep_tl_test`、`tl_test` T0–T23、`switch_test` 三模式等；§2.5/§8.9.7） |
| 第三轮离线协议/RTL 修复与回归（2026-12-19） | 已通过（`dl_tx_test` T8–T11、`dl_rx_test` T8–T11、`ep_tl_test` T4/T5b–d、`tl_test` T24/T25a–f 及其余全量回归 PASS；§2.6/§8.9.10） |
| 同上，上板同款定时参数（FAST_SIM=0） | 已通过（E55 阶段：L0 @ 12.07 ms，E2E @ 12.38 ms；最终快照未重跑，§2.3） |
| 综合 + 实现 + 时序 + bitstream（-2 器件） | 已通过（两个镜像，2026-12-19 最终快照离线重跑：`switch_top` 19,384 LUT / WNS +0.138，`switch_only_top` 6,859 LUT / WNS +0.296；§8.9.10） |
| 真实主机枚举（`01:00.0` config 可读） | **已通过**（E54 22:14、E55 08:36，见 §8.9） |
| up 桥 + down0/down1 本地 Type1 配置读 | **已通过**（`05:00.0` 读到 `10EE:8012`） |
| EP0 / EP1 逐一枚举（上板） | **待验证**（demo 位流尚未上板） |
| 配置写（PMCSR / Command / 窗口） | **失败**：写后主机硬挂（§8.9.5），根因未定位 |
| 冷启动 / reboot 验证 | **失败**（E54，§8.9.2）；E55 未测，要求先取证 |
| 窗口 `0xE0/0xE4` 对齐主机实际分配的 BAR | **待验证**（`switch_only` 无下游设备） |
| BAR0 读写 + MSI（上板） | **待验证** |
| 1 小时压力测试 | **未执行** |
| 面积回落到 ≤1 万 LUT 以内 | 未做；3 端口全活按最新分层约 13.0k LUT（13,019），`switch_demo` 19,384 / 余约 6.81%，见 §3.1 |
| 离线重跑综合/实现（2026-12-19） | **已完成**（最终快照，`work_r2` / `work_r2_iso` 均时序收敛并出 bitstream；未做任何板级操作，§8.9.10） |
| 4DW 地址 / >16B 载荷 / P2P | 不支持（边界 §4） |
| E55 配置写后主机硬挂根因 | **未闭环**；2026-12-17/18 仅离线审查与重跑实现，未做板级取证 |

---

## 8. 上板调试记录（2026-12-14，真实主机）

### 8.1 已确认：链路 L0 / DLL Up / InitFC 完成（ILA 证据）

调试镜像 `switch_dbg_top`（`SW_DBG=1`，含 `ila_link`）+ 4096 拍抓取：

- `p0 = 0x16` → `LT_L0`；`up_link = 1`、`mmcm_lock = 1`、`pipe_rst_n = 1`、`rx_elec_idle = 0`
- RX 每 ~600 拍出现 `COM + SKP×3`（i = 183 / 784 / … / 3789），TX 同样发 `COM + SKP×3`
- K 码直方图：RX `{COM:2, SKP:2, SDP:14}`、TX `{COM:2, SKP:2, SDP:12}` —— 不是"没有 K 码"
- DLLP 解扰（COM 复位 LFSR、SKP 不推进）：
  - 主机→本卡：`UpdateFC-P`（`80 0D C0 F4 85 C4`）、`UpdateFC-NP`（`90 0D C0 00 E5 5B`）
  - 本卡→主机：`UpdateFC-NP`（`90 02 00 08 D3 FA`）、`UpdateFC-P`（`80 02 40 40 D8 46`）
  - 解扰后空闲率 RX 95.4% / TX 87.8%，零误码

> 结论：物理层、链路训练、DLL、流控初始化都已正常，问题只在配置请求的路由/应答。

### 8.2 根因 E53：上行端口 Primary Bus 硬编码

真实主机把根端口下游总线分配为 **bus 1**（设备呈现为 `01:00.0`），而 RTL 把上行端口
`pri_bus` 写死为 0：

- 主机按 PCIe 规则发 **Type0**（bus = 1，devfn = 0，只发给其下游总线上的设备）
- RTL 判 `bus != 0` → 不本地应答，反而命中 `d0_pri = 1` → 转发到 down0
- 结果：主机对配置空间的读回全 `F`，内核因 vendor = 0xFFFF 静默跳过，`rescan` 后无任何设备

仿真里看不出来，是因为 TB 的 RC 桩用 bus 0（旧拓扑）。

### 8.3 修复内容

| 文件 | 改动 |
|---|---|
| `rtl/tl/switch_cfg_type1.v` | 新增 `SEC_OFS`/`SUB_OFS`；Sec/Sub 复位值 = `Primary + OFS`（主机写 `0x18` 后以写入值为准），`0x18` 读回实时拼装 |
| `rtl/port/switch_port_tl.v` | 上行端口从链路上的 Type0(devfn=0) **学习 Primary Bus**（`up_bus`），当拍用 `a_pri_eff` 旁路，Completer ID 与本地判定立即正确；本地判定改为"Type0(devfn=0) 或 bus==Primary"；Type1→Type0 改写**保留 Bus 只清 DevFn**，使 EP 的 Completer ID 等于其真实 BDF |
| `rtl/top/switch_core.v` | up `SEC_OFS=1/SUB_OFS=3`、down0 `1/1`、down1 `2/2` |

修复后的真实拓扑（主机 bus 1）：

```
00:01.0  root port
  └─ 01:00.0  up 端口 (Type1, 10EE:8011)
       └─ 02:00.0  down0 (Type1, 10EE:8012) ── 03:00.0  EP0 (10EE:8010, BAR0 0xDFB0_0000)
       └─ 02:00.1  down1 (Type1, 10EE:8013) ── 04:00.0  EP1 (10EE:8011, BAR0 0xDFB0_1000)
```

> 说明：`10EE:8010..8013` 是本设计自用的 ID，不是 Xilinx 官方设备。
> 若主机侧装有 Xilinx 驱动/工具，注意 ID 撞车的可能。

### 8.4 仿真回归（E53 之后）

- `sim/tl_test`：10 项全 PASS（含 `T3 d0 bus = 0x02` 的"保留 Bus"断言）
- `sim/switch_test`：`solo` / `iso` / `demo` 三模式全 PASS，`RESULT: PASS`
  （demo/solo 用 `-testplusarg SW_BUS1` 复现真实主机的 bus1 拓扑，顺带验证学习机制）

### 8.5 重新实现结果

| 版本 | 镜像 | LUT (Logic + Memory) | FF | WNS / WHS | 产物 |
|---|---|---|---:|---|---|
| E55（交付） | `switch_only_top` | 5,778 + 814 = **6,592**（31.7%） | 6,456 | +0.455 / +0.036 | `proj/work_iso/.../impl_1/switch_only_top.bit`（2,192,123 B） |
| E55（交付） | `switch_top` (demo) | 16,919 + 1,462 = **18,381**（88.4%） | 19,010 | +0.106 / +0.031 | `proj/work/.../impl_1/switch_top.bit`（2,192,118 B） |
| E54（历史） | `switch_only_top` | 6,179 + 814 = 6,993 | 6,625 | +0.227 / +0.051 | — |
| E53（历史） | `switch_only_top` / `switch_top` | 7,277 / 18,643 | — | +0.202 / +0.168 | — |

E55 两个镜像都是 DRC **0 Errors**；`switch_only` 16 条、demo 21 条 `REQP-1840`（未用 GT 端口绑定提示），
E53 时代那条 `PDRC-153`（gated-clock）在 E54/E55 的重新实现中已不再出现。

### 8.6 JTAG 不可见的排查与修复（本机环境）

现象：`xsdb`/Vivado 报 `No hardware targets exist`，但设备管理器里有
`Digilent Adept USB Device`（`VID_0403&PID_6010`，序列号 `210357A7D00EB`）。

排查结论（**不是** VCP 占用 —— `COM25` 可正常打开）：

- `FTDIBUS` 子节点 `...\0000` 绑的是 `FTSER2K`（VCP）
- `C:\Windows\System32\ftd2xx.dll`（3.2.21.1）对当前驱动栈 `FT_Open` 返回
  `FT_DEVICE_NOT_FOUND`（枚举能列出 2 个 2232H 接口，但打开失败）
- Digilent Runtime 自带的 `ftd2xx64.dll`（3.02.14）能正常打开两个接口

修复：把 `ftd2xx64.dll` 复制成 **hw_server 同目录**下的 `ftd2xx.dll`
（Windows 优先加载应用目录 → 只影响 hw_server/Vivado，不动 System32，删文件即回退）：

```
copy "C:\Program Files (x86)\Digilent\Runtime\UsbDriver\amd64\ftd2xx64.dll" ^
     "C:\Xilinx\Vivado\2019.1\bin\unwrapped\win64.o\ftd2xx.dll"
```

脚本：`proj/jtag_fix.ps1`。修复后 `xsdb` → `connect; targets` 返回
`1  xc7a35t` / `2  Legacy Debug Hub`，`fpga -file <bit>` 烧写正常。

### 8.7 事故与操作禁忌

- **不要在真实主机上对集成根端口做热移除**：`echo 1 > /sys/bus/pci/devices/0000:00:01.0/remove`
  导致远端主机失联（长时间无响应，最终需要物理重启）。
- 正确做法：只 `echo 1 > /sys/bus/pci/rescan`（内核会递归重扫各桥的下游总线），
  或用 `setpci` 触发链路重训练后再 `rescan`。
- 反复 `rescan` 前建议先确认主机有本地/带外回退通道（这次就是因为只能远程 ssh 而卡住）。
- **不要在整棵 `switch_*` 位流上做配置写序列或 reboot**（2026-12-16 新增）：E54 冷启动、
  E55 写 down0 PMCSR/Command 都导致主机硬挂且无内核日志（§8.9.2/§8.9.5）。
  当前的安全姿态是"FPGA 保持安全 EP 位流 + 只做读通路验证"。
- 硬挂后的恢复顺序：先 JTAG 烧回安全 EP（会触发链路重训），观察是否能自愈重启；
  不行再物理断电。**不要**在挂死状态下反复 `rescan`/`remove`。

### 8.8 尚未完成（不写成已通过）

| 项 | 状态 |
|---|---|
| 真实主机枚举（`01:00.0` config 可读） | **已通过**（E54 热测 2026-12-15 22:14、E55 热测 12-16 08:36，见 §8.9） |
| 下游桥本地 Type1 枚举（上板） | **已通过**（down0 `10EE:8012` 读到，见 §8.9.1/§8.9.4） |
| EP0 / EP1 枚举（上板） | **待验证**（需 demo 镜像；`switch_only` 没有片内 EP） |
| 配置空间写序列（上板） | **失败**：E54 冷启动挂死、E55 热写 PMCSR 后主机硬挂（§8.9.2/§8.9.5） |
| 窗口 `0xE0/0xE4` 对齐主机实际分配的 BAR | **待验证**（`switch_only` 无下游设备） |
| BAR0 读写 + MSI（上板） | **待验证** |
| 1 小时压力测试 | **未执行** |
| 冷启动 / reboot 验证 | **禁止再做**，先定位写路径硬挂根因（§8.9.6） |
| DRC `PDRC-153` 消除 | E54/E55 重新实现后已不再出现（§8.5） |

---

### 8.9 E54 / E55 修复与上板时间线（2026-12-15 ~ 12-16，真实主机）

原始终端记录：`docs/board_e55_hot.log`（E55 热测当次）；E54 段落为本次会话记录。

#### 8.9.1 E54 在线热测（2026-12-15 22:14–22:25，主机未重启）

E54 位流（`switch_only_top`，6,993 LUT，WNS +0.227 / WHS +0.051）在主机运行时 JTAG 热烧，
主机侧不重新枚举、不做 `remove`/`rescan`，只用 `pcicfg2`（CF8/CFC）直接读：

| 检查项 | 结果 |
|---|---|
| 根端口链路 | `LnkSta` 2.5 GT/s ×1（与 E53 一致） |
| up 端口 config | `01:00.0` 首字节可读，`10EE:8011` |
| `0x18` 动态分配 | 写 `pri/sec/sub` 后读回一致 |
| down0 / down1 本地 Type1 | `bus5`/`bus6` 上读到 `10EE:8012` / `10EE:8013` |
| 未分配总线 | `bus5/6/7` 读回 `FFFFFFFF`（UR，不挂起） |

#### 8.9.2 E54 冷启动挂死（22:29）与物理重启（22:41:27）

在 E54 位流仍在 FPGA 上的情况下重启主机，POST/启动阶段挂死，远端完全失联；
远程无恢复手段，只能物理断电重启。重启前已 JTAG 烧回安全 EP 位流
（`archive/pcie_ep_gen1_v1.0_20261204/release/pcie_ep_top.bit`），
22:41:27 主机正常启动，`01:00.0` 恢复为 `10EE:8010`，BAR0 `f7d00000-f7d00fff`。

这次挂死**没有留下持久化日志**（journal 直接截断），所以根因只能靠后续实验收敛。

#### 8.9.3 E55：按"可疑寄存器"逐项修复（仿真已过）

E55 改动（详见 `02_architecture.md` §2.2/§7.3）：

1. `switch_cfg_type1.v` 改为"只读常量 + 带 `rst_n` 复位的独立可写寄存器 + 组合读 mux"，
   消除 E54 中"`cfg[]` 不复位"导致的上电随机值；
2. PMCSR 写/读对齐安全 EP 的 `tl_cfg.v`（只允许 D0/D3hot，`NSR` 自清，
   写 D3hot 不改变链路状态机）；
3. `0x20` MemBase/Limit 复位为禁用态（不再默认打开 1 MB 窗口）；
4. `0x1C`/`0x24` 补写白名单；`0x7C` LinkCap2 = `0x0000_0002`；
   WIN0/WIN1 强制 4 KB 对齐；Command 写掩码 `0x0547`。

仿真结果：

- `sim/tl_test`：**17/17 PASS**（T0–T16；E55 当时的结果，离线复查后扩展到 T0–T23 共 24 项，见 §2.1/§8.9.7），
  覆盖复位默认值、PMCSR D0~D3、写白名单/掩码/只读、
  字节/字/双字写与 WIN0 对齐、`rst_n` 再复位、下行非 0 devfn 回 UR + devfn0 正常转发）；
- `sim/switch_test`：`solo` / `iso` / `demo` 三模式全 PASS，`RESULT: PASS`；
- `switch_only_top` 实现：LUT **6,592**（5,778 Logic + 814 Memory，31.69%）、FF 6,456、BRAM 0.5 tile、
  WNS **+0.455** / WHS **+0.036**、bitstream 2,192,123 B、DRC 0 Errors / 16 `REQP-1840`，
  无 `PDRC-153`；
- `switch_top`（demo）实现：LUT **18,381**（16,919 + 1,462，88.37%）、FF 19,010、BRAM 3.5 tile、
  WNS **+0.106** / WHS **+0.031**、bitstream 2,192,118 B、DRC 0 Errors / 21 `REQP-1840`；
  该镜像**尚未上板**（见 §8.9.6）。

#### 8.9.4 E55 热测（2026-12-16 08:36）：读通路通过

JTAG 热烧 E55 `switch_only` 位流（主机不重启）：

| 检查项 | 结果 |
|---|---|
| 烧写后链路 | 自动重训，`config` 首字节可读（`ee`） |
| up 端口 | `01:00.0` = `10EE:8011`；`0x18` 复位读回 `00000001` |
| `0x18` 写 `00040201` | 读回 `00040201`（动态分配生效） |
| `bus2` dev0/1/2 | `FFFFFFFF`（UR，符合"down 无链路"预期） |
| 扩到 `sec=5/sub=7` | `05:00.0` 读到 `10EE:8012`（down0 本地 Type1） |
| 根端口恢复 `0x18=00010100` | 读回一致，主机 ping/ssh 正常 |

#### 8.9.5 E55 配置写序列 → 08:37:55 主机硬挂

接着对 down0（`bus5`）做 PMCSR/Command 写序列（`0x44` = 0/1/2/3/0，`0x04` = `FFFFFFFF`/0）：

- ssh 返回**空输出**，主机 ICMP 立即变成"无法访问目标主机"（ARP 都不通）；
- 主机恢复后读 `journalctl --list-boots`：上一 boot 结束于 **08:37:55**，
  最后几条是正常的 `sshd session closed` / `logind Session 62 logged out`（08:37:54 的命令收尾），
  **没有 shutdown / panic / oops**，`/sys/fs/pstore` 为空；
- 08:39–08:40 JTAG 烧回安全 EP，08:41:45 主机重新 boot（boot 0），
  `01:00.0` = `10EE:8010`、BAR0 `f7d00000`，`dmesg` 无 AER/Corrected/Uncorrected/Fatal 记录。

> 推测（未直接证实）：热重配让链路 down/up，根端口把这次 surprise down 当 fatal 处理并触发平台复位，
> 复位后 POST 用的是安全 EP，所以能起来。这也解释了"E54 冷启动那次必须物理重启"——
> 那次挂死在 POST 阶段，没有 OS 去处理链路事件。该推测只用于指导取证，不作为结论。

即：E55 修掉了"读配置/枚举"，但**写配置路径上仍有未知触发点**，且与 E54 冷启动挂死是同类现象。

#### 8.9.6 结论与下一步（不夸大）

1. **已证明**：链路训练、up 端口 Type1 应答、动态总线号、down 本地 Type1 读、
   无链路时回 UR —— 这些在真实主机上都成立。
2. **未证明**：任何**写**操作（PMCSR、Command、窗口寄存器）在真实主机上的安全性；
   两次硬挂都发生在写之后。不能把仿真 PASS 当成上板 PASS。
3. 下一步必须先取证再改 RTL：做一个带 **TL 侧 ILA**（up 端口 RX/TX 的 TLP 头 + PMCSR 写译码 +
   Cpl 状态）的调试位流，复现写序列。ILA 数据在主机复位后仍留在 FPGA 的 BRAM 里，
   可通过 JTAG 读出挂死前的最后若干拍；有了这组证据再定位是"malformed Cpl / UR 完成"、
   "窗口误开导致交换机抢答主机地址"还是"链路被本地复位打断"。
4. 在根因确认前：**不做冷启动、不做整棵 `switch_only` 位流的写序列、不做 demo 上板**；
   FPGA 保持安全 EP 位流，主机保持 boot 0 的可用状态。

#### 8.9.7 离线协议/RTL/仿真复查（2026-12-17，**无任何板级操作**）

范围：按用户要求“暂时先不上板”，只做 PCIe 协议符合性、RTL 设计与仿真覆盖的离线检查；
未执行 ssh、ping、JTAG 烧写、ILA dump 或任何主机/板卡操作，主机当前状态未确认。
本节所有结果只来自仿真日志与 Vivado 报告。

**审查结论（已修复项）**：

| 项目 | 原问题/风险 | 处理与依据 | 验证 |
|---|---|---|---|
| `dl_rx` 帧长/载荷 | DLL 未严格核对 Length 与实际载荷字节数，超长可能静默截断/错位 | 只接受 ≤4DW 载荷（4DW 头 ≤3DW）且实际字节数精确匹配的帧；无数据帧长 18B/22B；不符则 NAK，不静默截断 | `dl_rx_test` PASS（含 T7/T8 帧长边界） |
| `tl_cfg`/`tl_bar0` 请求合法性 | 非法 Length/4DW/FBE 可能被部分执行；BAR0 写未按字节使能 | Cfg 必须 3DW+Length=1DW；Mem 必须 3DW+Length=1DW（第一轮曾收窄为合法连续 FirstBE；第三轮 B1 已改为接受全 16 种 FirstBE，含非连续与 `0000`，见 §8.9.10）；非法读回 UR、非法写丢弃；增加 4-bit `bar0_wbe`；doorbell 仅全字写触发 | `ep_tl_test` PASS（T4/T6；第三轮全 16 FirstBE 见 §2.6） |
| MSI 能力一致性 | `tl_cfg` 声明 64-bit MSI capable、`0x58` 可写，但硬件实际只发 3DW MemWr32，与 Capability 不一致 | 统一改为 32-bit MSI 布局：复位 `0x50=0x0000_6005`，MsgCtrl 写强制 bit23=0；`0x54` MsgAddrLo、`0x58` MsgData、`0x5C` 保留 RO 0；删除 `0x5C` 写分支 | `ep_tl_test` T5、`dl_test` P4x、`gt_top cfg_rd`、`switch_test` E2E 均 PASS |
| MSI 使能门控 | MSI 关闭时仍锁存 `msi_pend`，之后打开 MSI 可能发出迟到的 MSI | 锁存条件改为 `msi_req && !msi_pend && msi_en`；已有 pending 在关闭时清除 | `ep_tl_test`/`dl_test`/`switch_test`/`gt_top` 回归 PASS |
| `tl_cfg` Cpl ByteCount | 曾怀疑无数据 Cpl 的 BC=4 不合规 | 核对 Spec 2.0 p.81：仅 Memory Read Completion 按 §2.3.1.1 计算 BC，其他 Completion BC 必须为 4；`Length=0` 正确，**无需修改** | `tl_test` T17/T18、`ep_tl_test` |
| 信用释放 | 接收 TLP 信用未随 TL 消费归还，可能与 8 深 FIFO 不匹配 | TL 消费 FIFO 时通过 `rc_rel_*` 元数据释放；头信用 P/NP/Cpl=2/4/2，数据信用 1 单位=4DW；`dl_tx` 按 `ndw` 门控 Data 信用 | `tl_test` T17/T18/T23、`dl_tx_test`/`dl_fc_test`/`np_tx_test` PASS |
| 重放超时 | 需确认默认值是否落在规范窗口 | 第一轮曾设 `REPLAY_TO=4000` @125MHz = 32us（符合 §3.5.2.2 24us~128us，但非 MPS=128B x1 Table 3-4 窗口中心）；第三轮 B2/B3 改为 `512` 拍 = 1024 ST = 4.096µs，落在 Table 3-4 MPS=128B x1 窗口 711..1422 ST 内，并按末符号计时，见 §8.9.10 | `dl_tx_test` PASS（timeout/NAK/ACK；第三轮 T8–T11 见 §2.6） |
| 4DW 头转发 | 16-bit 数据通路中 4DW 头的第 4 头 DW 放在数据区低 DW；原 `ndw` 只数载荷会丢头 DW/错位 | `a_ndw` 对 4DW 头计入第 4 头 DW（无载荷=1，有载荷=1+载荷，最大 4）；down→up 保留头/载荷；up A 丢弃 Msg/MsgD | `tl_test` T23、`switch_test` E2E PASS |
| `switch_fabric` 仲裁 | 每输出固定优先级（up>down0>down1），持续高优先级流量会饿死低优先级输入 | 每输出独立 round-robin 指针 `rr0/rr1/rr2`，授权后轮转，并加输出槽空闲 `f0/f1/f2` 门控 | `fabric_test` PASS（fairness）、`switch_test` 三模式 PASS |
| 端口/EP 释放与 FIFO 背压 | 满 FIFO 同拍弹出可能丢 TLP；`ld_rdy` 反压下需保持输出 | 端口 TL 已实现满同拍弹出、`ld_vld` 保持到 `ld_rdy`、`b_ndw` 门控 | `tl_test` T19/T20 PASS |

**审查边界/未改项（如实记录）**：
- 没有修改 `design_switch/src`（M0 快照）、`design_g2`（Gen2 v1.6 已交付）、`design`（旧目录）。
- `DevCap` 仍报 MPS=128B，数据通路仍只支持 ≤16B；4DW 地址、大载荷、P2P、MSI-X、MSI 64-bit 不支持。
- Message 仅支持 Type[4:0]=10000（Msg/MsgD）；其他 Type 未实现/未验证。
- 截至 2026-12-17 本轮结束时**未重新综合/实现**，当时 §3 面积/时序仍是 E55 基线；后续 2026-12-18 已离线重跑
  `switch_top`/`switch_only_top`，结果见 §3.1–§3.4 与 §8.9.9；`switch_dbg_top` 仍未重跑。
- **E55 配置写后主机硬挂的根因仍未定位**（§8.9.5/§8.9.6），本次离线修复不构成对上板写路径安全的证明；
  `switch_dbg_top` 热烧导致主机失联的原因也未定位。上板仍维持“安全 EP 位流 + 禁止 reboot/配置写序列”。

**本轮产生的日志索引**：
- `sim/tl_test/run_t23.log`（T0–T23，`RESULT: PASS`）
- `sim/switch_test/run_msi_gate.log`（`solo`/`iso`/`demo`，`RESULT: PASS`）
- `../design_g1/sim/ep_tl_test/run_msi_gate.log`（`SIM_RESULT: PASS ep_tl`）
- `../design_g1/sim/dl_rx_test/run_out.txt`（`SIM_RESULT: PASS dl_rx (len/4DW-NAK/LCRC)`）
- `../design_g1/sim/dl_test/run_msi_gate.log`（`SIM_RESULT: PASS P4x`）
- `../design_g1/sim/gt_top/run_cfgrd_msi_gate.log`（`RUN_EXIT=0`）
- `../design_g1/sim/pipe_top/run_msi_gate.log`（`RUN_EXIT=0`）
- `../design_g1/sim/np_tx_test/run_after_dl.log`（PASS）
- `../design_g1/sim/dl_tx_test/tmp/simulate.log`、`../design_g1/sim/dl_fc_test/tmp/simulate.log`、
  `sim/fabric_test/tmp/simulate.log`、`sim/cfg_type1_test/tmp/simulate.log`（均 PASS）

#### 8.9.8 第二轮离线 RTL 深度复查（2026-12-17，**无任何板级操作**）

范围：延续 §8.9.7，按“暂时先不上板”的要求只做 PCIe 协议符合性、RTL 设计与仿真覆盖的离线审查与修复；
未执行 ssh、ping、JTAG 烧写、ILA dump 或任何主机/板卡操作，主机当前状态未确认。
以下结论只来自仿真日志与源码审查，不构成上板写路径安全的证明。

**本轮修复/测试台勘误**：

| 项目 | 原问题/风险 | 处理与依据 | 验证 |
|---|---|---|---|
| `dl_tx` Data 信用 | `ld_ndw` 对 4DW 头包含第 4 头 DW，直接按 `ndw` 取 `ceil` 会把 4DW 无载荷头（`ndw=1`）算作消耗 1 个 Data 信用，与接收/释放侧按载荷 DW 记账不一致 | 改为按载荷 DW 计算：`pay_ndw = (ld_hdr[5] && ld_ndw!=0) ? ld_ndw-1 : ld_ndw`，`req_cred = ceil(pay_ndw/4)`，`drain_cred` 同步；只依赖 4DW bit `hdr[5]`，4DW 无载荷头为 0，4DW+1..3DW 载荷为 1 | `np_tx_test`（4DW 无载荷/1DW/3DW 载荷）、`dl_tx_test` seq7、`dl_fc_test`/`dl_test` PASS |
| `tl_cfg` Type0 目标与 CompleterID | 原仅检查 `fn==0`，`dev!=0` 的配置请求会被误应答；Type0 UR/成功 Cpl 的 CompleterID 未统一为自身 BDF | 目标要求 `cfg_devfn==8'd0`；`self_cid={cfg_bus,8'h00}`；`is_cfg0 = req_is_cfg && !ftype[0]`，`ur_cid = is_cfg0 ? self_cid : completer_id`（Type0 Cfg 成功 Cpl 与 UR 用自身 BDF，Type1 Cfg/普通 UR 用已学到的 `completer_id`） | `ep_tl_test` T7/T8 PASS；`gt_top cfg_rd` PASS |
| `tl_cfg` UR 判定与 ByteCount | 4DW IO 未被识别；非法请求的 UR ByteCount 可能沿用 MemRd 计算 | `is_other_np` 加入 4DW IO `0x22/0x62`（保留 3DW IO `0x02/0x42` 与 Type1 Cfg 的 UR）；`ur_bc = (is_memrd && mem_req_ok) ? mem_bc : 8'h04`（非 MemRd 的 UR BC 固定 4） | `ep_tl_test` T7/T8 PASS |
| `tl_cfg`/顶层 BAR0 与 doorbell | BAR0 声明 4KB 但只实现 64B，高位偏移按 `addr[3:0]` 镜像回绕；doorbell 只比较低 4 bit，高位偏移可能误触发 MSI | 新增 `bar0_in_rng_q` 锁存 `mem_addr[11:6]==0`：越界 MemRd 仍正常 CplD 返回数据 0，越界 MemWr 丢弃且不产生 `bar0_we`/doorbell/MSI；doorbell 条件在 `tl_cfg.v`、`pcie_ep_top.v`、`ep_softcore.v` 统一为完整 10-bit `bar0_addr == 10'h00F`（且要求 `wbe==4'hF`） | `ep_tl_test` T8 PASS（`0x40/0x7C/0xFFC` 读 0、写丢弃、word15 不污染、不触发 MSI） |
| `switch_port_tl` | 未使用的组合 wire `b_ndw` 与寄存器 `bndw` 并存易误读 | 清理死 wire `b_ndw`，无功能变化 | `tl_test`/`switch_test` 三模式回归 PASS |
| `gt_top` 测试台勘误（不改 RTL） | (a) Xilinx RC BFM 默认 `COMPLETER_ID_CFG=16'h01A0`（bus=01, devfn=A0，dev≠0）只是占位值；`tl_cfg` 严格只应答 `devfn==0` 后会正确返回 UR。(b) doorbell 原地址 `32'h1111_113C` 的 BAR0 偏移为 `0x13C`，64B 门控后会正确丢弃（旧 RTL 靠 `addr[3:0]` 镜像才误触发） | (a) `tb_gt_top.v` 的 `cfg_rd` 场景发送请求前设 `RP.tx_usrapp.COMPLETER_ID_CFG = 16'h0100`（目标 01:00.0）；(b) doorbell MemWr32 地址改为 `32'h1111_103C`（word15 偏移 `0x03C`）；未改 Xilinx ref BFM | `gt_top +SCENARIO=cfg_rd` 重跑 PASS，`TX TLP=9`（含 MSI），`RUN_EXIT=0` |

**复核后排除的疑点（未改）**：
- `switch_port_tl` B 通路 `P_DEC` 使用寄存器 `bndw` 而非组合 `b_ndw`，4DW 头计数与路由无覆盖问题；
- 本地配置读写时序、A/B `tq/fq` 仲裁、`switch_fabric` 槽握手与路由、`dl_fc` 信用释放/UpdateFC/Recovery 记账、
  `dl_rx` 帧长与 4DW 头表示、`dl_top` 仲裁与 `dl_vld` 撤销、`tl_cfg` 配置 RAM/BAR0 读时序与同拍 pop+push、
  Cpl/CplD/UR 字节序、`ltssm`/`frame_enc`/`frame_dec`/`ts_chk` 未发现新的功能缺陷；
- `tl_cfg` 对 BAR0 越界 MemRd 返回 CplD 数据 0 并正常完成（不返回 UR）是有意行为，见 §4 第 20 条；
- Cpl ByteCount 无需修改（§4 第 16 条）；EP `Command` 掩码 `0x0546` 与 Type1 `0x0547` 的差异属有意边界（§4 第 22 条）。

**审查边界/未改项（如实记录）**：
- 未修改 `design_switch/src`（Gen1 v1.0 M0 快照，仅作面积参考）、`design_g2`（Gen2 v1.6 已交付）及旧目录 `design/`。
- 数据通路最大 4DW（3DW 头最大 4DW 载荷，4DW 头最大 3DW 载荷）；`DevCap` 仍报 MPS=128B；
  不支持 4DW 地址、大载荷、P2P、MSI-X、64-bit MSI；Message 仅支持 Type[4:0]=`10000`（Msg/MsgD）。
- 下行端口只到 PIPE，无 GT；`switch_only` 下 down0/down1 悬空停在 Detect。down 端口链路侧主动 NP
  （外部 EP 的 MemRd/CfgRd 等）不在 up 端口 B 通路 `b_up_fwd = b_iscpl || b_ismsg || (b_ismem && b_dat)`
  转发范围，会被静默丢弃（片内自制 EP 无 DMA、不发 NP，不影响 `switch_demo`；接外部 EP 时属使用边界）。
- `ltssm` 仍是简化实现（未实现 Compliance 分支，部分 Detect/Polling/Recovery 超时为简化值）；
  `pcie_ep_top.v` 的 `reg act_tgl = 1'b0;` 仅上电初值、无复位输入，属已知边界。
- 截至 2026-12-17 本轮结束时**未重新综合/实现**，当时 §3 面积/时序仍为 E55 基线（`switch_top` 18,381 LUT /
  19,010 FF / BRAM 3.5 / WNS +0.106 / WHS +0.031；`switch_only_top` 6,592 LUT / 6,456 FF / BRAM 0.5 /
  WNS +0.455 / WHS +0.036；`switch_dbg_top` 11,923 LUT / 12,897 FF / BRAM 40.5 / WNS +0.125）。
  该缺口已于 2026-12-18 与 2026-12-19 离线补跑，最新最终结果见 §3.1–§3.4 与 §8.9.10；`switch_dbg_top` 仍未重跑。
- **E55 配置写后主机硬挂的根因仍未定位**（§8.9.5/§8.9.6），`switch_dbg_top` 热烧导致主机失联的原因亦未闭环；
  离线仿真 PASS 不能作为真实主机写路径安全证明。上板仍维持“安全 EP 位流 + 禁止 reboot/配置写序列”。

**第二轮回归日志索引（2026-12-17）**：
> 全部日志均在对应 RTL 最终修改之后运行；仅 `gt_top` 实例化 `pcie_ep_top`，其日志在 22:41
> `pcie_ep_top.v` doorbell 同步修改之后、配合上述测试台勘误重跑。

- `../design_g1/sim/ep_tl_test/run_round2.log`：`SIM_RESULT: PASS ep_tl`（含 T7/T8）
- `../design_g1/sim/np_tx_test/run_round2.log`：`SIM_RESULT: PASS np_tx (credit gating + drain accounting)`
- `../design_g1/sim/dl_tx_test/run_round2.log`：`SIM_RESULT: PASS dl_tx_replay (timeout/NAK/cumulative-ACK/mid-replay-ACK)`
- `../design_g1/sim/dl_fc_test/run_round2.log`：`SIM_RESULT: PASS dl_fc (init/credits/updatefc-rr/recovery/infinite)`
- `../design_g1/sim/dl_rx_test/run_round2.log`：`SIM_RESULT: PASS dl_rx (len/4DW-NAK/LCRC)`
- `../design_g1/sim/dl_test/run_round2.log`：`SIM_RESULT: PASS P4x (CfgRd CplD + CfgWr Cpl + BAR0 读回 + MSI posted MemWr 全验证)`
- `../design_g1/sim/pipe_top/run_round2.log`：`SIM_RESULT: PASS link_up stable + observation done`，`RUN_EXIT=0`
- `sim/tl_test/run_round2.log`：`SW_TL_RESULT: PASS`，`RESULT: PASS`（T0–T23）
- `sim/switch_test/run_round2.log`：`MODES=solo iso demo`，`MODE solo/iso/demo: PASS`，`RESULT: PASS`
- `sim/fabric_test/run_round2.log`：`SIM_RESULT: PASS fabric (route/backpressure/throughput/fairness)`
- `sim/cfg_type1_test/run_round2.log`：`SIM_RESULT: PASS cfg_type1 (reset/wl/be/ro/range/route/rst)`
- `../design_g1/sim/gt_top/run_round2.log`：`SIM_RESULT: PASS cfg_rd: ...`，`RUN_EXIT=0`（`tx_tlp_cnt=9`）

#### 8.9.9 离线重新综合/实现（2026-12-18，**无任何板级操作**；历史记录，已由 §8.9.10 更新）

目的：把 2026-12-17 两轮离线协议/RTL 修复纳入两个交付目标的实现，刷新面积/时序/bitstream 证据；
全程未执行 ssh、ping、JTAG、ILA 或任何板级操作，FPGA 保持安全 EP 位流。

**输入快照与命令**：
- 构建输入快照：当时为 `proj/round2_snapshot.sha256`（2026-12-18 21:17，77 个 RTL/TB/约束/脚本文件的 SHA256）；
  该清单随后在第三轮修复后于 2026-12-19 00:49 重算（同 77 条，见 §8.9.10）。本次构建期间未修改 RTL。
- `switch_top`：`PCIE_WORK=...\proj\work_r2`、`SW_TOP=switch_top`、默认综合策略，`proj\run.bat impl`；
  日志 `proj/impl_round2.log`。
- `switch_only_top`：`PCIE_WORK=...\proj\work_r2_iso`、`SW_TOP=switch_only_top`、默认综合策略，
  `proj\run.bat impl`；日志 `proj/impl_round2_iso.log`。

**实现结果（均 `PROJ_RESULT: PASS impl (bitstream done)`，时序全部满足）**：

| 目标 | 综合 LUT / FF | 实现 LUT（Logic + Memory） | 实现 FF | BRAM Tile | WNS / WHS (ns) | bitstream |
|---|---:|---:|---:|---:|---|---|
| `switch_top` (demo) | 19,470 / 19,616 | **19,376**（17,914 + 1,462，93.15%） | 19,487 | 3.5 | +0.320 / +0.036 | `proj/work_r2/.../impl_1/switch_top.bit`（2,192,118 B） |
| `switch_only_top` | 9,012 / 8,410 | **6,790**（5,976 + 814，32.64%） | 6,565 | 0.5 | +0.212 / +0.049 | `proj/work_r2_iso/.../impl_1/switch_only_top.bit`（2,192,123 B） |

- 两个目标综合/实现均 0 Errors、0 Critical Warnings；DRC 0 Errors（demo 21 个 Warning、iso 16 个 Warning，
  其中 `REQP-1840` 为 RAMB18 异步控制检查告警，与 E55 同类）。TNS/THS 失败端点为 0。
- 报告：`proj/work_r2/{util_synth.rpt, util_synth_hier.rpt, util_impl.rpt, timing_impl.rpt}`，
  `proj/work_r2_iso/{util_synth.rpt, util_synth_hier.rpt, util_impl.rpt, timing_impl.rpt}`。
- `switch_dbg_top`（含 ILA，不进交付）**本轮未重跑**；§3.4 中其行仍是 E55 历史报告。

**与 E55 基线的差异（如实记录）**：
- `switch_top`：LUT 18,381 → 19,376（**+995，+5.4%**），FF 19,010 → 19,487（+477），
  WNS +0.106 → +0.320（+0.214），WHS +0.031 → +0.036，BRAM 3.5 不变。
- `switch_only_top`：LUT 6,592 → 6,790（**+198，+3.0%**），FF 6,456 → 6,565（+109），
  WNS +0.455 → +0.212（−0.243，仍为正），WHS +0.036 → +0.049，BRAM 0.5 不变。
- 差异来自此前两轮 RTL 修复（`dl_rx` 帧长/Length 校验、`dl_tx` 信用门控与按载荷 DW 记账、`dl_fc`、
  `tl_cfg` 目标 DevFn/CompleterID/UR BC/64B BAR0 门控、`switch_port_tl` 入口合法性/信用释放/4DW 头转发、
  `switch_fabric` 每输出 round-robin 等）首次进入实现，属于代码变化而非同一网表的布线随机性。
- 2026-12-18 时“3 端口全活、不含 EP”参考约 **13.0k LUT（13,018，62.6%）**（当时 §3.2），
  `switch_demo` 只有 **6.85% LUT 余量**（1,424 LUT）；2026-12-19 最终快照更新为 13,019 / 12,994 与
  6.81%（1,416 LUT），见 §8.9.10。后续如继续加功能，必须重新评估面积与布线可行性。
- 以上 bitstream 只是离线实现产物，**未上板验证**；E55 配置写后主机硬挂根因仍未闭环，
  因此仍禁止对 `switch_*` 位流做 reboot / 配置写序列或任何板级操作。

#### 8.9.10 第三轮离线修复后的最终快照综合/实现（2026-12-19，**无任何板级操作**）

目的：按最终 RTL 快照（第三轮离线修复 A1/A2、B1–B5 与低风险组合完成后）重新综合/实现两个交付目标，
刷新面积/时序/bitstream 证据。全程未执行 ssh、ping、JTAG、ILA 或任何板级操作，FPGA 保持安全 EP 位流。

**输入快照与命令**：
- 输入快照：`proj/round2_snapshot.sha256`（2026-12-19 00:49 重算，77 条 RTL/TB/约束/脚本文件；
  最终 RTL 修改时间 2026-12-18 23:34–23:38，构建/仿真期间未再修改 RTL）。
- `switch_top`：`PCIE_WORK=...\proj\work_r2`、`SW_TOP=switch_top`、默认综合策略，`proj\run.bat impl`；
  日志 `proj/impl_final.log`。
- `switch_only_top`：`PCIE_WORK=...\proj\work_r2_iso`、`SW_TOP=switch_only_top`、默认综合策略，
  `proj\run.bat impl`；日志 `proj/impl_final_iso.log`。

**最终实现结果（均 `PROJ_RESULT: PASS impl (bitstream done)`，时序全部满足）**：

| 目标 | 综合 LUT / FF | 实现 LUT（Logic + Memory） | 实现 FF | BRAM Tile | WNS / WHS (ns) | bitstream |
|---|---:|---:|---:|---:|---|---|
| `switch_top` (demo) | 19,468 / 19,626 | **19,384**（17,922 + 1,462，93.19%） | 19,497 | 3.5 | +0.138 / +0.036 | `proj/work_r2/.../impl_1/switch_top.bit`（2,192,118 B，SHA256 `d408259915c8f244fbc32fd94993bcde48dead778f043794d61b0d659ca1d874`） |
| `switch_only_top` | 9,116 / 8,437 | **6,859**（6,045 + 814，32.98%） | 6,593 | 0.5 | +0.296 / +0.036 | `proj/work_r2_iso/.../impl_1/switch_only_top.bit`（2,192,123 B，SHA256 `b9c7d82dec2d2a9388aa45d3770a61bd3c51c9bee8b99923bd13ea3a39b1e9bb`） |

- 时序：两个目标 WNS/WHS 均为正，TNS/THS = 0（失败端点数 0）；WPWS +2.870 ns、TPWS 0（失败端点数 0）
  （demo 总端点 65,457、iso 总端点 25,223；`timing_impl.rpt` 显示 `All user specified timing constraints are met.`）。
- 综合/实现日志无真实 ERROR/CRITICAL WARNING；DRC 均 0 Errors：demo 21 Warnings（`REQP-1840` RAMB18 异步控制
  检查达报告规则上限 20 条 + `CHECK-3` 报告条数上限 1 条）、iso 16 Warnings（`REQP-1840` 16 条），与 E55 同类。
- 报告：`proj/work_r2/{util_synth.rpt, util_synth_hier.rpt, util_impl.rpt, timing_impl.rpt}`，
  `proj/work_r2_iso/{util_synth.rpt, util_synth_hier.rpt, util_impl.rpt, timing_impl.rpt}`。
- `switch_dbg_top`（含 ILA，不进交付）仍未重跑；§3.4 中其行仍是 E55 历史报告。

**与上一版（2026-12-18 第二轮实现，§8.9.9）及 E55 基线的差异（如实记录）**：
- `switch_top`：相对 2026-12-18 LUT 19,376 → 19,384（+8，+0.04%），FF 19,487 → 19,497（+10），
  WNS +0.320 → +0.138（−0.182，仍为正），WHS +0.036 不变，BRAM 3.5 不变；相对 E55 18,381 → 19,384（+1,003），
  FF 19,010 → 19,497（+487），WNS +0.106 → +0.138。
- `switch_only_top`：相对 2026-12-18 LUT 6,790 → 6,859（+69，+1.0%），FF 6,565 → 6,593（+28），
  WNS +0.212 → +0.296（+0.084），WHS +0.049 → +0.036（−0.013，仍为正），BRAM 0.5 不变；相对 E55
  6,592 → 6,859（+267），FF 6,456 → 6,593（+137），WNS +0.455 → +0.296。
- 差异来自第三轮 RTL 修复：`tl_cfg` UR BC/LA、全 16 FirstBE 与 4-bit MSI pending 计数，`dl_tx` 重放定时，
  `dl_rx` 2 槽判决队列，以及 `switch_port_tl` A/B 通路 UR 与 `!link_up` 分支等进入实现（同一源码快照的
  demo/iso 均重新综合布局布线，不是旧网表数字）。
- 两种面积口径仍不同：`switch_only` 的 6,859 LUT 因下行 PIPE 无对端裁掉接收链路，不是 3 端口全活面积；
  3 端口全活、不含 EP 参考约 **13,019 LUT（62.6%）**（§3.1/§3.2），`≤ 1 万 LUT` 目标仍未达成。
  `switch_demo` LUT 余量 1,416 LUT（约 **6.81%**），`switch_only` 余约 67.02%。
- **以上仅为离线实现结果，bitstream 未上板验证**；E55 配置写后主机硬挂根因仍未闭环，
  仍禁止对 `switch_*` 位流执行冷启动 / reboot / 配置写序列或任何板级操作。
