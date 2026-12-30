# design_switch

## 当前 RTL 相对 2026-12-19 快照的变更

- 上行桥仅接受 DevFn 为 0 的 Type 0 本地配置。指向 Primary 的 Type 1 读写返回 UR，不改变寄存器。
- 下行端口掉链时，已到达该端口、需要转发给 EP 且尚未与 DL 握手的配置请求和 MemRd 返回 UR，posted 写丢弃。正常 Recovery 保留待发包。覆盖范围见 [端口架构](docs/02_architecture.md)。
- EP 主动 MemRd 在下行端口本地返回 UR。当前版本仍不支持 DMA 读。
- 上行桥配置偏移 `0xE8` 的只读 bit 0 指示两个 4KB 窗口是否重叠。冲突时读返回 UR，写丢弃，重新分配后恢复转发。
- Icarus Verilog 离线回归通过 TL T0–T31、配置空间、交换矩阵和 FAST_SIM=1 的 solo / iso / demo。下方历史实现结果和位流均未包含本轮变更，E55 板级写挂起仍待查。

## 历史快照

vibecoding 设计的 PCIe **Gen1 x1 三端口交换机**（1 个上行 GT 端口 + 2 个下行 PIPE 端口 + 2 个片内 Gen1 EP）。

> **状态（2026-12-19，最终 RTL 快照离线重新综合/实现；未做板级操作）**：RTL 完成，按调试顺序拆成**两个构建目标**：
> `switch_only`（只有交换机，下行无对端）与 `switch_demo`（+2 个片内 EP）。
> 三轮离线复查补齐了 PCIe 协议符合性/仿真覆盖：
> 第一轮：DL 帧长与 Length 一致性、TL 请求合法性、信用释放与重放超时、fabric 每输出 round-robin、32-bit MSI 能力布局统一；
> 第二轮：`dl_tx` 4DW 无载荷头 Data 信用记账、`tl_cfg` 配置目标 DevFn/CompleterID（devfn!=0 回 UR，
> CompleterID=自身 BDF）、4DW IO 回 UR、BAR0 仅 64B 寄存器（≥64B 读 0/写丢弃，不再按 64B 镜像，
> doorbell 精确 offset `0x3C`）；
> 第三轮（2026-12-19）：A1/A2 UR MemRd 仅 1DW 按 FirstBE 填 BC/LA（Length>1DW 与非 MemRd 固定 BC=4/LA=0）、
> B1 全 16 种 Mem FirstBE（含非连续与 `0000`）、B2/B3 重放定时 `REPLAY_TO=512` 拍（1024 ST = 4.096µs，
> 落在 Spec 2.0 Table 3-4 MPS=128B x1 窗口 711..1422 ST 内）且按末符号计时/重放首帧末符号重启/
> Recovery 冻结/ACK 重启、B4 MSI 4-bit 饱和 pending 计数（上限 15）、B5 `dl_rx` 2 槽判决队列
> （两槽满且无弹出时保留旧队列、新判决丢弃，重发可补发 ACK）、低风险组合（B 通路 `b_local` 优先于
> `!link_up`，`!link_up` 时仅 Cfg/MemRd 回 UR、其余丢弃）；`dl_fc` 仅注释修正，RTL 逻辑不变。
> 仿真：`tl_test` T0–T23 + T24/T25a–f 全 PASS（最新 `run_pre.log`），`dl_tx_test`/`dl_rx_test`/`ep_tl_test`
> 第三轮扩展与其余全量回归均 PASS，`switch_test` 三种模式（solo / iso / demo）全部 PASS。
> 2026-12-19 已把三轮修复纳入 `switch_top` 与 `switch_only_top` 的最终 RTL 快照离线重新综合/实现：
> demo 19,384 LUT（93.19%）/ WNS +0.138 / WHS +0.036，iso 6,859 LUT（32.98%）/ WNS +0.296 / WHS +0.036，
> 均时序收敛并出 bitstream；**仍未做任何板级操作**。
> **上板进展**：真实主板上已证实链路 L0（2.5 GT/s ×1）、`01:00.0` config 可读、
> `0x18` 动态总线号、down0 本地 Type1 读、无链路回 UR（E54 12-15 22:14 / E55 12-16 08:36）。
> **但配置写路径仍不安全**：E54 冷启动、E55 在线写 PMCSR/Command 之后主机硬挂，且没有内核日志（见 §8.9）；
> 根因定位前禁止 reboot / 配置写序列，FPGA 保持安全 EP 位流。
> 1 小时压力测试、demo 上板、EP0/EP1 枚举、BAR0 读写与 MSI 均**未执行**。
> 证据与使用边界见 [`docs/03_verification_and_board.md`](docs/03_verification_and_board.md)（§2.5、§2.6、§8.9.7、§8.9.8、§8.9.9、§8.9.10）。

## 结构

- upstream：GT PHY（`gt_glue`），Gen1 2.5GT/s x1，16-bit @125MHz
- downstream ×2：只到 PIPE 边界；`WITH_EP=1` 时片内直连 Gen1 EP，`WITH_EP=0` 时 PIPE 外露
- EP 只有一份源码（`rtl/ep/ep_softcore.v`），片内 / 仿真外部器件 / 单 EP 板级三种摆法共用
- 交换矩阵：Type1 桥 + 主机通过 `0x18` 动态分配总线号 + 4KB 地址窗口路由 + 配置请求改写/转发
  + 本地 UR；每个输出独立 round-robin 仲裁（每 2 拍 1 TLP）
- 单一 `pipe_clk` 时钟域，无异步 CDC（GT 内部除外）

```
Host RC ──GT── up(Type1 学习 bus1) ── fabric ── down0(bus2/3) ── EP0(bus3 10EE:8010)
                                             └─ down1(bus2/4) ── EP1(bus4 10EE:8011)
# 括号内为真实主机把 Primary 分配为 1 时的值；TB 旧拓扑 Primary=0 时为 0/1/2/3
```

| 构建目标 | 顶层 | `switch_core` | 用途 |
|---|---|---|---|
| `switch_only` | `rtl/top/switch_only_top.v` | `WITH_EP=0` | 先调交换机自身：上行枚举 + Type1 + 窗口寄存器 |
| `switch_demo` | `rtl/top/switch_top.v` | `WITH_EP=1` | 再接 EP 联调：2 个 EP 枚举、跨端口读写、MSI |

## 实测结果（本仓库内可复现）

| 项 | 结果 |
|---|---|
| TL 级单测 | T0–T23（24 项）+ 第三轮 T24/T25a–f 全 PASS（最新 `sim/tl_test/run_pre.log`）；含 E55 复位/PMCSR/写掩码/devfn 过滤、信用释放、CplD/CfgWr 字段、背靠背、8 深反压、非法 Length/4DW、Msg/MsgD 路由、A 通路全 16 FirstBE MemRd UR BC/LA、三端口可控 `link_up` 本地配置/UR/丢弃边界 |
| 离线复查单测 | `design_g1/sim/dl_rx_test` PASS（帧长/4DW/NAK/LCRC/B5 2 槽判决队列）、`ep_tl_test` PASS（协议/MSI/字节写；第三轮全 16 FirstBE 与 MSI pending 背压/禁能竞态）、`dl_tx_test` PASS（timeout/NAK/cumulative-ACK/mid-replay-ACK/REPLAY_TIMER，第三轮 T8–T11 定时/冻结/重启）、`dl_fc_test`/`np_tx_test`/`fabric_test`/`cfg_type1_test` PASS |
| 仿真三种模式（solo/iso/demo） | 全部 PASS，`RESULT: PASS`（最新 `sim/switch_test/run_pre.log`，2026-12-19 最终快照） |
| solo：上行 L0 / 下行不假 link up | `SW_SOLO_LINK: PASS`（up L0 @1,307 clk，down 停在 Detect） |
| iso（交换机 + 外部 EP）/ demo（片内 EP） | 5 条链路 L0 @1,309 clk + 完整 E2E（枚举/读写/UR/MSI，32-bit MSI 布局） |
| 上板参数（FAST_SIM=0）复测 | E55 阶段：L0 @12.07 ms、E2E @12.38 ms，PASS；最终快照未重跑 FAST_SIM=0 |
| 资源：`switch_demo`（2026-12-19 最终快照离线实现） | 17,922 LUT(Logic)+1,462(Memory)=19,384（93.19%）、FF 19,497、BRAM 3.5、WNS +0.138 / WHS +0.036 |
| 资源：`switch_only`（2026-12-19 最终快照离线实现） | 6,045 LUT(Logic)+814(Memory)=6,859（32.98%）、FF 6,593、BRAM 0.5、WNS +0.296 / WHS +0.036 |
| 资源：`switch_dbg_top`（E55 历史，未重跑） | 11,923 LUT、12,897 FF、BRAM 40.5 tile、WNS +0.125 / WHS +0.033；暂停使用，不进交付 |
| bitstream（历史，未随仓库发布） | `proj/work_r2/.../impl_1/switch_top.bit`（2,192,118 B）、`proj/work_r2_iso/.../impl_1/switch_only_top.bit`（2,192,123 B） |
| 上板：配置**读** | 通过（E54/E55 热测，`01:00.0` 首字节可读、`05:00.0` 读到 down0 Type1） |
| 上板：配置**写** | **失败**：E54 冷启动挂死、E55 写 PMCSR 后硬挂，根因未定位（§8.9） |
| 离线协议/RTL 复查（2026-12-17 两轮 + 2026-12-19 第三轮） | 已完成并留存 PASS 日志（第二、三轮对应单测 `tmp/simulate.log` 与 `run_pre.log`）；**未做任何板级操作**（§2.5/§2.6/§8.9.7/§8.9.8/§8.9.10） |
| 离线重新综合/实现（2026-12-19 最终快照） | 已完成：`switch_top` 19,384 LUT / WNS +0.138，`switch_only_top` 6,859 LUT / WNS +0.296，均出 bitstream；**未做任何板级操作**（§8.9.10） |

> `switch_only` 的 6,859 LUT **不是**"3 端口全活"的面积：下行 PIPE 无对端时接收链路被常量折叠。
> 3 端口全活约 13,019 LUT（`u_core − 2×EP` 为 12,994；2026-12-19 分层报告推算，62.6%），
> **"3 端口 ≤1 万 LUT" 的目标尚未达成**，见验证报告 §3.1/§3.2/§3.4。
> 面积选项（`AreaOptimized_high`，E55 时期实验）可到 17,181 LUT（82.6%），但 WNS 只剩 +0.001 ns，不作为交付镜像；
> 2026-12-18 / 12-19 未重跑该路线。
> 历史对照：E55 基线 demo 18,381 / iso 6,592；2026-12-18 第二轮实现 demo 19,376 / iso 6,790（§8.9.9）。

## 先读

- [`docs/01_resource_and_rate_plan.md`](docs/01_resource_and_rate_plan.md)
  两个实测基线、单端口成本模型、Gen1/Gen2 取舍、方案对比与 Go/No-Go 判据。
- [`docs/02_architecture.md`](docs/02_architecture.md)
  拓扑、总线号、端口/矩阵接口、双 FSM 设计、M1 任务清单。
- [`docs/03_verification_and_board.md`](docs/03_verification_and_board.md)
  验证矩阵、综合/实现数字、**使用边界**、上板步骤与未完成项。

> 注意：本目录下的 `src/` 与 `proj/m0/` 是 2026-12-10 的 **M0 单端口面积校准快照**
> （Gen1 v1.0 RTL 的拷贝），**不是 switch 源码，也不参与构建**。
> switch 的唯一源码基线是 `rtl/` + `../design_g1/src`（v1.1-L）。

## 复现

```powershell
$env:XILINX_VIVADO='C:\Xilinx\Vivado\2019.1'
design_switch\sim\tl_test\run.bat
design_switch\sim\switch_test\run.bat        # solo + iso + demo 三种模式，全 PASS 才 RESULT: PASS
vivado -mode batch -nojournal -nolog -source design_g1\sim\dl_rx_test\tcl\run.tcl
vivado -mode batch -nojournal -nolog -source design_g1\sim\ep_tl_test\tcl\run.tcl
vivado -mode batch -nojournal -nolog -source design_g1\sim\dl_tx_test\tcl\run.tcl
vivado -mode batch -nojournal -nolog -source design_g1\sim\dl_test\tcl\run.tcl

# 两个构建目标（输出目录分开，不要互相覆盖；当前最终证据目录 work_r2_iso / work_r2，2026-12-19 离线重跑）
$env:SW_TOP='switch_only_top'; $env:PCIE_WORK='...\design_switch\proj\work_r2_iso'
design_switch\proj\run.bat impl
$env:SW_TOP='switch_top';      $env:PCIE_WORK='...\design_switch\proj\work_r2'
design_switch\proj\run.bat impl
```

## 一句话结论

- 交换机主体（1 GT 上行 + 2 PIPE 下行）与"交换机 + 2 EP"两种镜像都**实现并收敛 125MHz**
  （2026-12-19 最终快照离线重跑：demo WNS +0.138、面积余量约 6.81%；iso WNS +0.296，
  但 iso 下行接收被裁，不能当作 3 端口全活面积）。
- 真实主板已证实：物理链路、8b/10b、LTSSM 到 L0、DLL 与流控初始化正常（ILA 抓取），
  并且 `01:00.0` config 可读、`0x18` 动态总线号/本地 Type1 读成立（E54/E55 热测）。
  （注：以上上板结论与 E54/E55 历史故障均为 2026-12-16 之前的记录；2026-12-17～19 三轮离线修复未执行任何板级操作。）
- **配置写路径仍未过关**：E54 冷启动、E55 在线写 PMCSR/Command 后主机硬挂且无 panic 日志；
  在 ILA 取证定位前，只做读通路验证，禁止 reboot 与写序列，FPGA 保持安全 EP 位流。
- 下行只到 PIPE，本板没有第二路 GT，接不了外部真实 EP；数据通路载荷上限 4DW（16B）
  （4DW 头 TLP 载荷 ≤3DW），不支持 4DW 地址/大载荷/P2P；`DevCap` 仍报 MPS=128B。
- MSI 只支持 32-bit 布局（`0x50` MsgCtrl bit23=0、`0x54` MsgAddrLo、`0x58` MsgData、`0x5C` RO 0），
  不支持 MSI-X/64-bit MSI；doorbell 仅 BAR0 offset `0x3C` 全字写触发；Msg 仅支持 Type=10000。
- EP BAR0 声明 4KB 但演示寄存器仅 64B：offset `0x40..0xFFC` 读 0/写丢弃（不再按 64B 镜像），
  `0x7C/0xFC/...` 不会误触发 doorbell；down 端口链路侧主动 NP（如外部 EP 的 MemRd）不在 up
  端口 B 通路转发范围（片内 EP 无 DMA 不受影响）。
- 面积目标未达成：3 端口全活约 13.0k LUT（>1 万），demo 镜像 19.4k（余量约 6.81%）。
- 距离"可交付"还差：写路径硬挂根因、EP0/EP1 上板枚举、BAR0 读写与 MSI、1 小时压力测试；
  2026-12-19 最终快照的重新综合/实现仅为离线结果，未上板验证（E55 根因未闭环）。
