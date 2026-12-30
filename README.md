# PCIe Gen1 x1 三端口交换机软核（XC7A35T / Verilog）

> 版本：工作区最新 RTL（含 2026-12-29 改动）· vibecoding 设计 · 公开仓库
>
> vibecoding 设计的 PCIe Gen1 (2.5 GT/s) x1 三端口交换机软核：1 个上行 GT 端口 +
> 2 个下行 PIPE 端口 + 可选 2 个片内 Gen1 EP，目标器件 Xilinx Artix-7 XC7A35T-FGG484-2。
> 不使用 Xilinx PCIe 硬核，MAC / DLL / TL 均为 Verilog RTL。

---

## 1. 最新状态（2026-12-29）

当前仓库是开发工作区 **2026-12-29** 的最新状态。相对 2026-12-19 最终快照新增：

- 上行桥仅接受 DevFn=0 的 Type 0 本地配置；指向 Primary 的 Type 1 读写返回 UR，不改变寄存器。
- 下行端口掉链时，已到达该端口、需要转发给 EP 且尚未与 DL 握手的配置请求和 MemRd 返回 UR，
  posted 写丢弃；正常 Recovery 保留待发包。
- EP 主动 MemRd 在下行端口本地返回 UR；当前版本仍不支持 DMA 读。
- 上行桥配置偏移 `0xE8` 的只读 bit 0 指示两个 4KB 窗口是否重叠；冲突时读返回 UR、写丢弃，
  重新分配后恢复转发。
- 验证进展：Icarus Verilog 离线回归通过 TL T0–T31、配置空间、交换矩阵与 `FAST_SIM=1` 的
  solo / iso / demo；`switch_port_tl` / `switch_cfg_type1` 单模块 OOC 综合通过
  （`IS_UP=0/1`，均 0 errors）。
- 发布前净版复测（2026-12-30，Vivado 2019.1 XSim）：`tl_test`（T0–T31，`SW_TL_RESULT: PASS` /
  `RESULT: PASS`）与 `switch_test`（`FAST_SIM=1`，solo / iso / demo 全部 `MODE *: PASS`、
  `RESULT: PASS`）通过；`FAST_SIM=0`、Vivado 顶层综合 / 实现尚未重跑。

**重要边界：**

- 下列 Vivado 综合 / 实现面积、时序与位流数字均为 **2026-12-19 快照**的历史结果，
  **不包含 2026-12-29 改动**；本轮改动尚未重跑 `FAST_SIM=0` 全回归，尚未重跑 Vivado 顶层实现，
  也未生成新位流。原始验证日志与构建产物未随本仓库发布。
- 板级历史记录：真实主板已验证链路到 L0、`01:00.0` config 可读以及 `0x18` 动态总线号 /
  本地 Type1 读；E54 冷启动、E55 在线写 PMCSR / Command 后主机硬挂且无内核日志，
  **写路径根因仍未定位**。在根因定位并修复前，**禁止对任何 `switch_*` 位流执行冷启动、
  reboot 或配置写序列**，FPGA 保持安全 EP 位流。
- 2026-12-19 快照历史实现结果：`switch_top`（demo）19,384 LUT / 19,497 FF / 3.5 BRAM /
  WNS +0.138 ns / WHS +0.036 ns；`switch_only_top`（iso）6,859 LUT / 6,593 FF / 0.5 BRAM /
  WNS +0.296 ns / WHS +0.036 ns。3 端口全活（不含 EP）约 13.0k LUT，
  **仍超过 10k LUT 目标**。
- 完整验证矩阵、使用边界与未完成项见
  [`design_switch/docs/03_verification_and_board.md`](design_switch/docs/03_verification_and_board.md)。

## 2. 架构

```
Host RC ──GT── up(Type1 学习 bus1) ── fabric ── down0(bus2/3) ── EP0(bus3 10EE:8010)
                                             └─ down1(bus2/4) ── EP1(bus4 10EE:8011)
# 括号内为真实主机把 Primary 分配为 1 时的值；TB 旧拓扑 Primary=0 时为 0/1/2/3
```

| 构建目标 | 顶层 | `switch_core` | 用途 |
|---|---|---|---|
| `switch_only` | `design_switch/rtl/top/switch_only_top.v` | `WITH_EP=0` | 交换机自身：上行枚举 + Type1 + 窗口寄存器（下行 PIPE 无对端） |
| `switch_demo` | `design_switch/rtl/top/switch_top.v` | `WITH_EP=1` | 交换机 + 2 个片内 EP 联调（枚举、跨端口读写、MSI） |
| `switch_dbg_top` | `design_switch/rtl/dbg/switch_dbg_top.v` | `WITH_EP=0` + ILA | 仅 `SW_DBG=1` 调试，不进交付 |

- 交换矩阵：Type1 桥 + 主机通过 `0x18` 动态分配总线号 + 4KB 地址窗口路由 +
  配置请求改写/转发 + 本地 UR；每个输出独立 round-robin 仲裁。
- 共享 EP RTL（Gen1 v1.1-L）位于 `design_g1/src/`；`design_switch/rtl/` 为交换机端口、
  矩阵、Type1 配置、EP 封装与顶层。
- 单一 `pipe_clk` 时钟域（Gen1 125 MHz），无异步 CDC（GT 内部除外）。

## 3. 目录结构

```
.
├─ design_switch/
│  ├─ README.md                    最新改动、历史结果表与使用边界
│  ├─ rtl/
│  │  ├─ port/switch_port_tl.v     端口事务层（A/B 通路、本地配置、UR/转发）
│  │  ├─ tl/switch_cfg_type1.v     Type1 配置空间 + 4KB 窗口寄存器
│  │  ├─ fabric/switch_fabric.v    3×3 交换矩阵 + round-robin
│  │  ├─ ep/ep_softcore.v          片内 EP 封装（复用 design_g1/src）
│  │  ├─ top/switch_core.v         3 端口 + 2 EP 主体（WITH_EP 可选）
│  │  ├─ top/switch_top.v          demo 顶层（WITH_EP=1）
│  │  ├─ top/switch_only_top.v     switch_only 顶层（WITH_EP=0）
│  │  └─ dbg/switch_dbg_top.v      调试顶层（SW_DBG=1，不进交付）
│  ├─ constraints/switch_a35t.xdc
│  ├─ proj/                        make_proj.tcl、run.bat（Vivado 2019.1 工程/综合/实现）
│  ├─ docs/                        01 资源与速率规划 / 02 架构 / 03 验证与使用边界
│  └─ sim/
│     ├─ tl_test/                  TL 级单测（T0–T31）
│     ├─ switch_test/              RC stub ↔ switch_core ↔ EP（solo/iso/demo）
│     ├─ cfg_type1_test/           Type1 配置空间单测
│     └─ fabric_test/              交换矩阵单测
└─ design_g1/
   ├─ README.md                    v1.1-L EP RTL 说明与使用边界
   ├─ src/                         共享 Gen1 EP RTL（无 Xilinx PCIe 硬核）
   └─ sim/                         dl_test / dl_rx_test / dl_tx_test / ep_tl_test / dl_fc_test / np_tx_test
```

## 4. 复现

```powershell
$env:XILINX_VIVADO='C:\Xilinx\Vivado\2019.1'

# TL 级单测（T0–T31）
.\design_switch\sim\tl_test\run.bat

# 全栈链路 + 端到端（solo + iso + demo，全部 PASS 才 RESULT: PASS）
.\design_switch\sim\switch_test\run.bat
# 上板同款定时参数（较慢）
$env:SW_FAST_SIM='0'; .\design_switch\sim\switch_test\run.bat
# 只跑子集
$env:SW_MODES='solo'; .\design_switch\sim\switch_test\run.bat

# 配置空间 / 交换矩阵单测
vivado -mode batch -nojournal -nolog -source .\design_switch\sim\cfg_type1_test\tcl\run.tcl
vivado -mode batch -nojournal -nolog -source .\design_switch\sim\fabric_test\tcl\run.tcl

# 共享 EP 模块级回归
vivado -mode batch -nojournal -nolog -source .\design_g1\sim\dl_test\tcl\run.tcl
vivado -mode batch -nojournal -nolog -source .\design_g1\sim\dl_rx_test\tcl\run.tcl
vivado -mode batch -nojournal -nolog -source .\design_g1\sim\ep_tl_test\tcl\run.tcl
vivado -mode batch -nojournal -nolog -source .\design_g1\sim\np_tx_test\tcl\run.tcl
vivado -mode batch -nojournal -nolog -source .\design_g1\sim\dl_tx_test\tcl\run.tcl
vivado -mode batch -nojournal -nolog -source .\design_g1\sim\dl_fc_test\tcl\run.tcl

# 综合 / 实现（两个构建目标输出目录分开）
$env:SW_TOP='switch_only_top'; $env:PCIE_WORK="$PWD\design_switch\proj\work_iso"
.\design_switch\proj\run.bat impl
$env:SW_TOP='switch_top'; $env:PCIE_WORK="$PWD\design_switch\proj\work_demo"
.\design_switch\proj\run.bat impl
```

> `proj\run.bat` 调用 `vivado -mode batch -source make_proj.tcl -tclargs %*`；
> `impl` 会执行综合 / 实现 / 写 bitstream。执行前请先阅读使用边界。
> 脚本默认 Vivado 路径已脱敏为 `C:\Xilinx\Vivado\2019.1`，可用 `XILINX_VIVADO` 环境变量覆盖。

## 5. 使用边界（摘要）

- 最大载荷 4DW（16B）；不支持 4DW 地址 / 大载荷 / P2P；下行只到 PIPE（本板没有第二路 GT）；
  `DevCap` 仍上报 MPS=128B。
- MSI 仅支持 32-bit 布局；不支持 MSI-X / 64-bit MSI；doorbell 仅 BAR0 offset `0x3C` 全字写触发。
- EP BAR0 声明 4KB，但演示寄存器仅 64B（`0x40..0xFFC` 读 0 / 写丢弃）。
- `switch_only` 的 6,859 LUT 不是三端口全活面积（下行 PIPE 无对端时接收逻辑被折叠）；
  3 端口全活约 13.0k LUT，尚未达到 10k LUT 目标。
- 本仓库为实验 / 原型性质，非 Xilinx / PCI-SIG 官方 IP，不提供质量 / 适销性 / 特定用途担保。
- **禁止**在真实主机上对集成根端口执行热移除（`echo 1 > .../remove`），
  或对根因未定位的 `switch_*` 位流执行配置写 / reboot。

完整边界与历史验证记录见 `design_switch/docs/03_verification_and_board.md`。

## 6. 发布范围与许可

本仓库是开发工作区的净版副本，**未包含**：

- Vivado / XSim 构建产物（`work*`、`tmp`、`*.bit`、`*.ltx`、`*.dcp`、`*.rpt`、日志、`*.wdb` 等）；
- 板级原始日志、ILA 抓取数据（CSV / VCD）与调试脚本；
- `design_switch/src`（2026-12-10 M0 单端口参考快照，不参与 switch 构建）；
- `design_g1` 中与 switch 无关的 `gt_top` / `pipe_top` 回归、独立工程脚本与文档；
- 原工作区的其它目录（`design/`、`design_g2/`、`archive/`、`ref/` 等）。

第三方 / 许可说明：

- `design_g1/src/phy/pipe_wrapper.v` 为 Xilinx Vivado 生成的 PIPE wrapper，受 Vivado 2019.1 EULA 约束；
- `design_g1/src/phy/pipe_clock.v` 头部保留 CERN-OHL-P 许可与原作者版权（regymm，参考 usdr-fpga）；
- 其余为本项目 vibecoding 设计代码；项目整体许可证待项目所有者确定。

## 7. 文档索引

| 文档 | 内容 |
|---|---|
| `design_switch/README.md` | 最新改动、历史结果表、复现命令与一句话结论 |
| `design_switch/docs/01_resource_and_rate_plan.md` | 资源 / 速率规划、单端口成本模型与 Go/No-Go 判据 |
| `design_switch/docs/02_architecture.md` | 拓扑、总线号、端口 / 矩阵接口、双 FSM 与路由细节 |
| `design_switch/docs/03_verification_and_board.md` | 验证矩阵、历史实现数字、使用边界、上板记录与未完成项 |
| `design_g1/README.md` | 共享 Gen1 EP（v1.1-L）说明与使用边界 |
