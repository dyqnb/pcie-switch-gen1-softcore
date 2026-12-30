# design_switch 资源与速率方案评估

版本：v0.2（2026-12-10，按 Gen1 v1.0 实测重算）
基线：`design_g2` v1.6（Gen2）+ `archive/pcie_ep_gen1_v1.0`（Gen1）
器件：XC7A35T-FGG484（20800 LUT / 41600 FF / 50×RAMB36 / 90 DSP / 4 GTP，板级仅 1 lane 出到金手指）

> v0.1 的错误：拿 Gen2 v1.6（含 DMA/4KB）的 7643 LUT/端口当模型，得出"3 端口放不下"。
> 实测 Gen1 v1.0 的 EP 只有 **3058 LUT**，Gen2 的膨胀主要来自 32-bit 数据通路和 DMA，
> 不是"每个端口都要 7.6k"。本版全部按 Gen1 实测重算。

---

## 0. 结论（先看这里）

1. **1 up + 2 down 全 Gen1，交换本身约 10.2k LUT（49%）** —— "1 万 LUT 以内"基本成立，
   前提是三个端口都走 **16-bit PIPE @125MHz**，而不是 Gen2 的 32-bit 通路。
2. **挂 2 个 Gen1 demo EP 也装得下**：3 端口 + 2 EP ≈ **16.3k（78%）**。
   两个 Gen1 EP 确实只要 **6116 LUT**（3058×2），和你记的"5000 多"一致。
3. **upstream 用 Gen2、downstream 用 Gen1 是可行且更划算的形态**：
   up Gen2 + 2 down Gen1 + 1 EP ≈ **16.4k（79%）**；
   挂 2 个 EP 则 ≈ **19.4k（93%）**，把 upstream 的 DMA/4KB 裁掉（Gen2-lean）可降到 **~17.6k（85%）**。
4. **全 Gen2 三端口不行**（≈22.6k，109%），但**根本不需要**：down 端口只到 PIPE 接 Gen1 EP。
5. **125MHz 时序是真正的风险**，不是 LUT：
   Gen1（16-bit）在 -1 器件 21.65% 利用率下 WNS +0.099；
   Gen2（32-bit）在 -2 器件 49% 利用率下 WNS 只有 +0.016。多端口后要重点保 Gen2 上行那一个端口。

---

## 1. 两个实测基线

### 1.1 Gen1 v1.0（16-bit PIPE @125MHz，-1 器件，routed）

来源：`archive/pcie_ep_gen1_v1.0_20261204/release/util_impl.rpt` +
对同目录 `pcie_ep_top_routed.dcp` 重跑 `report_utilization -hierarchical`。

| 实例 | LUT | FF | RAMB36 | 说明 |
|---|---:|---:|---:|---|
| pcie_ep_top（含 ILA） | 4503 | 6373 | 14 | 21.65% LUT |
| u_ila | 967 | 1944 | 14 | 调试 |
| dbg_hub | 478 | 727 | 0 | 调试 |
| **去调试合计** | **3058** | **3702** | **0.5** | **14.7% LUT** |
| ├ u_mac | 2389 | 1880 | 0.5 | |
| │ ├ dl_rx | 472 | 732 | 0 | 简单 2 字节/拍流水 |
| │ ├ dl_tx | 640 | 557 | 0.5 | 重传缓冲 72×16 = 144B |
| │ ├ frame_dec | 662 | 148 | 0 | |
| │ ├ dl_fc | 223 | 226 | 0 | |
| │ ├ ltssm | 269 | 65 | 0 | 仅 Gen1 |
| │ └ frame_enc / ts_chk | 94 | 142 | 0 | |
| ├ u_tl（tl_cfg + tl_bar0） | 573 | 1691 | 0 | 无 DMA |
| ├ u_phy（GT+PIPE） | 44 | 93 | 0 | |
| └ 顶层胶合 | 52 | 38 | 0 | |

时序：**WNS +0.099 / WHS +0.032 / WPWS +2.667**，125MHz，**-1 速度等级**。

### 1.2 Gen2 v1.6（32-bit PIPE @125MHz，-2 器件，routed）

| 实例 | LUT | FF | RAMB36 |
|---|---:|---:|---:|
| pcie_ep_top（含 ILA） | 10217 | 11960 | 23.5 |
| u_ila + dbg_hub | 1580 | 3126 | 23 |
| **去调试合计** | **8637** | **8834** | **0.5** |
| ├ u_mac | 5271 | 4025 | 0.5 |
| │ ├ dl_rx | 2422 | 1447 | 0 |
| │ ├ dl_tx | 1462 | 1744 | 0.5 |
| │ └ 其余 | 1387 | 834 | 0 |
| ├ u_tl（含 DMA/环回） | 2372 | 4386 | 0 |
| └ u_phy + bar0 + 顶层 | 994 | 423 | 0 |

时序：**WNS +0.016 / WHS +0.048 / WPWS 0.970**，125MHz。

### 1.3 为什么差 2.5 倍

| 原因 | Gen1 v1.0 | Gen2 v1.6 | 影响 |
|---|---|---|---|
| PIPE 位宽 | 16-bit（2 字节/拍） | 32-bit（4 字节/拍） | 帧解码/重组并行度翻倍：`dl_rx` 472→2422 |
| 载荷能力 | 36B 槽位 | 4KB 拼接 + DMA FIFO（E62/E63） | `dl_rx`/`dl_tx` 大幅膨胀 |
| TL 功能 | Type0 + BAR0 | Type0 + MSI + BAR1 + DMA 环回 | `tl` 573→2372 |
| 重传缓冲 | 144B | 640B | `dl_tx` 640→1462 |

> **对 switch 的含义**：交换端口不需要 DMA/4KB，也不需要 MSI。
> 所以端口成本应贴近 Gen1 的 2389，而不是 Gen2 的 5271。

---

## 2. 单端口成本模型

一个 switch 端口 = **PIPE 边界以内的 MAC** + **本端口的 Type1 桥 TL**。

| 端口类型 | MAC | 端口 TL（Type1） | 合计 | 依据 |
|---|---:|---:|---:|---|
| **Gen1 16-bit** | 2389 | 550–700 | **2.9k–3.1k** | 实测 Gen1（tl_cfg 541） |
| Gen2-lean 32-bit（无 DMA/4KB） | 3400–4000 | 600–800 | **4.0k–4.8k** | 估算，需 M0 实测 |
| Gen2-full（v1.6 原样） | 5271 | 1000–2372 | **6.3k–7.6k** | 实测 |

可共享（只算一份）：

| 项 | LUT | 说明 |
|---|---:|---|
| 交换矩阵（译码/路由/仲裁/队列） | 700–1200 | 3 端口共用 |
| GT + PIPE（仅 upstream） | 44 | downstream 只到 PIPE |
| 顶层胶合 / 复位 / 时钟 | 150–250 | |
| 速率匹配 FIFO（up Gen2 时） | 200–300 | 62.5↔125MHz，仅 2.5G 档需要 |

EP 增量（与 switch 同片、共用顶层）：

| EP 类型 | LUT | 依据 |
|---|---:|---|
| Gen1 demo EP（现有） | **3058** | 实测 |
| Gen1 EP 精简（去 BAR0 环回） | ~2900 | 估 |
| Gen2 EP（v1.6） | 7884 | 实测（去顶层） |

---

## 3. 方案对比（LUT，Gen1 端口按 3000 计）

统一口径：**GT(44) + 顶层(200) + 交换矩阵(1000) = 1244 LUT 只算一次**。
端口：Gen1 = 2389(MAC)+600(TL) ≈ 3000；Gen2-full = 5271+800 ≈ 6100；Gen2-lean ≈ 4300。
EP：Gen1 = 3058。

| 方案 | 构成 | 总计 | 占比 | 结论 |
|---|---|---:|---:|---|
| **A 全 Gen1 3 端口（光板）** | 3×3000+1244 | **10.2k** | **49%** | ✓ 正好 1 万 |
| **B 全 Gen1 3 端口 + 1 EP** | A+3058 | **13.3k** | **64%** | ✓ |
| **C 全 Gen1 3 端口 + 2 EP** | A+6116 | **16.3k** | **78%** | ✓ **全 Gen1 上板推荐** |
| **D up Gen2-full + 2 Gen1 + 1 EP** | 6100+2×3000+1244+3058 | **16.4k** | **79%** | ✓ |
| **E up Gen2-full + 2 Gen1 + 2 EP** | 6100+6000+1244+6116 | **19.4k** | **93%** | △ 偏紧 |
| **F up Gen2-lean + 2 Gen1 + 2 EP** | 4300+6000+1244+6116 | **17.6k** | **85%** | ✓ **Gen2 上板推荐** |
| G 全 Gen2 3 端口 + 1 EP | 3×6100+1244+3058 | 22.6k | 109% | ✗ |

> **结论**：
> - 你要的"1up2down 在 1 万 LUT 内"：**全 Gen1 = 10.2k，成立**。
> - 挂 2 个 Gen1 EP：**16.3k（78%），成立**（2 个 EP 只要 6116，和你记的"5000 多"一致）。
> - 上行要 Gen2 且挂 2 个 EP：**17.6–19.4k（85–93%）**，能装但偏紧，建议先把 Gen2 上行做成 lean。
> - 全 Gen2 三端口：**109%，不做**（也没必要，down 只到 PIPE 接 Gen1）。

---

## 4. Gen1 / Gen2 的真实差异

| 维度 | Gen1 16-bit | Gen2 32-bit | 说明 |
|---|---|---|---|
| PIPE 位宽 | 16-bit | 32-bit | 决定 LUT |
| USRCLK | 125MHz | 125MHz（5G）/ 62.5MHz（2.5G） | Gen1 和 Gen2-5G 同频 |
| 单端口 LUT | ~3.0k | ~6.3–7.6k | 2.1–2.5× |
| 125MHz 时序 | -1 器件 WNS +0.099 | -2 器件 WNS +0.016 | **Gen2 是唯一时序风险点** |
| 变频 FSM | 不需要 | Recovery.Speed + DRP | ~200 LUT |
| 混速 CDC | — | up 2.5G 时 62.5↔125 | 1 个速率匹配 FIFO |

**关键观察**：Gen1（16-bit）和 Gen2-5G（32-bit）的 USRCLK **都是 125MHz**。
所以正常情况下全网可以单时钟域；只有 upstream 回落到 2.5G 时才需要 62.5↔125 的速率匹配 FIFO。

---

## 5. 推荐路线

### 目标形态（方案 F，已确认代码策略：复制到 `design_switch/src` 再改）
- **upstream**：GT PHY，Gen2 32-bit @125MHz（5G），回落 2.5G 时经速率匹配 FIFO。
- **downstream ×2**：Gen1 16-bit @125MHz，只到 PIPE，接 Gen1 demo EP。
- **交换矩阵**：Type1 桥 + 固定总线号 + 地址窗口路由 + 配置转发（Type1→Type0），125MHz 单域。
- **上板**：2 个 Gen1 EP 分别接 down0/down1（≈78%）；上行换 Gen2 后若只挂 1 个 EP 仍约 79%。

### 分期

| 期 | 内容 | LUT 目标 | 验收 |
|---|---|---:|---|
| **M0 校准** | 用 Gen1 v1.0 的 MAC + 新 Type1 TL 综合一个端口，实测 | ≤3.2k | 单端口 ≤3.2k 才继续 |
| **M1 全 Gen1** | 3 端口 + 2 个 Gen1 EP，125MHz 单域；仿真 | ~16.3k（78%） | 两个 EP 都能枚举，跨端口 MemWr/Cpl 正确 |
| **M2 全 Gen1 上板** | 同上，接 2 个 Gen1 EP | ≤80% | host 枚举 switch + 2 EP，down0/down1 都通 |
| **M3 上行 Gen2** | upstream 换 Gen2 MAC（先 lean），加速率匹配 FIFO | ≤85% | 5G 上行 + 2.5G down 同时稳定，WNS ≥0 |

### 判据（Go / No-Go）
- M0 单端口 > 3.2k → 检查 tl_cfg 是否误复制了 DMA/MSI。
- M1 综合 > 17k → 先砍 EP 的 BAR0 环回，再砍 Gen2 变频分支。
- M3 125MHz WNS < 0 → 把 upstream 换成 Gen2-lean（去 DMA/4KB），或退回全 Gen1。

### 不推荐
- 全 Gen2 三端口（111%）。
- 原样复制 Gen2 v1.6 的 MAC+TL 当端口（7.6k/端口）。

---

## 6. switch 最小功能集（M1 范围）

1. **配置空间**
   - upstream：Type1 桥头（Primary/Secondary/Subordinate、MemBase/Limit、I/O Base/Limit、PCIe Cap）。
   - downstream：每个端口一个虚拟 Type1 桥，独立 bus 号区间。
   - 配置转发：host 发 Type1 CfgRd/CfgWr → 按 bus 号选端口 → 改写成 Type0 → 下行；回包改回 Type1 上行。
2. **总线号分配**：M1 固定（up=0，down0 sec=1 sub=1，down1 sec=2 sub=2），不做热插拔。
3. **TLP 路由**
   - MemRd/MemWr：按地址落在哪个 down 端口的 Base/Limit 窗口转发；不命中回 UR。
   - Cpl/CplD：按 RequesterID 的 bus 号回 upstream 或对应 down 端口。
   - 消息（Msg/MsgD）：M1 只透传 PME/ERR，其余丢弃。
4. **流控**：每端口独立 DL 信用；交换矩阵内每端口 RX 缓冲 2–4KB（BRAM），下游信用不足时反压。
5. **PIPE 侧**
   - downstream 固定 `pipe_rate=00`、`pipe_powerdown=P0`、16-bit；
   - 数字 PIPE 对接需要"电空闲/接收检测"仿真垫片（见 §8）；
   - Gen1 端口共用 125MHz USRCLK。
6. **DL 复用**：直接复用 Gen1 v1.0 的 `dl_rx`/`dl_tx`/`dl_fc`/`ltssm`（16-bit，已验证），
   比 Gen2 版省一半以上；down 端口不需要 Gen2 变频分支。

---

## 7. BRAM 预算

| 用途 | 每端口 | 3 端口 |
|---|---:|---:|
| DL 重传缓冲（144B，复用 Gen1） | 0.5 RAMB18 | 1.5 |
| 端口 RX 缓冲（2–4KB） | 0.5–1 RAMB36 | 2–3 |
| 速率匹配 FIFO（up Gen2） | — | 1–2 |
| 配置空间（可选 BRAM） | 0.25 | 0.75 |
| **合计** | | **~5–7 RAMB36** |

50 块 RAMB36 用 5–7 块（10–14%）。**BRAM 不是约束**；ILA 必须删（它一个人吃 23 块）。

---

## 8. 风险与待确认

| # | 风险 | 影响 | 处理 |
|---|---|---|---|
| 1 | 125MHz 时序（Gen2 上行 WNS +0.016） | M3 可能不收敛 | Gen2 只放 1 个端口；必要时用 Gen2-lean；保留退回全 Gen1 |
| 2 | PIPE 对 PIPE 是纯数字连接 | `rx_elec_idle`/receiver detect 无来源，LTSSM 可能卡 Polling | 写 elec-idle 垫片：RXELECIDLE 跟随对端 TXELECIDLE，receiver detect 返回"有" |
| 3 | Gen1 v1.0 的 `dl_tx` 只有 144B 重传 | TLP 大包/背靠背会受限 | switch 端口 MPS 限 128B，必要时扩到 640B（+~300 LUT） |
| 4 | 板级只有 1 lane | 无法接 2 个真实外部 EP | 2 个 down 口接片内 Gen1 EP（2×3058 LUT，已验证装得下） |
| 5 | Gen1 v1.0 的 `tl_cfg` 是 Type0 | 不能直接当 switch 端口 | 新写 Type1 桥；M0 先量它的 LUT |
| 6 | 厂商 switch 的 AER/热插拔/DPC | host 可能报能力缺失 | M1 不做，DevCap 如实置 0 |

---

## 9. 待确认

1. **down 固定 Gen1（16-bit@125MHz）** 可以吗？这是把 3 端口压进 10k、并挂 2 个 EP 的前提。
2. **M1 先做全 Gen1（3 端口 + 2 EP，78%）**，还是直接上"up Gen2 + 2 down Gen1 + 1 EP"（79%）？
3. **上板挂 1 个还是 2 个 Gen1 EP**？（全 Gen1 2 个 78%；up Gen2 时 1 个 79%、2 个 93%）
4. 已确认：代码复制到 `design_switch/src` 再改，不动已交付的 v1.6。
