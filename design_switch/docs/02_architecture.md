# design_switch 架构与接口定义

版本：v0.8（2026-12-19，第三轮离线协议/RTL 修复与回归：A1/A2 UR MemRd BC/LA、B1 全 16 种 FirstBE、
B2/B3 重放定时、B4 MSI 饱和 pending 计数、B5 2 槽判决队列及低风险组合；离线重新综合/实现结果见
`03_verification_and_board.md` §3/§8.9.10；无板级操作）；
v0.7 为 2026-12-18（离线重新综合/实现：将 12-17 两轮协议/RTL 修复纳入 `switch_top` 与
`switch_only_top`，刷新面积/时序/bitstream 为 19,376 LUT / 6,790 LUT；无板级操作）；
v0.6 为 2026-12-17（第二轮离线 RTL 复查：4DW 无载荷头 Data 信用记账、EP 配置 DevFn/CompleterID
与 4DW IO UR、BAR0 64B 以上不别名回绕及 doorbell 精确定位、清理死线；无板级操作）；
v0.5 为 2026-12-17（第一轮离线协议/RTL 复查：32-bit MSI 布局、DL 帧长一致性、TL 请求合法性、
信用/重放、每输出 round-robin、Msg/MsgD 4DW 头转发；无板级操作）；
v0.4 为 2026-12-15（E55：Type1 配置空间复位/PMCSR 修复，0x1C/0x24/Command 标准可写，窗口复位禁用）；
v0.3 为 2026-12-15（E54：Type1 桥 Sec/Sub 复位为 0、由主机/固件写 0x18 动态分配；下行未 link 时返回 UR）；
v0.2 为 2026-12-14（E53 总线号学习与 Type1→Type0 改写）；v0.1 为 2026-12-10。
对应资源方案：`01_resource_and_rate_plan.md` 的方案 C（全 Gen1 3 端口 + 2 EP）。
目标：M1 先做**纯 Gen1、125MHz 单时钟域**的 3 端口交换机，下挂 2 个 Gen1 demo EP。

---

## 1. 拓扑与总线号

```
Host Root Complex
      │ (GT, 2.5GT/s x1, 16-bit @125MHz)
      │
  [ up port ]   Type1   Primary=1(链路学习)  Sec=2  Sub=4   (复位 Sec/Sub=0)
      │
      │ (交换矩阵，无总线号)
   ┌──┴───┐
   │      │
[down0] [down1]   Type1   Primary=2   Sec=3 / Sec=4   (复位 Sec/Sub=0)
   │      │
  bus3   bus4
   │      │
 [EP0]  [EP1]     Type0   bus3 / bus4  (dev0 fn0)
```

总线号规则（E54）：
- 上行端口从链路上的 **Type0 配置请求**学习 Primary Bus（PCIe 规则：Type0 只发给请求方
  直连总线上的设备，因此上行链路收到的 Type0 必定属于本端口）。
- 所有 Type1 桥（up/down0/down1）的 **Secondary/Subordinate 复位值 = 0**（标准 PCI-to-PCI
  桥复位态），**由主机/固件写 0x18 动态分配**，RTL 不再预填默认总线号。
- 下行端口的 Primary 跟随 `up.Secondary`，因此主机把 up 的 `0x18` 写完后，下行桥的
  Primary 自动变为新值；EP 的总线号分别取 down0/down1 的 Secondary。

下表是主机分配为 `up: pri=1 sec=2 sub=4 / down0: sec=3 / down1: sec=4` 的示例；
实际总线号以主机/固件分配为准，TB（`+SWITCH` 桩）模拟主机先给三个桥写 0x18 再枚举。

| 设备 | Primary | Secondary | Subordinate | 配置访问 |
|---|---:|---:|---:|---|
| up port Type1 | 学习值（例 1） | 主机写（例 2） | 主机写（例 4） | host → CfgRd0(bus1,dev0,fn0) |
| down0 Type1 | up.Sec（例 2） | 主机写（例 3） | 主机写（例 3） | host → CfgRd1(bus2,dev0,fn0) |
| down1 Type1 | up.Sec（例 2） | 主机写（例 4） | 主机写（例 4） | host → CfgRd1(bus2,dev1,fn0) |
| EP0 Type0 | down0.Sec（例 3） | — | — | down0 改写 Type1→Type0（保留 bus、只清 DevFn） |
| EP1 Type0 | down1.Sec（例 4） | — | — | down1 同上 |

> 旧版 E53 在复位时把 Sec/Sub 预填为 `Primary+1 / Primary+3`，主机把 up 放在 bus1 时
> 得到 sec=2..4，与主机 PCH 既有根端口总线 2/3 重叠；Linux `pci_scan_bridge_extend()`
> 会误判为“固件已配置”并复用别人的 bus2（且不建立 `dev->subordinate`），导致枚举挂死。
> E54 改为标准复位态后消除该冲突，见 `03_verification_and_board.md` §8.9。

E55 配置空间复位/读写模型（`switch_cfg_type1.v`，所有可写字段均在 `rst_n` 复位）：

| 寄存器 | 复位值 | 写行为 |
|---|---|---|
| `0x04` Command | `0x0000` | 写掩码 `0x0547`（IO/Mem/BM/SERR/INTx；与真实根端口写 `0x0547` 一致） |
| `0x18` Primary/Sec/Sub | `pri=实时/0/0` | Primary 只读；Sec/Sub 字节可写 |
| `0x1C` IO Base/Limit | `0x00F0`（禁用） | 低 16 位按 `F0F0` 掩码可写；Secondary Status 只读 0 |
| `0x20` Mem Base/Limit | `0x0000FFF0`（禁用） | 按 1MB 粒度掩码可写；不参与 M1 路由（路由用 0xE0/E4） |
| `0x24` Pref Base/Limit | `0x0000FFF0`（32-bit 禁用） | 按 4KB 粒度掩码可写（低 4 bit 保留读 0） |
| `0x3C` IntLine/IntPin | `0x0000_0100` | IntLine 可写；IntPin=1；0x3E Bridge Control 只读 0 |
| `0x44` PMCSR | `0x0000_0008` | PowerState[1:0]=wdata[1:0]；No_Soft_Reset 恒 1 |
| `0x58` DevCtl/DevSta | `0x0000_2810` | DevCtl 白名单掩码；DevSta 只读 0 |
| `0x60` LinkCtl/LinkSta | `0x0011_0000` | LinkCtl 低字节按 `C8` 掩码；LinkSta 只读 `0x0011` |
| `0x7C` LinkCap2 | `0x0000_0002` | 只读（bit1=2.5GT/s） |
| `0xE0/0xE4` WIN0/WIN1 | `0xDFB00000/0xDFB01000` | 4KB 粒度可写（低 12 bit 恒 0） |
| `0xE8` 窗口冲突 | `0` | 只读 bit 0，两个基址相等时为 1。路由使用上行桥的窗口 |

E54 遗留的 `0x20` 复位 `0xDFB0DFB0`（复位即启用 1MB 窗口）与 PMCSR 写逻辑错误（写 D0
读回 D3hot/NSR=0）在 E55 一并修正。上板结果（2026-12-16）：读通路全部通过，
但**一次 down0 PMCSR/Command 写序列之后主机硬挂**（无内核日志），说明写路径还有未知触发点；
取证计划与边界见 `03` §8.9.5 / §8.9.6。

内存窗口（M1 固定，后续可由 host 写 MemBase/Limit 更新）：

| 端口 | 窗口 | 说明 |
|---|---|---|
| down0 | `0xDFB0_0000` ~ `0xDFB0_0FFF` | 4KB，对应 EP0 BAR0 |
| down1 | `0xDFB0_1000` ~ `0xDFB0_1FFF` | 4KB，对应 EP1 BAR0 |

> 注意：BAR 地址最终由 host 枚举时写到 EP 的 BAR0，switch 的窗口必须与之匹配。
> M1 的做法是先用固定 4KB 窗口，主机侧若分配到别的地址，就用 `setpci` 改
> up 端口 Type1 空间字节偏移 0xE0 / 0xE4（`base[31:12]`）来对齐；
> 也可以让 switch 的窗口覆盖一个较大范围（如 `0xDF00_0000` ~ `0xDFFF_FFFF`）再按 EP 实际 BAR 转发，
> 或者由 host 写 switch 的 MemBase/Limit 后动态更新。**当前实现只做前者。**

---

## 2. 端口 ↔ 矩阵接口（TLP 级）

Gen1 MAC 的 TL 接口是**单拍整包**：1DW 头 + 最多 4DW 数据。交换矩阵沿用这个模型，
每个 TLP 一次握手，不做流式切分。

```verilog
// 端口 -> 矩阵（从链路收上来的 TLP）
output        p2f_vld;
output [95:0] p2f_hdr;
output [127:0] p2f_dw;
output [2:0]  p2f_ndw;      // 0..4
input         p2f_rdy;

// 矩阵 -> 端口（要发到链路上的 TLP）
input         f2p_vld;
input  [95:0] f2p_hdr;
input  [127:0] f2p_dw;
input  [2:0]  f2p_ndw;
input  [1:0]  f2p_type;     // 0=Cpl 1=Posted 2=NP（需先给 dl_tx 补 NP 信用）
output        f2p_rdy;
```

- `p2f_*` 与 MAC 的 `rx_tlp_*` 一一对应（`rx_tlp_seq` 留在端口内做 ACK 跟踪）。
- `f2p_*` 与 MAC 的 `tl_ld_*` 一一对应。
- 每个端口一个**入站 TLP FIFO**（4 深，分布式 RAM），吸收背靠背请求。
- 每个端口一个**出站仲裁**：本端口本地 Cpl（配置/UR）优先于矩阵转发。
- **4DW 头的第 4 个头 DW 占用数据区低 DW**：`p2f_ndw` 表示数据区有效 DW 数（0..4），
  3DW 头等于载荷 DW 数；4DW 头必须把第 4 头 DW 计入 `ndw`（无载荷=1，有载荷=1+载荷 DW，
  最大 4）。DL 层只接受 4DW 头且载荷 ≤3DW 的帧，所以 4DW 头 TLP 在数据通路上的总空间仍不超过 4DW。
- 信用归还：TL 消费入站 FIFO 时通过 `rc_rel_*` 元数据把 TLP 对应的 P/NP/Cpl 头/数据信用归还 `dl_fc`
  （头信用 P/NP/Cpl=2/4/2 匹配 8 深 FIFO，数据信用 1 单位=4DW）。

---

## 3. 每个端口 TL 的职责

### 3.1 up port（Primary 由链路学习）

1. 本地 Type1 配置空间（64B + PCIe Cap）。
2. 仅合法格式的 `CfgRd0/CfgWr0` 且 DevFn=0 可以访问上行桥配置空间并学习 Primary。
3. 指向本端口 Primary 的 `CfgRd1/CfgWr1` 返回 UR。其余 Type 1 按下行桥总线号路由，未命中返回 UR。
4. 3DW 内存请求仅在唯一命中一个地址窗口时转发。无匹配、窗口重叠和 4DW 地址均按读返回 UR、posted 写丢弃处理。
5. `Cpl/CplD`（从 down 上来）→ 直接发链路。
6. **请求合法性门控（离线复查加严，2026-12-19 更新）**：Cfg 请求必须 3DW 头且 Length=1DW；
   Mem 请求必须 3DW 头且 Length=1DW；Mem 请求 FirstBE 接受**全部 16 种**（含非连续
   `0101/1010/1001/1011/1101` 与 `0000`；`mem_req_ok = !is_4dw && (req_len==10'd1)`）：
   `0000` MemRd 返回 BAR0 数据，`0000` MemWr 仍触发 `bar0_we=1` 但 `bar0_wbe=0000` 不改写字节。
   非法配置/内存读回 Cpl(UR)，非法内存写按 posted 丢弃；4DW 地址不支持（读 UR、写丢弃）。
   UR MemRd 的 ByteCount/Lower Address（A1/A2）：仅当 `is_memrd && req_len==10'd1` 时
   BC=`mem_bc`（按 FirstBE 计 1DW 字节数）、byte11=`mem_la`（地址低 2 bit 与首字节偏移）；
   其余（含 Length>1DW MemRd）固定 BC=4、byte11=0。

### 3.2 down port N（Primary = up.Secondary，dev = N）

1. 本地 Type1 配置空间（`down` 端口的 B/A 通路不受 `link_up` 门控，E54：下行未训练时
   仍能应答主机经矩阵发来的本地 Type1 配置读写，否则 `switch_only` 镜像扫描下游桥会等 Cfg 超时）。
   B 通路解码中 `b_local` 分支优先于 `!link_up`：本地 Type1 读写/读回在链路 down 时仍完成，
   不计 UR 统计。
2. 命中 `CfgRd1/CfgWr1(bus == 本端口 Primary, devfn == 本端口 Dev)` → 本地读写 + Cpl
   （这是 host 经 up 端口转发下来的 Type1 访问，up 端口不改写它）。
3. `CfgRd1/CfgWr1(bus == 本端口 Secondary)` → **改写 Type1→Type0** 后发链路给 EP：
   保留 Bus 号、只清 DevFn（使 EP 回 Cpl 的 Completer ID 等于它真实的 BDF）；EP 的 Cpl 原样上送。
   若本端口下行链路未训练（无对端，`!link_up`）：仅配置请求 `b_iscfg` 与内存读
   `b_ismem && !b_dat` 回 `b_cpl_ur` + `b_ev_ur`（`P_PF` 经矩阵回上行链路方向），
   其余（posted MemWr、Msg、Cpl、IO 等）转 `P_IDLE` 丢弃，不占下行队列、不误发上行。
4. `MemRd/MemWr`（地址在本端口窗口）→ 发链路给 EP；`!link_up` 时 MemRd 回 UR、
   posted MemWr 丢弃（见第 3 条）。
   掉链时，B 通路、发送队列、输出槽及当时堵在矩阵输出的请求沿用该规则。清理过程受返回队列反压，短暂重连也不会把旧包发给 EP。正常 Recovery 期间 `link_up` 保持为 1，不触发清理。
   此机制仅覆盖已到达下行端口且尚未被 DL 接收的事务。它不追踪仍在上行入口排队的包或已交给 DL 的未完成请求。
5. EP 的 `Cpl/CplD`、MSI 写和受支持的消息经矩阵送回 up 端口。EP 主动 MemRd 在本端口返回 UR。
6. **请求合法性门控（离线复查加严，2026-12-19 更新）**：下行端口收到的非法 Cfg 请求
   （Length≠1、4DW 头、非本地 devfn 等）在 `link_up` 时回 Cpl(UR)、不在本端口误转矩阵；
   1DW Mem 请求接受全 16 种 FirstBE（含 `0000`）；UR MemRd 的 BC/LA 规则与 up 端口相同
   （B 通路 `b_ismem && !b_dat && b_len==10'd1` 时 BC=`b_mem_bc`、byte11=`b_mem_la`，
   否则 BC=4、byte11=0）；非法/4DW 内存读回 UR、写丢弃。

> **配置转发的两种做法**（M1 选做法 A）：
> - **做法 A（已采用）**：up 端口把 `CfgRd1` 原样送矩阵；down 端口看到 `bus==Secondary` 时
>   把 Type1 头改写成 Type0，发给 EP。
> - 做法 B：up 端口就把 Type1 转成 Type0 再送矩阵；down 端口只做透传。
>
> 做法 A 让 down 端口掌握自己的总线范围，扩展性更好；M1 用 A。

---

## 4. 交换矩阵职责

1. **路由译码**（输入端口每拍）：
   - `CfgRd1/CfgWr1` → 按 `hdr[71:64]`（bus）选 down 端口；bus 不在下游范围 → UR。
   - `MemRd/MemWr` → 按地址窗口选 down 端口；不命中 → UR。
   - `Cpl/CplD` → 按 `RequesterID[15:8]`（bus）选端口（网上行总线 → up，下游总线 → 对应 down）。
   - `Msg/MsgD` → 仅支持 Type[4:0]=`10000`（含 MSI 的 3DW posted MemWr 与 4DW 头 Msg/MsgD）；
     up 端口收到的 Msg/MsgD 直接丢弃（无 Cpl/UR），down 端口收到的 Msg/MsgD 向 up 转发，
     不做下游→下游 P2P；其他 Message Type 不支持。
2. **仲裁**：3 个输入端口 → 3 个输出端口，**每个输出端口独立的 round-robin**（`rr0/rr1/rr2`），
   授权后指针轮转到下一输入，并用输出槽空闲 `f0/f1/f2` 门控；避免持续高优先级流量饿死低优先级输入。
   吞吐为每输出每 2 拍 1 TLP，带反压。
3. **UR 生成**：不认识的请求由矩阵回 Cpl(UR)，不占用链路。
4. **窗口寄存器**：每个 down 端口一组 `base/limit`，复位值见 §1。

---

## 5. 时钟与复位

| 信号 | 来源 | 频率 | 域 |
|---|---|---|---|
| `pipe_clk`（up） | GT `gt_glue` | 125MHz（Gen1 16-bit） | 全片 |
| `pipe_clk`（down） | 由 up 端口时钟统一供给 | 125MHz | 同域 |
| `refclk` | 板级 100/200MHz | — | GT 内部 |
| `rst_n` | 板级复位 + GT reset done | — | 异步复位同步释放 |

**M1 全片单时钟域 125MHz**：down 端口不再各自造时钟，down 端口的 PIPE `pipe_clk`
直接用 up 端口的 `pipe_clk`。

> 如果后续 up 端口升 Gen2（32-bit @125MHz），频率仍是 125MHz，仍单域；
> 只有 up 端口回落 2.5GT/s 的 8-bit 模式（@250MHz 或半速 62.5MHz）时才需要速率匹配 FIFO。

---

## 6. down 端口与 EP 的 PIPE 对接

EP 复用 Gen1 v1.1-L 的 `pcie_ep_mac` + `tl_cfg` + `tl_bar0`，**旁路 `gt_glue`**：

```
down port MAC ──pipe_tx_*──> ┐
                             ├── elec_idle 垫片 ──> EP MAC pipe_rx_*
down port MAC <──pipe_rx_*── ┘
```

**elec_idle 垫片**（纯数字 PIPE 对接必备）：

| 信号 | 接法 |
|---|---|
| `EP.pipe_rx_elec_idle` | `down.pipe_tx_elec_idle` |
| `EP.pipe_rx_valid` | `~down.pipe_tx_elec_idle` |
| `EP.pipe_rx_data/charisk` | `down.pipe_tx_data/charisk`（直连） |
| `EP.pipe_rx_status` | 固定 `3'b000`（或按 PIPE 约定给 SKP/TS 状态） |
| `EP.pipe_phy_status` | 固定 `1'b0` |
| `down.pipe_rx_elec_idle` | `EP.pipe_tx_elec_idle` |
| `down.pipe_rx_valid` | `~EP.pipe_tx_elec_idle` |
| `down.pipe_rx_data/charisk` | `EP.pipe_tx_data/charisk` |

接收检测（receiver detect）：`pipe_tx_detect_rx` 是 MAC 输出，垫片里直接忽略，
把 `pipe_rx_status` 固定成"收到 TS1/TS2"，让 LTSSM 能走到 Polling。

> 这是 M1 能否训起来的关键。原版 PIPE 有模拟前端，纯数字对接必须伪造这组信号。

---

## 7. M0 结论与已知缺口

### 7.1 M0 资源（实测）

| 项 | LUT | 说明 |
|---|---:|---|
| Gen1 MAC（`pcie_ep_mac`） | 2,389 | 实测（Gen1 v1.0 分层） |
| Gen1 Type0 配置（`tl_cfg` + `tl_bar0`） | 573 | 实测 |
| 单端口（MAC + 配置） | **~2,930** | 与 3000 估算吻合 |
| 3 端口 + 矩阵 + GT/顶层 | **~10.2k** | 49% |

### 7.2 缺口 1：Gen1 `dl_tx` 不支持 NP 发送 —— 已在 `design_g1` v1.1-L 修复

- Gen1 `dl_tx`：`ld_type` 1 bit，只有 `p_avail`/`cpl_avail`，**没有 `np_avail`**。
- Gen2 `dl_tx`：`ld_type` 2 bit（0=Cpl/1=P/2=NP），有 `np_avail`（E64，DMA MemRd 用）。
- **影响**：switch 下行端口必须发 MemRd/CfgRd（NP），否则主机读不到 EP。
- **方案**：把 Gen2 的 NP 路径 backport 到 Gen1 16-bit 版本：
  1. `dl_fc` 增加 `np_avail` 输出（复用现有 `np_*` 信用计数，只加发送侧差分）。
  2. `dl_tx` 的 `ld_type` 扩成 2 bit，`cred_sel` 加 NP 分支，`np_drain` 加一路。
  3. 预计 +80~150 LUT/端口。
- **落地（`design_g1` v1.1-L）**：`ld_type` 2 bit、`np_avail`/`np_drain`/`drain_cred`；
  Data 信用按 `ceil(ndw/4)`（E68）、接收侧按 `rxc_ndw` 归还（E48）；
  Cpl 不计入信用（E64）。新增 `sim/np_tx_test` 单测 7/7 仿真 PASS。
  详见 `design_g1/docs/02_v11_implementation.md`。

### 7.3 缺口 2：Gen1 `tl_cfg` 是 Type0

- switch 端口需要 Type1 桥头（bus 号、MemBase/Limit、SecStatus）。
- M1 新写 `switch_cfg_type1.v`，预计 550~700 LUT/端口（与 `tl_cfg` 同量级）。
- 实际（E55）：配置空间改为“只读常量 + 带 `rst_n` 复位的独立可写寄存器”，修复
  PMCSR/窗口默认/写掩码，`tl_test` 17 项覆盖复位/PMCSR/白名单/字节写/再复位/下行 devfn 过滤。
- EP 侧继续用 Type0 `tl_cfg`。2026-12-17 第一轮离线复查在共享的 `tl_cfg.v`/`tl_bar0.v`/`ep_softcore.v`
  中修正：32-bit MSI 能力布局（`0x50` MsgCtrl bit23=0、`0x54` MsgAddrLo、`0x58` MsgData、`0x5C` RO 0）、
  MSI 使能锁存门控、请求合法性校验（3DW+Length=1DW、合法 FBE）、4-bit BAR0 字节写使能、
  doorbell 全字写门控；`dl_rx` 增加帧长/Length 一致性检查，`dl_tx` 增加信用门控与 `REPLAY_TO=4000`（32us）
  （该超时值已在第三轮改为 `512` 拍=1024 ST，见 `03_verification_and_board.md` §4 第 17 条）。
- 第二轮离线复查（v0.6）：`tl_cfg` 要求配置请求目标 `devfn==0`（dev!=0/fn=0 也回 UR），
  Type0 配置 Cpl/UR 的 CompleterID 统一为自身 BDF `{bus, 8'h00}`（Type1 配置 UR 用已学到的
  `completer_id`），UR ByteCount 对非合法 MemRd 固定 4；4DW IO（`0x22/0x62`）加入 `is_other_np` 回 UR；
  `tl_cfg` 对 BAR0 offset ≥64B 的 MemRd 返回数据 0、MemWr 不产生 `bar0_we`，doorbell 改为完整 10-bit
  地址 `==10'h00F`；`dl_tx` 的 Data 信用按载荷 DW 计算（4DW 头时从 `ld_ndw` 扣掉第 4 头 DW，
  4DW 无载荷头不消耗 Data 信用）；`switch_port_tl` 清理未用的 `b_ndw`。EP Command 掩码保持
  `0x0546`（无 I/O BAR），与 Type1 的 `0x0547` 差异记入使用边界。
- 第三轮离线复查（2026-12-19，v0.8）：
  - A1/A2：`tl_cfg` 与 `switch_port_tl` 的 UR MemRd 仅在 1DW 请求（`is_memrd && req_len==10'd1`；
    A 通路 `a_ismem && !a_dat && a_len==1`、B 通路 `b_ismem && !b_dat && b_len==1`）时
    BC=`mem_bc`、byte11=`mem_la`；Length>1DW MemRd UR 及非 MemRd UR 固定 BC=4、byte11=0。
  - B1：`tl_cfg` 删除连续 BE 收窄（`be_ok`），`mem_req_ok = !is_4dw && (req_len==10'd1)`，
    接受全部 16 种 FirstBE（含非连续与 `0000`）；`0000` MemRd 返回 BAR0 数据，
    `0000` MemWr 触发 `bar0_we=1` 且 `bar0_wbe=0000`，不改变寄存器字节。
  - B2/B3：`dl_tx` `REPLAY_TO` 默认 `16'd512`（1024 ST @125MHz，落在 Spec 2.0 Table 3-4
    MPS=128B x1 窗口 711..1422 ST 内）；计时按 TLP 末符号启动，重放首帧末符号重置重启，
    Recovery 冻结保持，ACK 重启。
  - B4：`tl_cfg` MSI 单槽改为 4-bit 饱和计数 `msi_pend_cnt[3:0]`（上限 15，保留兼容 wire
    `msi_pend`）；连续门铃积压、同拍入账/出账净 0、禁能同拍不发旧 MSI、`!msi_en` 清零；
    MSI 头部/数据改为组合生成。
  - B5：`dl_rx` 判决队列扩为 2 槽（`arm_*` + `arm2_*`），
    `arm_pop = arm_vld && !ack_req && !nak_pend`，保持 ACK/NAK 顺序与累计语义；
    两槽满且无弹出为明确溢出边界：保留已有队列、丢弃新判决，重发可补发 ACK。
  - 低风险组合：B 通路 `!link_up` 时仅 `b_iscfg || (b_ismem && !b_dat)` 回 `b_cpl_ur` + `b_ev_ur`，
    其余回 `P_IDLE` 丢弃；`b_local` 优先于 `!link_up`。`dl_tx unack_cnt<2` 与
    `frame_dec` 帧内 SKP 作为文档化使用边界保留，不改 RTL。
  - `dl_fc` 无限信用实现与 Spec 2.0 §2.6.1 一致，仅修正 `dl_fc.v` L21 注释，RTL 逻辑不变；
    `tl_cfg` 的 `cmd_mem_en` 写掩码保留 `0x0546`，switch Type1 端口用 `0x0547`，差异属有意使用边界。

### 7.4 缺口 3：Gen1 `dl_tx` 重传缓冲只有 144B

- 对 EP 的 4DW 小包够用；switch 转发背靠背 MemRd 时可能不够。
- M1 先按 144B 跑，若出现重传/吞吐问题再扩到 640B（~300 LUT/端口）。

---

## 8. M1 任务清单与实施结果

| # | 任务 | 位置 | 验收 |
|---|---|---|---|
| 1 | NP TX backport（`dl_fc`/`dl_tx`） | `design_g1/src/dl/*` | `dl_test` 回归 + 带 NP 发送用例 |
| 2 | Type1 配置模块 | `rtl/tl/switch_cfg_type1.v` | 单测：CfgRd0/CfgWr0 + Cpl |
| 3 | 端口封装（MAC+TL+FIFO） | `rtl/port/switch_port_tl.v` | 单端口综合 ≈2.2k |
| 4 | 交换矩阵（路由/仲裁/UR） | `rtl/fabric/switch_fabric.v` | 单测：3×3 路由 |
| 5 | 顶层（3 端口 + 2 EP + PIPE 垫片） | `rtl/top/switch_top.v` | 综合 ≈16.5k |
| 6 | 仿真：host 枚举 2 个 EP | `sim/` | 两个 EP 都能被枚举 |
| 7 | 上板：host 枚举 + 跨端口 MemWr | `proj/` | 2 个 EP 都能读写 |

### 8.1 实施结果（2026-12-13，2026-12-14 / 12-16 / 12-19 更新）

| # | 状态 | 证据 |
|---|---|---|
| 1 | 完成 | `design_g1` v1.1-L（`np_avail` / 2-bit `ld_type`、信用门控/`REPLAY_TO`），`dl_test`/`dl_tx_test`/`dl_fc_test`/`np_tx_test`/`dl_rx_test` PASS |
| 2 | 完成 | `tl_test` T0–T25 PASS（T0–T23 共 24 项 + 第三轮 T24/T25a–f，含 E55 复位/PMCSR/写白名单/字节写/再复位/下行 devfn 过滤；离线新增信用释放、CplD/CfgWr 字段、背靠背、8 深反压、非法 Length/4DW、Msg/MsgD 路由；第三轮新增 A 通路全 16 FirstBE MemRd UR BC/LA 与三端口可控 `link_up` 本地配置/UR/丢弃边界） |
| 3 | 完成 | 单端口（MAC+TL）综合 2,683 + 1,636 LUT |
| 4 | 完成 | `fabric_test` PASS（round-robin/fairness）+ `tl_test` + 全栈仿真路由用例 |
| 5 | 完成 | 2026-12-19 最终快照离线重跑（纳入三轮全部修复）：demo 19,384 LUT（93.19%）、WNS +0.138 / WHS +0.036；`switch_only` 6,859 LUT、WNS +0.296 / WHS +0.036；bitstream 已出（**超出 16.5k 预算，余约 6.81%**；无板级操作；§8.9.10） |
| 6 | 完成 | `sim/switch_test`：5 条链路 L0、bus2/bus3 枚举、窗口隔离、UR、MSI（32-bit MSI 布局） |
| 7 | 部分 | 上板：链路 L0 / DLL / InitFC、config 读、`0x18` 动态分配、down 本地 Type1 已通过（E54/E55）；**配置写后主机硬挂**，根因未定位，见 `03_verification_and_board.md` §8.9.7 |

详细数字与使用边界见 `03_verification_and_board.md`。

---

## 9. 两个构建目标（2026-12-13 拆分）

调试顺序是**先只有交换机（solo）→ 再接 EP（demo）**。RTL 只有一份，靠 `WITH_EP` 参数和顶层选择。

| 构建目标 | 顶层 | `switch_core` | 下行 | 用途 |
|---|---|---|---|---|
| `switch_only` | `rtl/top/switch_only_top.v` | `WITH_EP=0` | PIPE 外露，本板无对端 → 停在 Detect | 交换机自身调试：上行枚举 + Type1 配置空间 + 窗口寄存器 |
| `switch_demo` | `rtl/top/switch_top.v` | `WITH_EP=1` | PIPE 直连片内 EP0/EP1 | 联合调试：3 个设备枚举、跨端口读写、MSI |

```
switch_core #(.WITH_EP(0))
   down0 PIPE tx/rx ──► 顶层引脚（本板悬空/空闲）
switch_core #(.WITH_EP(1))
   down0 PIPE tx/rx ──► ep_softcore u_ep0 ──► 回到 down0 rx
```

EP 只写一份 `rtl/ep/ep_softcore.v`，三种摆法共用：片内（demo）、TB 外部器件（iso 仿真）、
被测目标（未来单 EP 板级验证）。

构建命令（输出目录分开，互不覆盖；当前最终证据目录 `work_r2_iso` / `work_r2`，2026-12-19 离线重跑）：

```powershell
$env:SW_TOP='switch_only_top'; $env:PCIE_WORK='...\proj\work_r2_iso';  proj\run.bat impl
$env:SW_TOP='switch_top';      $env:PCIE_WORK='...\proj\work_r2';      proj\run.bat impl
```

仿真同样是三种模式（`sim/switch_test` 一次跑完，`RESULT: PASS` 要求三者全过）：

| 模式 | 定义 | DUT | 判据 |
|---|---|---|---|
| `solo` | 只有交换机，下行无对端 | `WITH_EP=0`，PIPE 空闲 | 上行 L0；下行保持 Detect；上行 Type1 本地应答 `10EE:8011` |
| `iso` | 交换机 + 外部 EP | `WITH_EP=0`，TB 侧例化 2 个 `ep_softcore` | 5 链路 L0 + 完整 E2E（枚举/读写/UR/MSI） |
| `demo` | 上板镜像 | `WITH_EP=1` | 同 `iso` |

> `solo` 是 `switch_only` 镜像在仿真里的等价物：验证没有下行设备时上行仍然可用、
> 下行不会"假 link up"。

---

## 10. 已确认的设计决定

1. **窗口按 4KB 粒度**，默认 `0xDFB0_0000` / `0xDFB0_1000`，主机可写
   Type1 的 DW 0xE0/0xE4（`base[31:12]`）动态改路由；不做大窗口透传。
2. **MSI 透传已实现并仿真通过**（EP0 → up 端口 → RC，addr `0xC000_0000` / data `0x00A5`）。
   EP 只实现 **32-bit MSI**：`0x50` MsgCtrl（bit23 固定 0，Enable=bit16）、`0x54` MsgAddrLo、
   `0x58` MsgData[15:0]、`0x5C` 保留 RO 0；硬件只发 3DW posted MemWr，不支持 64-bit MSI/MSI-X。
3. **交付镜像不加 ILA**（面积只剩约 10% 余量，BRAM 也紧）；
   调试镜像 `switch_dbg_top` + `ila_link` 只在 `SW_DBG=1` 时进 `proj/work_dbg`。
   `switch_top.v` 只保留 `dbg_ltssm_k` / `dbg_stat_k` 两个 `keep` 网络，需要时引出。
4. **总线号不写死**（E53+E54）：上行端口从链路 Type0 学习 Primary；所有 Type1 桥
   Sec/Sub 复位为 0，完全由主机/固件写 0x18 动态分配；下行 Primary 跟随 up.Secondary。
5. **配置空间复位/默认值以标准桥为目标**（E55）：`0x20`/`0x24` 复位为禁用窗口
   （`0x0000FFF0`），PMCSR 复位 `0x0008` 且 PowerState 读写透明；`Command` 写掩码 `0x0547`。
   窗口路由仍只用 `0xE0/0xE4`（4KB），“主机写 `0x20` 即自动改路由”不在 M1 范围。
6. **协议合法性在入口拦截**（2026-12-17 离线复查；2026-12-19 更新）：Cfg 必须 3DW+Length=1DW；
   Mem 必须 3DW+Length=1DW，FirstBE 接受全部 16 种（含非连续与 `0000`；`0000` MemRd 返回 BAR0 数据，
   `0000` MemWr 触发 `bar0_we` 但 `bar0_wbe=0000` 不改写字节）；UR MemRd 仅 1DW 请求按 FirstBE
   填 BC/LA，Length>1DW 或非 MemRd 固定 BC=4/LA=0；DLL 只接受 ≤4DW 载荷（4DW 头 ≤3DW）且帧长
   与 Length 精确匹配的 TLP；不符则 UR/丢弃或 NAK，不做静默截断/部分执行。
7. **每输出独立 round-robin 仲裁**（2026-12-17 离线复查）：替代固定优先级，避免饥饿；
   吞吐仍为每输出每 2 拍 1 TLP。
8. **重放/信用（2026-12-19 更新）**：`REPLAY_TO=512` 拍 @125MHz = 1024 ST = 4.096µs，落在
   Spec 2.0 Table 3-4 MPS=128B x1 的重放定时窗口 711..1422 ST 内；计时按 TLP 末符号启动，
   重放首帧末符号重置重启，Recovery 冻结保持，ACK 重启；信用在 TL 消费 FIFO 时通过
   `rc_rel_*` 归还；重放缓冲仍为 4×36B。
9. **离线重跑实现（2026-12-19 最终快照）**：两个交付目标已按第三轮修复后的最终 RTL 快照重新综合/实现并通过时序
   （demo 19,384 LUT / WNS +0.138、余约 6.81%；`switch_only` 6,859 LUT / WNS +0.296），最新数字见
   `03_verification_and_board.md` §3.1/§3.4/§8.9.10（2026-12-18 的 19,376 / 6,790 为 §8.9.9 历史记录）；
   这仍只是离线结果，未上板验证，仍禁止对 `switch_*` 位流做 reboot/配置写序列，E55 写后硬挂根因未闭环。
10. **EP BAR0 演示窗口 4KB 声明 / 64B 实现**（第二轮离线复查）：`tl_bar0` 仅 16×32bit；
    `0x40..0xFFC` 读回 0、写丢弃、不镜像回绕（修复 `addr[3:0]` 别名导致的 word15 误写与
    高位 doorbell 误触发）；doorbell 只认 `bar0_addr==10'h00F` 全字写。
11. **4DW 无载荷头 TLP 的信用记账**（第二轮离线复查）：`dl_tx` 按载荷 DW 数计算 Data 信用
    （4DW 头 `ld_ndw` 含第 4 头 DW，扣 1 后为载荷 DW），与接收/释放侧按载荷计数一致，
    避免 4DW 无载荷 TLP 多扣 1 个 Data 信用。
12. **下行端口不转发外部 EP 主动 NP**：up 端口 B 通路转发 Cpl / Msg / posted MemWr(MSI)，
    不转发 MemRd/CfgRd 等 NP；片内自制 EP 无 DMA 不发 MemRd，接外部 EP 时属使用边界。
13. **MSI pending 为 4-bit 饱和计数**（2026-12-19，B4）：`msi_pend_cnt[3:0]` 上限 15，保留兼容
    wire `msi_pend = (msi_pend_cnt != 0)`；连续门铃在背压下按上限累计，同一拍入账/出账净变化为 0，
    禁能同拍不发旧 MSI，`!msi_en` 清零计数；MSI 头/数据组合生成。饱和溢出属明确边界
    （主机需保持 MSI 使能并按 ACK 消费，计数已为 15 时新增门铃在入账拍被丢弃）。
14. **A1/A2 UR MemRd ByteCount/Lower Address**：仅 1DW `MemRd`（`req_len==10'd1`）按
    `mem_bc`/`mem_la` 填写（3DW 与 4DW 头一致）；Length>1DW MemRd 及其他类型 UR 固定 BC=4、
    byte11=0。`tl_cfg`、up A 通路与 down B 通路规则一致。
15. **B5 2 槽判决队列与溢出边界**：`dl_rx` 用 `arm_*` + `arm2_*` 两槽缓存 ACK/NAK 判决，
    `arm_pop = arm_vld && !ack_req && !nak_pend` 保持顺序与累计语义；两槽满且无弹出时
    保留旧队列、丢弃新判决（不覆盖未发判决），对端重发同一 TLP 可补发 ACK 恢复。
16. **低风险使用边界（仅文档化，不改 RTL）**：`dl_tx unack_cnt<2` 限制未确认 TLP 数；
    `frame_dec` 对帧内 SKP 的处理为鲁棒性边界；`dl_fc` 无限信用实现与 Spec 2.0 §2.6.1 一致，
    仅修正注释；EP `tl_cfg` `cmd_mem_en` 写掩码保留 `0x0546`（无 I/O BAR），switch Type1
    端口用 `0x0547`，属有意差异。
