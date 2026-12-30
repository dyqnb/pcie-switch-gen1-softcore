# -----------------------------------------------------------------------------
# make_proj.tcl -- Gen1 x1 三端口交换机 (1 上行 GT + 2 下行 PIPE + 2 个片内 EP)
#
# 用法:
#   vivado -mode batch -source make_proj.tcl [-tclargs synth|impl|proj]
#   $env:PCIE_WORK 可覆盖输出目录 (默认 design_switch/proj/work)
#
# 说明: 复用 design_g1/src (v1.1-L) 的 Gen1 MAC/DL/TL 与 PHY, 交换机自身 RTL
#       在 design_switch/rtl。不修改 design_g1 已交付内容。
# -----------------------------------------------------------------------------
set STEP "impl"
if {$argc > 0} { set STEP [lindex $argv 0] }
puts "STEP=$STEP argc=$argc argv=$argv"

set here [file normalize [file dirname [info script]]]     ;# design_switch/proj
set root [file normalize [file join $here ..]]              ;# design_switch
set g1   [file normalize [file join $root .. design_g1]]    ;# design_g1 (复用源码)
set work [expr {[info exists env(PCIE_WORK)] ? $env(PCIE_WORK) : [file join $here work]}]
file mkdir $work

create_project -force pcie_switch_a35t $work -part xc7a35tfgg484-2

# ---- RTL 源: design_g1 (Gen1 软核 IP) ----
set src [file join $g1 src]
set rtl [list \
    [file join $src common pcie_ep_params.vh] \
    [file join $src mac ts_gen.v] \
    [file join $src mac frame_enc.v] \
    [file join $src mac frame_dec.v] \
    [file join $src mac ts_chk.v] \
    [file join $src mac ltssm.v] \
    [file join $src mac pcie_ep_mac.v] \
    [file join $src dl dl_fc.v] \
    [file join $src dl dl_rx.v] \
    [file join $src dl dl_tx.v] \
    [file join $src dl dl_top.v] \
    [file join $src tl tl_cfg.v] \
    [file join $src tl tl_bar0.v] \
    [file join $src phy pipe_clock.v] \
    [file join $src phy pipe_wrapper.v] \
    [file join $src phy gt_glue.v]]

# ---- RTL 源: 交换机 (端口 / 矩阵 / Type1 配置 / EP / 顶层) ----
set sw [file join $root rtl]
lappend rtl \
    [file join $sw tl switch_cfg_type1.v] \
    [file join $sw port switch_port_tl.v] \
    [file join $sw fabric switch_fabric.v] \
    [file join $sw ep ep_softcore.v] \
    [file join $sw top switch_core.v] \
    [file join $sw top switch_top.v] \
    [file join $sw top switch_only_top.v]

# ---- 上板调试构建 (SW_DBG=1): switch_dbg_top + ILA (ila_link) ----
#   只用于硬件定位 (LTSSM / PHY 复位 / PIPE 收发), 不属于交付镜像。
#   与 design_g1/proj/make_proj.tcl 的 ila_link 探针宽度保持一致。
set SW_DBG 0
if {[info exists env(SW_DBG)] && $env(SW_DBG) eq "1"} { set SW_DBG 1 }
if {$SW_DBG} {
    lappend rtl [file join $sw dbg switch_dbg_top.v]
    create_ip -name ila -vendor xilinx.com -library ip -version 6.2 -module_name ila_link
    set_property -dict [list \
        CONFIG.C_NUM_OF_PROBES      {8} \
        CONFIG.C_PROBE0_WIDTH       {6} \
        CONFIG.C_PROBE1_WIDTH       {16} \
        CONFIG.C_PROBE2_WIDTH       {18} \
        CONFIG.C_PROBE3_WIDTH       {18} \
        CONFIG.C_PROBE4_WIDTH       {16} \
        CONFIG.C_PROBE5_WIDTH       {16} \
        CONFIG.C_PROBE6_WIDTH       {40} \
        CONFIG.C_PROBE7_WIDTH       {1} \
        CONFIG.C_DATA_DEPTH         {4096} \
        CONFIG.C_INPUT_PIPE_STAGES  {1} \
    ] [get_ips ila_link]
    generate_target {instantiation_template synthesis} [get_files ila_link.xci]
    puts "ILA IP: [get_property CONFIG.C_NUM_OF_PROBES [get_ips ila_link]] probes (SW_DBG build)"

    # TL 侧取证 ILA (2026-12-16): 抓 up 端口 TLP 头/路由/本地配置写 (0x44 PMCSR 触发)
    create_ip -name ila -vendor xilinx.com -library ip -version 6.2 -module_name ila_tl
    set_property -dict [list \
        CONFIG.C_NUM_OF_PROBES      {12} \
        CONFIG.C_PROBE0_WIDTH       {8} \
        CONFIG.C_PROBE1_WIDTH       {10} \
        CONFIG.C_PROBE2_WIDTH       {32} \
        CONFIG.C_PROBE3_WIDTH       {6} \
        CONFIG.C_PROBE4_WIDTH       {21} \
        CONFIG.C_PROBE5_WIDTH       {22} \
        CONFIG.C_PROBE6_WIDTH       {12} \
        CONFIG.C_PROBE7_WIDTH       {16} \
        CONFIG.C_PROBE8_WIDTH       {42} \
        CONFIG.C_PROBE9_WIDTH       {12} \
        CONFIG.C_PROBE10_WIDTH      {40} \
        CONFIG.C_PROBE11_WIDTH      {1} \
        CONFIG.C_DATA_DEPTH         {4096} \
        CONFIG.C_INPUT_PIPE_STAGES  {1} \
    ] [get_ips ila_tl]
    generate_target {instantiation_template synthesis} [get_files ila_tl.xci]
    puts "ILA IP: [get_property CONFIG.C_NUM_OF_PROBES [get_ips ila_tl]] probes (ila_tl, SW_DBG build)"
}

add_files -fileset sources_1 $rtl
set_property include_dirs [list [file join $src common] [file join $src dl]] [current_fileset]

# ---- 两个构建目标 (SW_TOP 环境变量选择, 默认 demo) ----
#   switch_top      : 1 up + 2 down + 2 个片内 EP  (上板联调)
#   switch_only_top : 1 up + 2 down (下行 PIPE 无对端, 只有上行链路可训练)
#   switch_dbg_top  : switch_only + ILA (仅 SW_DBG=1 调试)
set top switch_top
if {[info exists env(SW_TOP)] && $env(SW_TOP) ne ""} { set top $env(SW_TOP) }
set_property top $top [current_fileset]
puts "TOP=$top"

# ---- 实现力度: 目标 125MHz 时序收敛 ----
set_property STEPS.PLACE_DESIGN.ARGS.DIRECTIVE ExtraTimingOpt [get_runs impl_1]
set_property STEPS.PHYS_OPT_DESIGN.IS_ENABLED true [get_runs impl_1]
set_property STEPS.PHYS_OPT_DESIGN.ARGS.DIRECTIVE AggressiveExplore [get_runs impl_1]
set_property STEPS.ROUTE_DESIGN.ARGS.DIRECTIVE AggressiveExplore [get_runs impl_1]
set_property STEPS.POST_ROUTE_PHYS_OPT_DESIGN.IS_ENABLED true [get_runs impl_1]
set_property STEPS.POST_ROUTE_PHYS_OPT_DESIGN.ARGS.DIRECTIVE AggressiveExplore [get_runs impl_1]

# ---- 面积实验: SW_SYNTH_DIRECTIVE 覆盖综合策略 (0=不改, 默认) ----
if {[info exists env(SW_SYNTH_DIRECTIVE)] && $env(SW_SYNTH_DIRECTIVE) ne ""} {
    set_property STEPS.SYNTH_DESIGN.ARGS.DIRECTIVE $env(SW_SYNTH_DIRECTIVE) [get_runs synth_1]
    puts "SYNTH_DIRECTIVE=$env(SW_SYNTH_DIRECTIVE)"
}

# ---- 约束 ----
add_files -fileset constrs_1 [file join $root constraints switch_a35t.xdc]

if {$STEP eq "proj"} {
    puts "PROJ_RESULT: PASS setup (project created, no build)"
    exit 0
}

# ---- 综合 ----
launch_runs synth_1 -jobs 4
wait_on_run synth_1
set st [get_property STATUS [get_runs synth_1]]
puts "==== synth: $st ===="
if {[string first "Complete" $st] < 0} { puts "PROJ_RESULT: FAIL synth ($st)"; exit 1 }
open_run synth_1 -name synth
report_utilization -file [file join $work util_synth.rpt]
report_utilization -hierarchical -hierarchical_depth 3 -file [file join $work util_synth_hier.rpt]

# 冒烟断言: 5 个 MAC (up/d0/d1/ep0/ep1) + 3 个端口 TL 必须存在, 未被常量折叠
set macff [llength [get_cells -hier -quiet -filter {PRIMITIVE_GROUP == FLOP_LATCH && NAME =~ *u_mac*}]]
set maccnt [llength [get_cells -hier -quiet -filter {NAME =~ *u_mac* && IS_PRIMITIVE == 0}]]
set tlff  [llength [get_cells -hier -quiet -filter {PRIMITIVE_GROUP == FLOP_LATCH && NAME =~ *u_port*}]]
set totff [llength [get_cells -hier -filter {PRIMITIVE_GROUP == FLOP_LATCH}]]
set totlut [expr {[llength [get_cells -hier -quiet -filter {PRIMITIVE_GROUP == LUT}]] + \
                  [llength [get_cells -hier -quiet -filter {PRIMITIVE_GROUP == LUTRAM}]]}]
puts "SMOKE: total_ff=$totff mac_ff=$macff tl_ff=$tlff lut_cells=$totlut"
if {$macff < 2000 || $tlff < 300} {
    puts "PROJ_RESULT: FAIL smoke (MAC/端口 TL 被折叠: mac_ff=$macff tl_ff=$tlff)"
    exit 1
}
if {$STEP eq "synth"} {
    puts "PROJ_RESULT: PASS synth"
    exit 0
}

# ---- 实现 + bitstream ----
launch_runs impl_1 -to_step write_bitstream -jobs 4
wait_on_run impl_1
set st [get_property STATUS [get_runs impl_1]]
puts "==== impl: $st ===="
if {[string first "Complete" $st] < 0} { puts "PROJ_RESULT: FAIL impl ($st)"; exit 1 }

open_run impl_1
report_utilization -file [file join $work util_impl.rpt]
report_timing_summary -file [file join $work timing_impl.rpt]
set wns [get_property SLACK [get_timing_paths -delay_type max]]
set whs [get_property SLACK [get_timing_paths -delay_type min]]
puts "TIMING: WNS=$wns WHS=$whs"
set bit [glob -nocomplain [file join $work pcie_switch_a35t.runs impl_1 *.bit]]
puts "==== bit: $bit ===="
if {$wns < 0 || $whs < 0} {
    puts "PROJ_RESULT: FAIL timing (WNS=$wns WHS=$whs)"
    exit 1
}
puts "PROJ_RESULT: PASS impl (bitstream done)"
