# -----------------------------------------------------------------------------
# run.tcl -- switch 閸忋劍鐖ら柧鎹愮熅鐠侇厾绮屽ù瀣槸 (RC stub <-> switch_core <-> EP0/EP1)
# -----------------------------------------------------------------------------
if {[info exists env(XILINX_VIVADO)]} {
    set VIVADO $env(XILINX_VIVADO)
} else {
    set VIVADO "C:/Xilinx/Vivado/2019.1"
}
set bindir [file join $VIVADO bin]
set here   [file normalize [file dirname [info script]]]
set simdir [file normalize [file join $here ..]]
set root   [file normalize [file join $simdir .. ..]]
set g1     [file normalize [file join $root .. design_g1 src]]
set rtldir [file join $root rtl]
set wdir   [file join $here work]

file mkdir $wdir
cd $wdir

set srcs [list \
    [file join $g1 mac pcie_ep_mac.v] \
    [file join $g1 mac ltssm.v] \
    [file join $g1 mac frame_enc.v] \
    [file join $g1 mac frame_dec.v] \
    [file join $g1 mac ts_chk.v] \
    [file join $g1 mac ts_gen.v] \
    [file join $g1 dl dl_top.v] \
    [file join $g1 dl dl_fc.v] \
    [file join $g1 dl dl_rx.v] \
    [file join $g1 dl dl_tx.v] \
    [file join $g1 tl tl_cfg.v] \
    [file join $g1 tl tl_bar0.v] \
    [file join $rtldir tl switch_cfg_type1.v] \
    [file join $rtldir port switch_port_tl.v] \
    [file join $rtldir fabric switch_fabric.v] \
    [file join $rtldir ep ep_softcore.v] \
    [file join $rtldir top switch_core.v] \
    [file normalize [file join $root .. design_g1 sim dl_test tb rc_dll_stub.v]] \
    [file join $simdir tb_switch_link.v] ]

set incs [list [file join $g1 common] [file join $g1 mac] [file join $g1 dl] [file join $g1 phy]]

puts "== xvlog =="
set fsim 1
if {[info exists env(SW_FAST_SIM)]} { set fsim $env(SW_FAST_SIM) }
set base "sw_link"
if {$fsim == 0} { set base "sw_link_rt" }
puts "FAST_SIM=$fsim"

set all_pass 1
# solo = 只有交换机, 下行无对端 (switch_only 上板镜像)
# iso  = 交换机 + 外部 EP (证明 3 端口交换功能, EP 不在 DUT 内)
# demo = 交换机 + 片内 EP (上板 demo 镜像)
# SW_MODES 可只跑子集, 例如 $env:SW_MODES='solo' (默认全跑)
set modes {solo iso demo}
if {[info exists env(SW_MODES)] && $env(SW_MODES) ne ""} { set modes $env(SW_MODES) }
puts "MODES=$modes"
foreach mode $modes {
    set a {}
    set plus {}
    if {$mode eq "solo"} {
        lappend a -d SW_SOLO
        lappend plus -testplusarg SOLO
        lappend plus -testplusarg SW_BUS1
    } elseif {$mode eq "iso"} {
        lappend a -d SW_NO_EP
        lappend plus -testplusarg SWITCH
    } else {
        lappend plus -testplusarg SWITCH
        lappend plus -testplusarg SW_BUS1
    }
    if {$fsim == 0} { lappend a -d SW_RT }
    foreach i $incs { lappend a -i $i }

    puts "== xvlog ($mode) =="
    if {[catch {exec [file join $bindir xvlog.bat] {*}$a {*}$srcs 2>@1} out]} {
        puts $out
        puts "XVLOG FAILED"
        exit 1
    }

    set snap "${base}_${mode}"
    puts "== xelab ($mode) snapshot=$snap =="
    if {[catch {exec [file join $bindir xelab.bat] tb_switch_link -s $snap 2>@1} out]} {
        puts $out
        puts "XELAB FAILED"
        exit 1
    }

    puts "== xsim ($mode) =="
    if {[catch {exec [file join $bindir xsim.bat] $snap -R {*}$plus 2>@1} out]} {
        puts $out
        puts "XSIM FAILED"
        exit 1
    }
    puts $out

    if {$mode eq "solo"} {
        set need [list {SW_SOLO: PASS} {SW_SOLO_LINK: PASS} {SW_SOLO_RC: PASS}]
    } else {
        set need [list {SW_LINK: PASS} {SW_TL_E2E: PASS}]
    }
    set ok 1
    foreach n $need {
        if {[string first $n $out] < 0} { set ok 0 }
    }
    if {$ok} {
        puts "MODE $mode: PASS"
    } else {
        puts "MODE $mode: FAIL"
        set all_pass 0
    }
}

if {$all_pass} {
    puts "RESULT: PASS"
} else {
    puts "RESULT: FAIL"
    exit 2
}
