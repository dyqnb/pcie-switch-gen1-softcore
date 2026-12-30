# -----------------------------------------------------------------------------
# run.tcl -- dl_test: P3 DLL verification (EP softcore vs behavioral mini-RC stub)
# Pure-script (no GUI), invoked by run.bat
# -----------------------------------------------------------------------------
set ::CH {}
proc emit {s} {
    puts $s
    if {$::CH ne ""} { puts $::CH $s }
}

if {[info exists env(XILINX_VIVADO)]} {
    set VIVADO $env(XILINX_VIVADO)
} else {
    set VIVADO "C:/Xilinx/Vivado/2019.1"
}
set bindir [file join $VIVADO bin]
set here [file normalize [file dirname [info script]]]
set dldir [file normalize [file join $here ..]]
set srtdir [file normalize [file join $dldir .. .. src]]
set tbdir [file join $dldir tb]
set wdir [file join $dldir tmp]

file mkdir $wdir
cd $wdir

# ---- args (cmd.exe splits plusargs at '=', reassemble) ----
set rawargs $argv
set plus {}
set i 0
while {$i < [llength $rawargs]} {
    set a [lindex $rawargs $i]
    if {[string index $a 0] eq "+"} {
        set name [string range $a 1 end]
        set nxt [expr {$i + 1 < [llength $rawargs] ? [lindex $rawargs [expr {$i + 1}]] : ""}]
        if {$nxt ne "" && [string index $nxt 0] ne "+"} {
            lappend plus "+$name=$nxt"
            set i [expr {$i + 2}]
        } else {
            lappend plus "+$name"
            set i [expr {$i + 1}]
        }
    } else {
        set i [expr {$i + 1}]
    }
}
emit "==== dl_test: args = $plus ===="

set rtl_files [list \
    [file join $srtdir common pcie_ep_params.vh] \
    [file join $srtdir dl dl_fc.v] \
    [file join $srtdir dl dl_rx.v] \
    [file join $srtdir dl dl_tx.v] \
    [file join $srtdir dl dl_top.v] \
    [file join $srtdir mac ts_gen.v] \
    [file join $srtdir mac frame_enc.v] \
    [file join $srtdir mac frame_dec.v] \
    [file join $srtdir mac ts_chk.v] \
    [file join $srtdir mac ltssm.v] \
    [file join $srtdir mac pcie_ep_mac.v] \
    [file join $srtdir tl tl_cfg.v] \
    [file join $srtdir tl tl_bar0.v]]
set tb_files [list \
    [file join $tbdir rc_dll_stub.v] \
    [file join $tbdir tb_dl_test.v]]

set flist [join [concat $rtl_files $tb_files] " "]
set idirs "-i [file join $srtdir dl] -i [file join $srtdir common]"
set defs ""

set ::CH [open [file join $wdir _run_compile.bat] w]
puts $::CH "@echo off"
puts $::CH "\"[file join $bindir xvlog]\" -work xil_defaultlib $defs $idirs $flist"
close $::CH
set ::CH {}
emit "==== compile ===="
if {[catch {exec cmd /c [file join $wdir _run_compile.bat] >& [file join $wdir xvlog.log]} e]} {
    emit "SIM_RESULT: FAIL xvlog error: $e"
    return
}

set ::CH [open [file join $wdir _run_elab.bat] w]
puts $::CH "@echo off"
puts $::CH "\"[file join $bindir xelab]\" -debug typical xil_defaultlib.tb_dl_test -s tb_dl"
close $::CH
set ::CH {}
emit "==== elaborate ===="
if {[catch {exec cmd /c [file join $wdir _run_elab.bat] >& [file join $wdir xelab.log]} e]} {
    emit "SIM_RESULT: FAIL xelab error: $e"
    return
}

set plist [join $plus " "]
set ::CH [open [file join $wdir _run_sim.bat] w]
puts $::CH "@echo off"
puts $::CH "cd /d [file nativename $wdir]"
puts $::CH "\"[file join $bindir xsim]\" tb_dl -R $plist"
close $::CH
set ::CH {}
emit "==== simulate ===="
emit "PROBE: 监控 EP 发送 LFSR (SDP 时刻)"
if {[catch {exec cmd /c [file join $wdir _run_sim.bat] > [file join $wdir simulate.log] 2>&1} e]} {
    emit "SIM_RESULT: FAIL xsim error: $e"
    return
}

# ---- summary ----
set log [open [file join $wdir simulate.log] r]
set data [read $log]
close $log
foreach line [split $data \n] {
    if {[string first "SIM_RESULT" $line] >= 0} {
        emit $line
    }
}
