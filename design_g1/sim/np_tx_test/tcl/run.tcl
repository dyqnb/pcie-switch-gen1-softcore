# -----------------------------------------------------------------------------
# run.tcl -- np_tx_test: dl_tx NP 发送单元测试
#   vivado -mode batch -source tcl/run.tcl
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
set tstdir [file normalize [file join $here ..]]
set srtdir [file normalize [file join $tstdir .. .. src]]
set tbdir [file join $tstdir tb]
set wdir [file join $tstdir tmp]

file mkdir $wdir
cd $wdir

set rtl_files [list \
    [file join $srtdir dl dl_tx.v]]
set tb_files [list \
    [file join $tbdir tb_np_tx.v]]

set flist [join [concat $rtl_files $tb_files] " "]
set idirs "-i [file join $srtdir dl] -i [file join $srtdir common]"

set ::CH [open [file join $wdir _run_compile.bat] w]
puts $::CH "@echo off"
puts $::CH "\"[file join $bindir xvlog]\" -work xil_defaultlib $idirs $flist"
close $::CH
set ::CH {}
emit "==== compile ===="
if {[catch {exec cmd /c [file join $wdir _run_compile.bat] >& [file join $wdir xvlog.log]} e]} {
    emit "SIM_RESULT: FAIL xvlog error: $e"
    return
}

set ::CH [open [file join $wdir _run_elab.bat] w]
puts $::CH "@echo off"
puts $::CH "\"[file join $bindir xelab]\" -debug typical xil_defaultlib.tb_np_tx -s tb_np"
close $::CH
set ::CH {}
emit "==== elaborate ===="
if {[catch {exec cmd /c [file join $wdir _run_elab.bat] >& [file join $wdir xelab.log]} e]} {
    emit "SIM_RESULT: FAIL xelab error: $e"
    return
}

set ::CH [open [file join $wdir _run_sim.bat] w]
puts $::CH "@echo off"
puts $::CH "cd /d [file nativename $wdir]"
puts $::CH "\"[file join $bindir xsim]\" tb_np -R"
close $::CH
set ::CH {}
emit "==== simulate ===="
if {[catch {exec cmd /c [file join $wdir _run_sim.bat] > [file join $wdir simulate.log] 2>&1} e]} {
    emit "SIM_RESULT: FAIL xsim error: $e"
    return
}

set log [open [file join $wdir simulate.log] r]
set data [read $log]
close $log
set result "FAIL"
set detail "no SIM_RESULT line in simulate.log"
foreach line [split $data \n] {
    if {[regexp {SIM_RESULT: (PASS|FAIL)\s*(.*)$} $line -> r d]} {
        set result $r
        set detail $d
    }
}
emit "SIM_RESULT: $result $detail"
exit [expr {$result eq "PASS" ? 0 : 1}]
