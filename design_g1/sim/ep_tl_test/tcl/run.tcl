# -----------------------------------------------------------------------------
# run.tcl -- ep_tl_test: EP tl_cfg + tl_bar0 + doorbell/MSI unit test
#   vivado -mode batch -source tcl/run.tcl
# -----------------------------------------------------------------------------
proc emit {s} { puts $s }

set VIVADO "C:/Xilinx/Vivado/2019.1"
set bindir [file join $VIVADO bin]
set here [file normalize [file dirname [info script]]]
set tstdir [file normalize [file join $here ..]]
set srtdir [file normalize [file join $tstdir .. .. src]]
set tbdir [file join $tstdir tb]
set wdir [file join $tstdir tmp]

file mkdir $wdir
cd $wdir

set rtl_files [list \
    [file join $srtdir tl tl_cfg.v] \
    [file join $srtdir tl tl_bar0.v]]
set tb_files [list \
    [file join $tbdir tb_ep_tl.v]]

set flist [join [concat $rtl_files $tb_files] " "]

set fh [open [file join $wdir _comp.bat] w]
puts $fh "@echo off"
puts $fh "\"[file join $bindir xvlog]\" -work xil_defaultlib $flist"
close $fh
emit "==== compile ===="
if {[catch {exec cmd /c [file join $wdir _comp.bat] >& [file join $wdir xvlog.log]} e]} {
    emit "SIM_RESULT: FAIL xvlog error: $e"
    return
}

set fh [open [file join $wdir _elab.bat] w]
puts $fh "@echo off"
puts $fh "\"[file join $bindir xelab]\" -debug typical xil_defaultlib.tb_ep_tl -s tb_ep_tl"
close $fh
emit "==== elaborate ===="
if {[catch {exec cmd /c [file join $wdir _elab.bat] >& [file join $wdir xelab.log]} e]} {
    emit "SIM_RESULT: FAIL xelab error: $e"
    return
}

set fh [open [file join $wdir _sim.bat] w]
puts $fh "@echo off"
puts $fh "cd /d [file nativename $wdir]"
puts $fh "\"[file join $bindir xsim]\" tb_ep_tl -R"
close $fh
emit "==== simulate ===="
if {[catch {exec cmd /c [file join $wdir _sim.bat] > [file join $wdir simulate.log] 2>&1} e]} {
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
