# -----------------------------------------------------------------------------
# run.tcl -- switch TL 缁狙冨礋閸忓啯绁寸拠?(3 缁旑垰褰?+ 閻晠妯€, 閺冪娀鎽肩捄顖氱湴)
# 閻劍纭? xsim 閻?run.bat 鐠嬪啰鏁?# -----------------------------------------------------------------------------
set ::CH ""
proc emit {s} { puts $s }

if {[info exists env(XILINX_VIVADO)]} {
    set VIVADO $env(XILINX_VIVADO)
} else {
    set VIVADO "C:/Xilinx/Vivado/2019.1"
}
set bindir [file join $VIVADO bin]
set here   [file normalize [file dirname [info script]]]
set simdir [file normalize [file join $here ..]]
set root   [file normalize [file join $simdir .. ..]]
set rtldir [file join $root rtl]
set tbdir  [file join $simdir tb]
set wdir   [file join $here work]

file mkdir $wdir
cd $wdir

set srcs [list \
    [file join $rtldir tl switch_cfg_type1.v] \
    [file join $rtldir port switch_port_tl.v] \
    [file join $rtldir fabric switch_fabric.v] \
    [file join $simdir tb_switch_tl.v] ]

puts "== xvlog =="
if {[catch {exec [file join $bindir xvlog.bat] -i $rtldir {*}$srcs 2>@1} out]} {
    puts $out
    puts "XVLOG FAILED"
    exit 1
}
puts $out

puts "== xelab =="
if {[catch {exec [file join $bindir xelab.bat] tb_switch_tl -s tb_sw 2>@1} out]} {
    puts $out
    puts "XELAB FAILED"
    exit 1
}
puts $out

puts "== xsim =="
if {[catch {exec [file join $bindir xsim.bat] tb_sw -R 2>@1} out]} {
    puts $out
    puts "XSIM FAILED"
    exit 1
}
puts $out

if {[string first "SW_TL_RESULT: PASS" $out] >= 0} {
    puts "RESULT: PASS"
} else {
    puts "RESULT: FAIL"
    exit 2
}
