@echo off
REM dl_test: P3 DLL verification (EP softcore vs behavioral mini-RC stub)
REM usage: run.bat [-timeout_us N]
setlocal
set VIVADO=%XILINX_VIVADO%
if "%VIVADO%"=="" set VIVADO=C:\Xilinx\Vivado\2019.1
set PATH=%VIVADO%\bin;%PATH%
tclsh tcl\run.tcl %*
endlocal
