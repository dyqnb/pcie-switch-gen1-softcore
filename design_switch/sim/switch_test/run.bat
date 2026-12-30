@echo off
setlocal
if "%XILINX_VIVADO%"=="" set XILINX_VIVADO=C:\Xilinx\Vivado\2019.1
"%XILINX_VIVADO%\bin\vivado.bat" -mode batch -nojournal -nolog -source "%~dp0tcl\run.tcl"
