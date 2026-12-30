@echo off
setlocal
if "%XILINX_VIVADO%"=="" set XILINX_VIVADO=C:\Xilinx\Vivado\2019.1
if "%PCIE_WORK%"=="" set PCIE_WORK=%~dp0work
"%XILINX_VIVADO%\bin\vivado.bat" -mode batch -nojournal -nolog -source "%~dp0make_proj.tcl" -tclargs %*
