## ============================================================================
## switch_a35t.xdc -- Gen1 x1 三端口交换机板级约束 (XC7A35T-FGG484-2 NIC 卡)
##
## 引脚与单 EP 参考工程 (design_g1/constraints/pcie_ep_a35t.xdc) 完全一致:
##   上行端口仍用 GT lane0 -> GTPE2_CHANNEL_X0Y3, 2 个下行端口只到 PIPE,
##   不占用 GT / 不引出引脚。
##
## 说明: 本文件只描述"上行 PHY + LED + 复位"; down0/down1 是片内 PIPE 互联,
##       无板级 IO, 因此不需要额外引脚约束。
## ============================================================================

## ---- PCIe 参考时钟 100MHz 差分 (IBUFDS_GTE2, bank 216, MGTREFCLK0) ----
set_property PACKAGE_PIN F6 [get_ports sys_clk_p]
set_property PACKAGE_PIN E6 [get_ports sys_clk_n]
create_clock -period 10.000 -name pcie_refclk [get_ports sys_clk_p]

## GT 通道 TXOUTCLK 手工锚定 (TXOUTCLKSEL=3 参考直出 = 100MHz),
## 之后 MMCM 输出 (PCLK 125MHz) 由 Vivado 自动派生
create_clock -period 10.000 -name gt_txoutclk [get_pins u_phy/u_pipe/gtpe2_channel_i/TXOUTCLK]

## ---- 系统复位 ----
set_property PACKAGE_PIN C13 [get_ports sys_rst_n]
set_property IOSTANDARD LVCMOS33 [get_ports sys_rst_n]

## ---- LED ----
set_property PACKAGE_PIN E22 [get_ports led_link]
set_property IOSTANDARD LVCMOS33 [get_ports led_link]
set_property PACKAGE_PIN D22 [get_ports led_active]
set_property IOSTANDARD LVCMOS33 [get_ports led_active]
set_false_path -to [get_ports led_link]
set_false_path -to [get_ports led_active]

## ---- GT lane0 -> GTP 通道 3 (X0Y3) ----
## 板卡原理图 (U5H BANK216) 实测映射:
##   PCIE_TX0_P/N = MGTPTXP3/N3_216 = D7/C7  -> channel 3
##   PCIE_RX0_P/N = MGTPRXP3/N3_216 = D9/C9  -> channel 3
set_property LOC GTPE2_CHANNEL_X0Y3 [get_cells -hier gtpe2_channel_i]

## ---- 全局 ----
set_property CFGBVS VCCO [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]
set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 4 [current_design]
