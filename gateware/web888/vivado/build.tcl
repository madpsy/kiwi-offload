# SPDX-License-Identifier: GPL-3.0-or-later
# vivado -mode batch -source build.tcl -tclargs <receivers> <banks> <whole band 0|1> <oscillators in DSPs>, in the folder stage.sh lays
# out (after web888-ng-hw's fpga/vivado/build.tcl)
lassign $argv nddc nfir wb nacc
set jobs 6
set root [file normalize [file dirname [info script]]]
set build [file join $root build]
file mkdir $build
create_project -force w8 [file join $build vivado] -part xc7z010clg400-1
set_property target_language Verilog [current_project]
add_files [glob [file join $root rtl *.v]]
# the ADC clock: 129.6 MHz (7.716 ns) with the whole band, 122.88 MHz (8.138 ns) without (bridge/kw888_kb.c, w8_adc); the setup
# uncertainty below is margin on top
set period [expr {$wb ? 7.700 : 8.100}]
set tf [open [file join $build timing.xdc] w]
puts $tf "create_clock -period $period -name adc_clk \[get_ports adc_clk_p_i\]"
puts $tf "set_input_delay -clock adc_clk -max 4.000 \[get_ports {adc_dat_a_i\[*\] adc_ofl_i}\]"
puts $tf "set_input_delay -clock adc_clk -min 1.300 \[get_ports {adc_dat_a_i\[*\] adc_ofl_i}\]"
# (the whole-band image's fabric clock is 22.5 degrees late, w8_top.v: the data is caught by the edge after next, not 0.48 ns on)
if {$wb} { puts $tf "set_multicycle_path -setup 2 -from \[get_ports {adc_dat_a_i\[*\] adc_ofl_i}\]" }
puts $tf "set_clock_uncertainty -setup 0.400 \[get_clocks -of_objects \[get_pins -hierarchical -filter {NAME =~ *clkgen/pll/CLKOUT0}\]\]"
puts $tf "set_property BITSTREAM.GENERAL.COMPRESS TRUE \[current_design\]"
close $tf
add_files -fileset constrs_1 [list [file join $root web888.xdc] [file join $build timing.xdc]]
create_bd_design system
create_bd_cell -type ip -vlnv xilinx.com:ip:processing_system7 ps_0
set_property CONFIG.PCW_IMPORT_BOARD_PRESET [file join $root ps7_preset.xml] [get_bd_cells ps_0]
set_property -dict [list CONFIG.PCW_USE_M_AXI_GP0 {1} CONFIG.PCW_USE_S_AXI_HP3 {1} CONFIG.PCW_S_AXI_HP3_DATA_WIDTH {64} \
  CONFIG.PCW_USE_S_AXI_HP2 {1} CONFIG.PCW_S_AXI_HP2_DATA_WIDTH {64} \
  CONFIG.PCW_GPIO_EMIO_GPIO_ENABLE {1} CONFIG.PCW_GPIO_EMIO_GPIO_IO {8} \
  CONFIG.PCW_EN_RST0_PORT {1} CONFIG.PCW_EN_CLK0_PORT {1}] [get_bd_cells ps_0]
apply_bd_automation -rule xilinx.com:bd_rule:processing_system7 \
  -config {make_external "FIXED_IO, DDR" Master "Disable" Slave "Disable"} [get_bd_cells ps_0]
create_bd_cell -type module -reference w8_top core_0
set_property -dict [list CONFIG.BUILD_ID [expr 0x[clock format [clock seconds] -format %Y%m%d]] CONFIG.NDDC $nddc CONFIG.NFIR $nfir \
  CONFIG.WB $wb CONFIG.NACC $nacc] [get_bd_cells core_0]
connect_bd_intf_net [get_bd_intf_pins ps_0/M_AXI_GP0] [get_bd_intf_pins core_0/s_axi]
connect_bd_intf_net [get_bd_intf_pins core_0/m_axi] [get_bd_intf_pins ps_0/S_AXI_HP3]
connect_bd_intf_net [get_bd_intf_pins core_0/l_axi] [get_bd_intf_pins ps_0/S_AXI_HP2]
connect_bd_net [get_bd_pins core_0/clk_out] [get_bd_pins ps_0/M_AXI_GP0_ACLK] [get_bd_pins ps_0/S_AXI_HP3_ACLK] [get_bd_pins ps_0/S_AXI_HP2_ACLK]
connect_bd_net [get_bd_pins ps_0/FCLK_RESET0_N] [get_bd_pins core_0/ps_resetn]
connect_bd_net [get_bd_pins core_0/emio_gpio] [get_bd_pins ps_0/GPIO_I]
connect_bd_net [get_bd_pins ps_0/FCLK_CLK0] [get_bd_pins core_0/fclk]

# board ports: name direction msb (-1 = scalar)
foreach {name dir msb} {
  adc_clk_p_i I -1  adc_clk_n_i I -1  adc_dat_a_i I 15  adc_ofl_i I -1
  adc_pga_o   O -1  adc_dith_o  O -1  pps_i       I -1  antenna_o O 5  led_o O -1
} {
  if {$msb < 0} { create_bd_port -dir $dir $name } \
  else          { create_bd_port -dir $dir -from $msb -to 0 $name }
  connect_bd_net [get_bd_ports $name] [get_bd_pins core_0/$name]
}

# address map: registers at 0x40000000 (64 MB window), HP ports see DDR
assign_bd_address -target_address_space /ps_0/Data \
  -offset 0x40000000 -range 64M [get_bd_addr_segs core_0/s_axi/reg0]
assign_bd_address

validate_bd_design
save_bd_design

set wrapper [make_wrapper -files [get_files system.bd] -top]
add_files -norecurse $wrapper
set_property top system_wrapper [current_fileset]

# ---------------------------------------------------------------- synthesise
# first on its own: a per-module utilisation report even if placement
# fails (a resource over-used)
launch_runs synth_1 -jobs $jobs
wait_on_run synth_1
if {[get_property PROGRESS [get_runs synth_1]] ne "100%"} {
  error "synthesis failed"
}
open_run synth_1
report_utilization -hierarchical -hierarchical_depth 6 \
  -file [file join $build synth_utilization_hier.txt]
report_utilization -file [file join $build synth_utilization.txt]
# each memory's mapping (block or distributed), where the tool has it
catch {report_ram_utilization -detail -file [file join $build synth_utilization_ram.txt]}
close_design

# ---------------------------------------------------------------- implement
set strat Performance_ExplorePostRoutePhysOpt; if {[info exists env(W8_STRAT)]} { set strat $env(W8_STRAT) }
set_property strategy $strat [get_runs impl_1]
launch_runs impl_1 -to_step write_bitstream -jobs $jobs
wait_on_run impl_1

if {[get_property PROGRESS [get_runs impl_1]] ne "100%"} {
  error "implementation failed"
}

open_run impl_1
report_utilization    -file [file join $build utilization.txt]
report_timing_summary -file [file join $build timing.txt]
report_timing -setup -max_paths 50 -nworst 1 -sort_by group -file [file join $build timing_paths.txt]
set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
puts "WNS: $wns ns"
set whs [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -hold]]
puts "WHS: $whs ns"

# the PS7 initialisation for our own boot loader (U-Boot SPL / FSBL):
# DDR, MIO and clocks as this design configures the PS
foreach f [glob -nocomplain [file join $build vivado w8.gen sources_1 bd system ip * ps7_init*]] {
  file copy -force $f $build
}

set bit [glob [file join $build vivado w8.runs impl_1 *.bit]]
file copy -force $bit [file join $build web888.bit]
puts "bitstream: [file join $build web888.bit] (BUILD_ID )"
if {$wns < 0 || $whs < 0} { puts "WARNING: timing not met" }
