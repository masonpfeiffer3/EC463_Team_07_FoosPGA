# =============================================================================
#  add_goalie_direct.tcl -- BACKUP build (no PCB): goalie_direct_axi into a
#  NEW Vivado project, drive wired straight to Pmod J2 (BACKUP_DIRECT.md)
# =============================================================================
#  Usage: File > Project > New, RTL project, no sources, board = Kria KV260
#  (a separate project from goalie_axis.xpr, so the two XDCs never meet), then
#  in the Tcl console:
#      source <path>/vivado/add_goalie_direct.tcl
#  It adds the RTL + goalie_direct.xdc, builds block design 'goalie_direct'
#  with the KV260 PS (pl_clk0 = 100 MHz), connects s_axi to M_AXI_HPM0_FPD,
#  makes the 8 Pmod pins external, assigns the address, makes the wrapper.
#  Then: Generate Bitstream, and copy the .bit + .hwh (same base name, e.g.
#  foospga_direct.bit / .hwh) to the KV260.
# =============================================================================

# Find the package root: the folder that contains rtl/ (works whether this
# script sits in vivado/ or was copied one folder up).
set here [file normalize [file dirname [info script]]]
set root ""
foreach cand [list $here [file dirname $here]] {
    if {[file isdirectory [file join $cand rtl]] && [llength [glob -nocomplain [file join $cand rtl top *.v]]] > 0} {
        set root $cand; break
    }
}
if {$root eq ""} { error "goalie: can't find the rtl/ folder next to or above $here" }
if {![info exists GOALIE_SLOW]} { set GOALIE_SLOW 0 }
puts "goalie: package at $root, DIRECT build, SLOW_TEST = $GOALIE_SLOW"
if {[llength [get_files -quiet goalie_pcb.xdc]] > 0} {
    error "goalie: this project already has goalie_pcb.xdc (the PCB build). Make a NEW project for the direct build."
}

# ---- 1. files ---------------------------------------------------------------
proc add_if_missing {fileset files} {
    foreach f $files {
        if {[llength [get_files -quiet -of_objects [get_filesets $fileset] $f]] == 0} {
            add_files -fileset $fileset -norecurse $f
        }
    }
}
add_if_missing sources_1 [list $root/rtl/top/goalie_direct_axi.v $root/rtl/motion/goalie_axis_core.v \
                               $root/rtl/motion/goalie_profile.v $root/rtl/motion/goalie_step_gen.v]
add_if_missing constrs_1 [list $root/constraints/goalie_direct.xdc]
add_if_missing sim_1     [list $root/tb/top/tb_goalie_direct.v]
set_property top tb_goalie_direct [get_filesets sim_1]
update_compile_order -fileset sources_1
puts "goalie: files added"

# ---- 2. block design --------------------------------------------------------
set new_bd 0
if {[current_bd_design -quiet] eq ""} {
    set bds [get_files -quiet *.bd]
    if {[llength $bds] > 1} { error "goalie: [llength $bds] block designs in this project; open the one to use, then re-run" }
    if {[llength $bds] == 1} {
        open_bd_design [lindex $bds 0]
    } else {
        # ---- standalone bench project: build a minimal PS block design ----
        if {[get_property board_part [current_project]] eq ""} {
            error "goalie: this project has no board set. Create it with the KV260 board selected\
                   (Project Settings > General > Project device > Boards > Kria KV260), then re-run."
        }
        create_bd_design goalie_direct
        set ps [create_bd_cell -type ip -vlnv xilinx.com:ip:zynq_ultra_ps_e zynq_ultra_ps_e_0]
        apply_bd_automation -rule xilinx.com:bd_rule:zynq_ultra_ps_e -config {apply_board_preset "1"} $ps
        # One AXI master (HPM0 FPD) and two fabric clocks; turn the other
        # masters off so their clock pins don't need connecting.
        set_property -dict [list \
            CONFIG.PSU__USE__M_AXI_GP0 {1} CONFIG.PSU__USE__M_AXI_GP1 {0} CONFIG.PSU__USE__M_AXI_GP2 {0} \
            CONFIG.PSU__FPGA_PL0_ENABLE {1} CONFIG.PSU__CRL_APB__PL0_REF_CTRL__FREQMHZ {100} \
            CONFIG.PSU__FPGA_PL1_ENABLE {1} CONFIG.PSU__CRL_APB__PL1_REF_CTRL__FREQMHZ {200} \
        ] $ps
        set new_bd 1
        puts "goalie: created block design goalie_direct with the KV260 PS"
    }
}
set ps [get_bd_cells -quiet -filter {VLNV =~ "*zynq_ultra_ps_e*"}]
if {[llength $ps] != 1} { error "goalie: expected one Zynq UltraScale+ PS block, found [llength $ps]" }

if {[llength [get_bd_pins -quiet $ps/pl_clk0]] == 0} {
    error "goalie: $ps/pl_clk0 is not enabled (100 MHz PL Fabric Clock 0)."
}
if {[llength [get_bd_cells -quiet goalie_pcb_axi_0]] > 0} {
    error "goalie: this block design has the PCB build (goalie_pcb_axi_0). Use a NEW project for the direct build."
}

set cell [get_bd_cells -quiet goalie_direct_axi_0]
if {$cell eq ""} {
    set cell [create_bd_cell -type module -reference goalie_direct_axi goalie_direct_axi_0]
    puts "goalie: module reference added"
}
set_property CONFIG.SLOW_TEST $GOALIE_SLOW $cell

# AXI: let Vivado's connection automation wire it to HPM0 (adds or reuses the
# SmartConnect and proc_sys_reset), clocked like the other HPM0 slaves.
if {[llength [get_bd_intf_nets -quiet -of_objects [get_bd_intf_pins $cell/s_axi]]] == 0} {
    apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config [list \
        Master "$ps/M_AXI_HPM0_FPD" Slave "$cell/s_axi" \
        Clk_master {Auto} Clk_slave {Auto} Clk_xbar {Auto} \
        intc_ip {Auto} master_apm {0}] [get_bd_intf_pins $cell/s_axi]
    puts "goalie: s_axi connected to M_AXI_HPM0_FPD"
}

# Pmod pins -> top-level ports named exactly as in goalie_direct.xdc
foreach p {pmod_step_n pmod_dir_n pmod_srv_on pmod_alm_clr pmod_do1_n pmod_estop_n pmod_home_n pmod_lim_n} {
    if {[llength [get_bd_ports -quiet $p]] == 0} {
        make_bd_pins_external -name $p [get_bd_pins $cell/$p]
    }
}

assign_bd_address -quiet
set seg [get_bd_addr_segs -quiet -of_objects [get_bd_addr_spaces $ps/Data] -filter {NAME =~ "*goalie*"}]
if {$seg ne ""} {
    puts "goalie: AXI base address = [get_property OFFSET $seg]  (PYNQ reads this from the .hwh)"
}

# Check the AXI clock really is the 100 MHz one (the motion timing assumes it)
set axi_clk_net [get_bd_nets -quiet -of_objects [get_bd_pins $cell/s_axi_aclk]]
set drivers [get_bd_pins -quiet -of_objects $axi_clk_net -filter {DIR == O}]
puts "goalie: s_axi_aclk driven by $drivers   (must be $ps/pl_clk0, 100 MHz)"

# HPM0's own clock pin must be on pl_clk0 (automation normally does this)
if {[llength [get_bd_nets -quiet -of_objects [get_bd_pins -quiet $ps/maxihpm0_fpd_aclk]]] == 0} {
    connect_bd_net [get_bd_pins $ps/pl_clk0] [get_bd_pins $ps/maxihpm0_fpd_aclk]
}

validate_bd_design
save_bd_design

if {$new_bd} {
    set bdf [get_files goalie_direct.bd]
    set wrapper [make_wrapper -files $bdf -top]
    add_files -norecurse $wrapper
    set_property top goalie_direct_wrapper [current_fileset]
    update_compile_order -fileset sources_1
    puts "goalie: HDL wrapper added and set as top"
}
puts "goalie: done. Regenerate the HDL wrapper if Vivado doesn't manage it, then build the bitstream."
puts "goalie: only goalie_direct.xdc may constrain the Pmod pins in this project."
