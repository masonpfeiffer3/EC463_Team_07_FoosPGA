# =============================================================================
# add_foos_goalie.tcl  --  put the goalie (strategy + motor) into the FoosPGA
#                          block design, next to vision_tracker_0
# =============================================================================
#
# WHAT IT DOES
#   1. Adds the goalie Verilog (hw/rtl/goalie/) and the Pmod XDC
#      (hw/constraints/goalie_pcb.xdc) to the project.
#   2. Uses vision_tracker_0's trk_conf output (the tracker's confidence k) if
#      the block has it; otherwise ties trk_k to CONST_K (5) with a constant.
#   3. Adds ONE block, foos_goalie_axi_0, and connects:
#        s_axi          -> the same SmartConnect as vision_tracker_0, at 0xA000_0000
#        s_axi_aclk     -> pl_clk0 (100 MHz), reset from pl_clk0's reset block
#        ser_clk        -> pl_clk1 (200 MHz)
#        vis_clk, trk_* -> vision_tracker_0 (its clock and outputs)
#        8 Pmod pins    -> external ports (names = goalie_pcb.xdc)
#      disp_* are left open for now (display markers come in the next step).
#   4. Validates and saves. BUILD = 1 also builds and reports WNS.
#
# HOW TO RUN
#   1. Copy the files from this zip into the repo:
#        hw/rtl/goalie/*.v                  (new folder)
#        hw/rtl/vision/tracker/vision_tracker.v   (replaces v6: + trk_conf)
#        hw/constraints/goalie_pcb.xdc
#        sw/scripts/add_foos_goalie.tcl
#   2. Open the project and the block design. SAVE A COPY FIRST.
#   3. Tcl Console:  source <path>/sw/scripts/add_foos_goalie.tcl
#   If it stops with an error, nothing after that point was changed.
# =============================================================================

# ----------------------------- settings --------------------------------------
set REPO    [file normalize [file join [file dirname [info script]] .. ..]]
set RTL_DIR [file join $REPO hw rtl goalie]
set XDC     [file join $REPO hw constraints goalie_pcb.xdc]
set FILES   {foos_goalie_axi.v goalie_strategy.v goalie_axis_core.v goalie_profile.v
             goalie_step_gen.v pcb_chain_io.v}
set ADDRESS 0xA0000000  ;# goalie.py / goalie_auto.py --base
set BUILD   0           ;# 1 = also build the bitstream and print the timing summary
set CONST_K 5           ;# trk_k value used when vision_tracker_0 has no trk_conf pin
                         ;# (5 = trust every prediction fully; no ramp-up on early sightings)
# -----------------------------------------------------------------------------

proc say  {msg} { puts "### add_foos_goalie: $msg" }
proc fail {msg} { puts "### add_foos_goalie: ERROR: $msg"; error $msg }

# connect pin "from" to pin "to", reusing the net "from" is already on
proc hook {from to} {
    set fp [get_bd_pins -quiet $from]
    set tp [get_bd_pins -quiet $to]
    if {$fp eq ""} { fail "pin $from not found" }
    if {$tp eq ""} { fail "pin $to not found" }
    set n [get_bd_nets -quiet -of_objects $fp]
    if {$n eq ""} { connect_bd_net $fp $tp } else { connect_bd_net -net $n $tp }
}

# ---------------------------------------------------------------------------
# 0. Checks
# ---------------------------------------------------------------------------
foreach f $FILES {
    if {![file exists [file join $RTL_DIR $f]]} { fail "can't find [file join $RTL_DIR $f]" }
}
if {![file exists $XDC]} { fail "can't find $XDC" }
if {[current_bd_design -quiet] eq ""} { fail "no block design is open" }
if {[llength [get_bd_cells -quiet foos_goalie_axi_0]]} {
    fail "foos_goalie_axi_0 is already in the design -- this script has been run before"
}
set vt [get_bd_cells -quiet vision_tracker_0]
if {$vt eq ""} { fail "no vision_tracker_0 in this block design" }
set nconn 0
foreach p [get_bd_pins -quiet $vt/*] { if {[get_bd_nets -quiet -of_objects $p] ne ""} { incr nconn } }
if {$nconn < 10} { fail "vision_tracker_0 has only $nconn connected pins -- this block design isn't the working camera design" }
if {[get_bd_intf_nets -quiet -of_objects [get_bd_intf_pins -quiet $vt/s_axi]] eq ""} { fail "vision_tracker_0/s_axi is not connected" }
say "vision_tracker_0: $nconn connected pins, s_axi connected"
set zynq [get_bd_cells -quiet -filter {VLNV =~ "*zynq_ultra_ps_e*"}]
if {$zynq eq ""} { fail "couldn't find the Zynq MPSoC block" }
foreach clk {pl_clk0 pl_clk1} {
    if {[llength [get_bd_pins -quiet $zynq/$clk]] == 0} { fail "$zynq/$clk is not enabled" }
}
set f0 [get_property CONFIG.FREQ_HZ [get_bd_pins $zynq/pl_clk0]]
set f1 [get_property CONFIG.FREQ_HZ [get_bd_pins $zynq/pl_clk1]]
say "pl_clk0 = $f0 Hz, pl_clk1 = $f1 Hz (want ~100 MHz and ~200 MHz)"
foreach p {pmod_sclk pmod_sdo pmod_sdi pmod_strobe pmod_out_en pmod_enc_clk pmod_enc_mosi pmod_enc_miso} {
    if {[llength [get_bd_ports -quiet $p]]} { fail "a port called $p already exists (old Pmod design?)" }
}

# ---------------------------------------------------------------------------
# 1. Files
# ---------------------------------------------------------------------------
foreach f $FILES {
    set p [file normalize [file join $RTL_DIR $f]]
    if {[llength [get_files -quiet $p]] == 0} { add_files -norecurse -fileset sources_1 $p }
}
if {[llength [get_files -quiet [file normalize $XDC]]] == 0} {
    add_files -norecurse -fileset constrs_1 [file normalize $XDC]
}
update_compile_order -fileset sources_1
say "added [join $FILES {, }] and goalie_pcb.xdc"

# ---------------------------------------------------------------------------
# 2. Tracker confidence: use trk_conf if the block has it, else a constant
#    (no refresh here: refreshing the module can drop its connections)
# ---------------------------------------------------------------------------
set have_conf [llength [get_bd_pins -quiet $vt/trk_conf]]
if {$have_conf} { say "vision_tracker_0 has trk_conf" } else { say "WARNING: vision_tracker_0 has no trk_conf pin, trk_k will be tied to $CONST_K" }

# ---------------------------------------------------------------------------
# 3. The goalie block
# ---------------------------------------------------------------------------
set g [create_bd_cell -type module -reference foos_goalie_axi foos_goalie_axi_0]

# clocks + reset: pl_clk0 and the reset block that runs on it
hook $zynq/pl_clk0 $g/s_axi_aclk
hook $zynq/pl_clk1 $g/ser_clk
set rst ""
foreach r [get_bd_cells -quiet -filter {VLNV =~ "*proc_sys_reset*"}] {
    set n [get_bd_nets -quiet -of_objects [get_bd_pins $r/slowest_sync_clk]]
    if {$n ne "" && $n eq [get_bd_nets -of_objects [get_bd_pins $zynq/pl_clk0]]} { set rst $r }
}
if {$rst eq ""} { fail "couldn't find a proc_sys_reset on pl_clk0" }
hook $rst/peripheral_aresetn $g/s_axi_aresetn
say "clocks: s_axi_aclk = pl_clk0, ser_clk = pl_clk1, reset from $rst"

# tracker outputs (they also go to the display; this just adds a load)
hook $vt/clk $g/vis_clk
foreach {from to} {trk_valid trk_valid  trk_state trk_state  trk_x trk_x  trk_y trk_y
                   pred_valid pred_valid  pred_y pred_y} {
    hook $vt/$from $g/$to
}
if {$have_conf} {
    hook $vt/trk_conf $g/trk_k
} else {
    # same constant IP the design already uses (xlconstant_0 etc.)
    set cv ""
    foreach cc [get_bd_cells -quiet -filter {VLNV =~ "*:xlconstant:*" || VLNV =~ "*:ilconstant:*"}] { set cv [get_property VLNV $cc] }
    if {$cv eq ""} { set cv [lindex [lsort [get_ipdefs -quiet -filter {VLNV =~ "xilinx.com:ip:xlconstant:*"}]] end] }
    if {$cv eq ""} { fail "couldn't find the constant IP (xlconstant)" }
    set kc [create_bd_cell -type ip -vlnv $cv goalie_trk_k_const]
    set_property -dict [list CONFIG.CONST_WIDTH 4 CONFIG.CONST_VAL $CONST_K] $kc
    connect_bd_net [get_bd_pins $kc/dout] [get_bd_pins $g/trk_k]
}
if {$have_conf} { set ksrc "vision_tracker_0/trk_conf" } else { set ksrc "constant $CONST_K" }
say "vision_tracker_0 -> foos_goalie_axi_0: clk, trk_valid/state/x/y, pred_valid/y;  trk_k <- $ksrc"

# AXI: the SmartConnect vision_tracker_0 hangs off
set smc ""
foreach p [get_bd_intf_pins -of_objects [get_bd_intf_nets -of_objects [get_bd_intf_pins $vt/s_axi]]] {
    set owner [get_bd_cells -of_objects $p]
    if {$owner ne $vt} { set smc $owner }
}
if {$smc eq ""} { fail "couldn't find the SmartConnect vision_tracker_0 is on" }
set nmi [get_property CONFIG.NUM_MI $smc]
set_property CONFIG.NUM_MI [expr {$nmi + 1}] $smc
connect_bd_intf_net [get_bd_intf_pins $smc/[format M%02d_AXI $nmi]] [get_bd_intf_pins $g/s_axi]
# the SmartConnect must have a clock input on pl_clk0 (it normally does)
set has0 0
foreach p [get_bd_pins -quiet -of_objects $smc -filter {TYPE == clk}] {
    if {[get_bd_nets -quiet -of_objects $p] eq [get_bd_nets -of_objects [get_bd_pins $zynq/pl_clk0]]} { set has0 1 }
}
if {!$has0} {
    set nclk [get_property CONFIG.NUM_CLKS $smc]
    set_property CONFIG.NUM_CLKS [expr {$nclk + 1}] $smc
    hook $zynq/pl_clk0 $smc/aclk$nclk
    say "$smc: added aclk$nclk = pl_clk0"
}
say "foos_goalie_axi_0/s_axi on $smc/[format M%02d_AXI $nmi]"

# address
set seg [get_bd_addr_segs -quiet -of_objects [get_bd_addr_spaces -quiet $zynq/Data] -filter {NAME =~ "*foos_goalie*"}]
if {$seg eq ""} {
    set seg [lindex [get_bd_addr_segs -quiet $g/s_axi/*] 0]
    if {[catch {assign_bd_address -offset $ADDRESS -range 4K -target_address_space [get_bd_addr_spaces $zynq/Data] $seg -force}]} {
        say "couldn't place it at $ADDRESS, letting Vivado pick"
        assign_bd_address $seg
    }
}
foreach s [get_bd_addr_segs -of_objects [get_bd_addr_spaces $zynq/Data]] {
    if {[string match "*foos_goalie*" $s]} {
        say "foos_goalie_axi_0 address = [get_property OFFSET $s]   <- goalie_auto.py --base"
    }
}

# Pmod pins -> top-level ports (names must match goalie_pcb.xdc)
foreach p {pmod_sclk pmod_sdo pmod_sdi pmod_strobe pmod_out_en pmod_enc_clk pmod_enc_mosi pmod_enc_miso} {
    make_bd_pins_external -name $p [get_bd_pins $g/$p]
}
say "Pmod pins made external"

# ---------------------------------------------------------------------------
# 4. Validate and save (and optionally build)
# ---------------------------------------------------------------------------
regenerate_bd_layout
validate_bd_design
save_bd_design
say "block design updated and saved"

if {$BUILD} {
    say "building... (this takes a while)"
    reset_run synth_1
    launch_runs impl_1 -to_step write_bitstream -jobs 4
    wait_on_run impl_1
    if {[get_property PROGRESS [get_runs impl_1]] ne "100%"} { fail "implementation didn't finish" }
    open_run impl_1
    report_timing_summary -no_header -no_detailed_paths -max_paths 1
    say "WNS = [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]] ns  (must be >= 0)"
    say "then make cam_track.bit.bin as usual (update_vision_v6.tcl BUILD step, or bootgen)"
}
