# =============================================================================
# update_vision_v7.tcl  --  put the v7 ball detection into the block design
# =============================================================================
#
# Run this on a block design that already has the v6 vision_tracker_0. It:
#   1. checks that the v7 files are in place and adds ball_held.v (new)
#   2. refreshes vision_tracker_0. Its pins are the same as in the goalie build
#      (v6 + trk_conf), so nothing has to be connected
#   3. validates and saves. BUILD = 1 also builds and reports the timing
#
# NOT RUN IN VIVADO YET. SAVE A COPY OF THE PROJECT FIRST.
#
# BEFORE RUNNING: copy these files from rtl/vision/ over the ones your project
# uses (the folder that holds the project's vision_tracker.v):
#   ball_detect.v  ball_held.v (NEW)  vision_regs.v  vision_tracker.v
# (ball_track.v and track_log.v didn't change)
# Then, in the Tcl Console:   source <path>/vivado/update_vision_v7.tcl
# =============================================================================

set BUILD 0      ;# 1 = also build the bitstream and print the timing

proc say  {msg} { puts "### update_vision_v7: $msg" }
proc fail {msg} { puts "### update_vision_v7: ERROR: $msg"; error $msg }

# how many of a cell's pins are connected
proc count_connected {cell} {
    set n 0
    foreach p [get_bd_pins -quiet $cell/*] {
        if {[get_bd_nets -quiet -of_objects $p] ne ""} { incr n }
    }
    return $n
}

if {[current_bd_design -quiet] eq ""} { fail "no block design is open" }
if {[get_bd_cells -quiet vision_tracker_0] eq ""} { fail "can't find vision_tracker_0 in the block design" }

# ---------------------------------------------------------------------------
# 1. Files
# ---------------------------------------------------------------------------
set old [get_files -quiet -of_objects [get_filesets sources_1] */vision_tracker.v]
if {$old eq ""} { fail "can't find vision_tracker.v in the project" }
set dir [file dirname [lindex $old 0]]

# each file must contain something that is only in v7
foreach {name word} {vision_tracker.v ball_held  ball_detect.v slide_mode  vision_regs.v trk_goal  ball_held.v ball_held} {
    set path [file join $dir $name]
    if {![file exists $path]} { fail "$path is missing -- copy the v7 files first" }
    set f [open $path r]; set text [read $f]; close $f
    if {[string first $word $text] < 0} { fail "$path is not the v7 version -- copy the v7 files first" }
}
set held [file join $dir ball_held.v]
if {[get_files -quiet $held] eq ""} {
    add_files -norecurse -fileset sources_1 $held
    say "added ball_held.v"
}
update_compile_order -fileset sources_1

# ---------------------------------------------------------------------------
# 2. Refresh the block
# ---------------------------------------------------------------------------
set before [count_connected vision_tracker_0]
set ip [get_ips -quiet *_vision_tracker_0_*]
if {$ip eq ""} { set ip [get_ips -quiet *vision_tracker_0*] }
if {$ip eq ""} { fail "can't find the IP behind vision_tracker_0" }
update_module_reference $ip
set after [count_connected vision_tracker_0]
if {$after < $before} {
    fail "the refresh dropped connections ($before pins before, $after after). Close without saving."
}
say "refreshed vision_tracker_0 ($after connected pins)"

# ---------------------------------------------------------------------------
# 3. Validate, save, (build)
# ---------------------------------------------------------------------------
validate_bd_design
save_bd_design
say "block design updated and saved"

if {$BUILD} {
    foreach r {synth_1 impl_1} {
        set_property AUTO_INCREMENTAL_CHECKPOINT 0 [get_runs $r]
        set_property INCREMENTAL_CHECKPOINT {}    [get_runs $r]
    }
    reset_run synth_1
    launch_runs impl_1 -to_step write_bitstream -jobs 4
    wait_on_run impl_1
    if {[get_property PROGRESS [get_runs impl_1]] ne "100%"} { fail "implementation didn't finish" }
    set wns [get_property STATS.WNS [get_runs impl_1]]
    if {$wns < 0} {
        say "WARNING: timing NOT met (WNS = $wns ns). Don't use this bitstream."
    } else {
        say "timing met (WNS = $wns ns)"
    }
} else {
    say "now Generate Bitstream and check the timing summary (WNS >= 0)"
}
