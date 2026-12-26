# Vivado

Scripts for the Tcl console that add our blocks to a block design. Save a copy of the project first.

| Script | What | State |
|---|---|---|
| `add_foos_goalie.tcl` | Adds `foos_goalie_axi` next to the tracker, connects clocks, tracker and Pmod pins, sets `0xB010_0000` | This is how the current build was made. File paths changed since then, not run again |
| `update_vision_v7.tcl` | Replaces vision v6 by v7 in that design | not run yet |
| `add_goalie.tcl` | Bench build with the PCB, in a new or open project | File paths changed, not run again |
| `add_goalie_direct.tcl` | Backup build without the PCB, in a new project | File paths changed, not run again |

```
source <path to the repo>/Computer_VerilogRTL/vivado/add_foos_goalie.tcl
```

After every build check the timing. The last one had only 0.009 ns to spare at 200 MHz.

**Pins:** `../constraints/goalie_pcb.xdc` is for the builds with the PCB and `goalie_direct.xdc` for the backup. Never
put both in one project. The pin list is in [INTERFACES.md](../../docs/INTERFACES.md).

**Loading it on the board:** use `start_cam.sh`, never a bare `xmutil loadapp`. The board starts with its AXI ports at
32 bits and the design uses 128, so the board freezes otherwise.

The full block design is not in this repo yet, so these scripts need the project from
[EC551_Project](https://github.com/Ethanm1250/EC551_Project) to start from.
