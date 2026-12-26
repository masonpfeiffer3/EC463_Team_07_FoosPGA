# Computer_VerilogRTL

PL tile (FPGA fabric) — Verilog/RTL and HLS sources built in Vivado/Vitis, producing the bitstream and hardware description (XSA) that the RPU firmware and Linux device-tree overlay build against.

## What is here

This folder holds the goalie half of the FPGA design: it takes the ball
position from the tracker and produces motor pulses on the breakout PCB.

| Folder | What |
|---|---|
| `rtl/strategy/` | `goalie_strategy.v`: ball position in, target position out, once per camera frame |
| `rtl/motion/` | `goalie_axis_core.v` (homing, limits, watchdog, faults), `goalie_profile.v` (speed ramp), `goalie_step_gen.v` (step pulses) |
| `rtl/link/` | `pcb_chain_io.v`: the serial link to the shift registers on the breakout PCB |
| `rtl/top/` | The blocks that go into Vivado. See the next table |
| `tb/` | Self-checking testbenches, in the same folder names as `rtl/` |
| `sim/goalie/` | Python model of the strategy and the shot-blocking simulation |
| `constraints/` | Pmod pins and I/O timing |
| `vivado/` | Tcl scripts that add a top block to an open block design |
| `docs/` | Bench test with a logic analyser, and the backup build with no PCB |

| Top block | Use | ID register |
|---|---|---|
| `foos_goalie_axi.v` | **Current design.** Strategy, motion and PCB link together, fed by the tracker | 0x60A11E03 |
| `goalie_pcb_axi.v` | Bench build. Motion and PCB link only; Linux writes the target | 0x60A11E02 |
| `goalie_direct_axi.v` | Backup bench build. Motion only, straight to the Pmod pins, no PCB | 0x60A11E02 |

In the current build the goalie registers are at **0xB010_0000**. The two
bench builds are at 0xA000_0000.

## Run the tests

You need Verilator 5 (`sudo apt install verilator` on Ubuntu 24.04). No Vivado
and no board. Run these from this folder:

```
mkdir -p build
V="verilator --binary --timing -Wno-fatal -Wno-lint"
MOTION="rtl/motion/goalie_axis_core.v rtl/motion/goalie_profile.v rtl/motion/goalie_step_gen.v"

# strategy against the Python model, 40,272 frames
$V --Mdir build/strategy --top-module tb_goalie_strategy rtl/strategy/goalie_strategy.v tb/strategy/tb_goalie_strategy.v
(cd tb/strategy && ../../build/strategy/Vtb_goalie_strategy)

# current design against a model of the PCB, drive and switches, 58 checks (slowest)
$V --Mdir build/foos --top-module tb_foos_goalie rtl/top/foos_goalie_axi.v rtl/strategy/goalie_strategy.v $MOTION rtl/link/pcb_chain_io.v tb/top/tb_foos_goalie.v
build/foos/Vtb_foos_goalie

# bench build with the PCB, 33 checks
$V --Mdir build/pcb --top-module tb_goalie_pcb rtl/top/goalie_pcb_axi.v $MOTION rtl/link/pcb_chain_io.v tb/top/tb_goalie_pcb.v
build/pcb/Vtb_goalie_pcb

# backup build without the PCB, 32 checks
$V --Mdir build/direct --top-module tb_goalie_direct rtl/top/goalie_direct_axi.v $MOTION tb/top/tb_goalie_direct.v
build/direct/Vtb_goalie_direct
```

Each one ends with a line saying whether all its checks passed.

## Not here yet

- Camera capture, ball detection, tracking and display. They are in
  [EC551_Project](https://github.com/Ethanm1250/EC551_Project).
- The `trk_conf` output that was added to `vision_tracker.v` for the goalie, and
  the full Vivado block design. Without `trk_conf`, `add_foos_goalie.tcl` ties
  the strategy's confidence input to 5.
- The shot simulation scripts need tracker results from the test kit in
  EC551_Project (`FoosPGA/test/real_table_sim`), so they do not run from this
  repo alone.
- `tb_la_bench.v`, the simulation of the logic-analyser bench test that
  `docs/BENCH_TEST.md` mentions. It has not been found yet.
