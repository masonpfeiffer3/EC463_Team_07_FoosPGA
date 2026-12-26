# Computer_VerilogRTL

PL tile (FPGA fabric) — Verilog/RTL and HLS sources built in Vivado/Vitis, producing the bitstream and hardware description (XSA) that the RPU firmware and Linux device-tree overlay build against.

## What is here

This folder holds the ball tracker and the goalie half of the FPGA design. The
tracker finds the ball in the camera picture. The goalie half takes the ball
position and produces motor pulses on the breakout PCB.

| Folder | What |
|---|---|
| `rtl/vision/` | `vision_tracker.v` (top) with `ball_detect.v`, `ball_track.v`, `ball_held.v`, `track_log.v` and `vision_regs.v`: camera pixels in, ball position out. Draft v7, see [docs/VISION_V7.md](docs/VISION_V7.md) |
| `rtl/strategy/` | `goalie_strategy.v`: ball position in, target position out, once per camera frame |
| `rtl/motion/` | `goalie_axis_core.v` (homing, limits, watchdog, faults), `goalie_profile.v` (speed ramp), `goalie_step_gen.v` (step pulses) |
| `rtl/link/` | `pcb_chain_io.v`: the serial link to the shift registers on the breakout PCB |
| `rtl/top/` | The blocks that go into Vivado. See the next table |
| `tb/` | Self-checking testbenches, in the same folder names as `rtl/` |
| `sim/goalie/` | Python model of the strategy and the shot-blocking simulation |
| `constraints/` | Pmod pins and I/O timing |
| `vivado/` | Tcl scripts that add a top block to an open block design |
| `docs/` | Vision v7, bench test with a logic analyser, and the backup build with no PCB |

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

# vision: tracker, track log, held ball
$V --Mdir build/track --top-module tb_ball_track rtl/vision/ball_track.v tb/vision/tb_ball_track.v
build/track/Vtb_ball_track
$V --Mdir build/log --top-module tb_track_log rtl/vision/track_log.v tb/vision/tb_track_log.v
build/log/Vtb_track_log
$V --Mdir build/held --top-module tb_ball_held rtl/vision/ball_held.v tb/vision/tb_ball_held.v
build/held/Vtb_ball_held

# vision: slide learning and the partly hidden ball
$V --Mdir build/slide --top-module tb_slide_learn rtl/vision/ball_detect.v tb/vision/tb_slide_learn.v
build/slide/Vtb_slide_learn

# vision: the whole tracker on a fake table, about a minute
$V --language 1364-2005 --Mdir build/vision --top-module tb_vision_tracker rtl/vision/*.v tb/vision/tb_vision_tracker.v
build/vision/Vtb_vision_tracker
```

Each one ends with a line saying whether all its checks passed.

## Not here yet

- Camera capture and display. They are in
  [EC551_Project](https://github.com/Ethanm1250/EC551_Project).
- The full Vivado block design.
- The shot simulation scripts need tracker results from the test kit in
  EC551_Project (`FoosPGA/test/real_table_sim`), so they do not run from this
  repo alone.
- `tb_la_bench.v`, the simulation of the logic-analyser bench test that
  `docs/BENCH_TEST.md` mentions. It has not been found yet.
