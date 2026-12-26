# Architecture

How a camera picture becomes a goalie move. The pages for the single blocks are
linked in the table below.

![Datapath from the camera to the motor](../Computer_VerilogRTL/docs/figures/datapath.svg)

The whole loop runs in the FPGA. Linux sets the blocks up, arms the goalie and
draws the text on the display. If the Linux program stops, the goalie goes back
to the center by itself within 0.5 seconds.

## The blocks and what passes between them

Positions are in camera pixels times 16, so 160 means 10.0 pixels. Speeds are in
pixels per frame times 256. Every block hands over one result per camera frame,
with a `valid` signal that is high for one clock.

| # | Block | File | Output | Units | Time it takes |
|---|---|---|---|---|---|
| 1 | Capture | EC551_Project | `pix_valid`, `pix_data`, `pix_x`, `pix_y`, `pix_sof`, `pix_eof` | 8-bit grey, 640 x 400 | one frame, 4.7 ms |
| 2 | [Detect](../Computer_VerilogRTL/rtl/vision/DETECTION.md) | `ball_detect.v` | `meas_valid`, `meas_found`, `meas_x`, `meas_y`, `meas_n`, `meas_partial` | pixels x 16 | about 30 clocks after the last pixel |
| 3 | [Track](../Computer_VerilogRTL/rtl/vision/TRACKING.md) | `ball_track.v` | `trk_valid`, `trk_state`, `trk_x`, `trk_y`, `trk_vx`, `trk_vy`, `pred_valid`, `pred_y`, `trk_k` | pixels x 16, pixels per frame x 256 | at most 47 clocks in the test |
| 4 | [Strategy](../Computer_VerilogRTL/rtl/strategy/README.md) | `goalie_strategy.v` | `target_valid`, `target`, `mode` | pixels x 16 | at most 34 clocks |
| 5 | Calibration | in `foos_goalie_axi.v` | target | motor pulses, 25 per mm | a few clocks |
| 6 | [Motion](../Computer_VerilogRTL/rtl/motion/README.md) | `goalie_axis_core.v` | `step`, `dir`, `en` | pulses | new speed every 10.2 µs |
| 7 | [PCB link](../Computer_VerilogRTL/rtl/link/README.md) | `pcb_chain_io.v` | 32 bits out, 32 bits in | see [INTERFACES.md](INTERFACES.md) | one frame, 1.73 µs |

`goalie_step_gen.v` and `goalie_profile.v` are inside block 6. `ball_held.v`,
`track_log.v` and `vision_regs.v` sit next to blocks 2 and 3 in `vision_tracker.v`.

## Where the time goes

![One frame in time](../Computer_VerilogRTL/docs/figures/frame_time.svg)

Almost all the delay is the camera sending the picture. The FPGA works on the
pixels while they arrive, so the answer is ready about 0.7 µs after the last
one. After that the motor is the slowest part: at 40 m/s² a 60 mm move takes
about 77 ms.

## Clocks

| Clock | Speed | Used by |
|---|---|---|
| `pl_clk0` | 100 MHz | AXI registers, strategy, motion |
| `pl_clk1` | 200 MHz | camera pixels, detect, track, PCB link |
| display clock | 148.5 MHz | HDMI output (EC551_Project) |

There are three crossings between the 100 and 200 MHz clocks, all in `foos_goalie_axi.v`:

- **Tracker to strategy**, once per frame. The result is copied, then one bit is
  flipped. The other side waits for the flip and reads the copy, which stays
  still for a whole frame.
- **PCB link to motion**, once per link frame. Same method.
- **Motion to PCB link.** Each output bit goes through two flip-flops. They
  change slowly, and `dir` is always set 10 µs before `step`.

## Registers

| Block | Address | ID register |
|---|---|---|
| Vision | `0xB003_0000` | `0x98` reads `0x56495336` ("VIS6") |
| Goalie | `0xB010_0000` | `0x00` reads `0x60A11E03` |

The full list is in [REGISTERS.md](REGISTERS.md).

## State of the current build

- Last Vivado build: worst slack +0.009 ns, no failing paths. It is very tight,
  so check the timing after any change to the 200 MHz blocks.
- That build has detector v6. Version 7 is only simulated so far.

## Known gaps

1. **The tracker's confidence is not connected.** The strategy should trust a
   new prediction less, using `trk_k`. In the current build this input is tied to
   5, which means "trust it fully".
2. **The goalie block drives one motor.** Goalie rotation needs a second
   `goalie_axis_core` and more registers.
3. **Some numbers are typed in more than one place**, such as addresses and
   pixels per mm (in the Tcl, in the Python and in the simulation).
4. **Capture, display and the full Vivado project are not in this repo.**
