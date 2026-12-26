# Goalie tools for the KV260

**Status:** in use on the table. They set up the FPGA goalie block, keep it armed and show its status.

![Preview of the display](images/hud_preview.png)

*The display with the goalie panels at the bottom left and right. This is a preview made from a table photo, not a
photo of the screen.*

## Run the goalie

On the board, after every start:

```
sudo ./start_cam.sh       load the design (from EC551_Project)
sudo ./run_demo.sh        camera and display, in its own window
sudo ./goalie.sh          check, home and play
```

`goalie.sh` checks the link to the PCB, asks you to switch on the 48 V, and finds the middle between
the two end switches. Then it waits with the goalie in the middle. Type a letter and Enter:

| Key | |
|---|---|
| `a` | arm: play |
| `h` | hold: go to the middle and wait |
| `c` | clear faults |
| `q` | quit, servo off |

`sudo ./goalie.sh fast` plays at 1.5 m/s and 40 m/s² instead of 1 m/s and 20 m/s².
`sudo ./goalie.sh cal` lines up the camera and the motor again. Do this whenever the camera was moved.

**Safety:** keep hands off the goalie rod while the 48 V is on. Switch the 48 V off and press the E-stop before you load a design or
reboot.

## Files

| File | What |
|---|---|
| `goalie.sh` | Start here |
| `goalie_auto.py` | Homing, calibration, arm and hold. Called by `goalie.sh` |
| `goalie_bringup.py` | One step at a time: link check, inputs, small moves |
| `goalie.py` | The driver: millimeters in, register writes out |
| `goalie_panel.py` | Goalie panels for the display. Needs `foos_hud.py` |
| `pl_probe.py` | Reads one register from each FPGA block, to find which one hangs |
| `la_bench.py`, `la_decode.py` | Logic-analyser bench test, see [BENCH_TEST.md](../../Computer_VerilogRTL/docs/BENCH_TEST.md) |
| `test_goalie.py` | Tests for `goalie.py` |

`start_cam.sh`, `run_demo.sh`, `vision.py` and `foos_hud.py` are not in this repo yet.

## Test

`python3 run_tests.py python` in the top folder runs 19 tests of the driver on any computer, without the board. They check
unit conversion, travel limits, homing, the watchdog and what happens with faults. The other files are only tested on
the board.

## When something is wrong

| What you see | Reason |
|---|---|
| The board freezes while loading | the design was loaded without `start_cam.sh` |
| The board freezes at the first goalie command | another design is loaded, or an old script uses `0xA000_0000` |
| "no good phase" | the E-stop is pressed. Release it for the link check |
| "switches only 0 mm apart" | the limit switch is unplugged. An open wire reads as pressed |
| The goalie waits off center | run `goalie.sh cal` |
| 0 fps and a watchdog fault | the camera is not running. Start `run_demo.sh` first |
