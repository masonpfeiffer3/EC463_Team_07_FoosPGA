# Testing

## Run everything

You need Linux or WSL with Python 3, numpy and Verilator 5. Ubuntu 24.04 has the right
version. No Vivado and no board.

```
sudo apt install verilator python3-numpy
python3 run_tests.py                 all of them, about 5 minutes on 4 cores
python3 run_tests.py --quick         without the two slowest
python3 run_tests.py track held      only these
python3 run_tests.py --list          what each one checks
```

Each test ends in PASS or FAIL. The full output is in `build/tests/<name>.log`.
GitHub runs the same command on every push (`.github/workflows/tests.yml`) and keeps
the logs if something fails.

## What each test covers

| Name | Testbench | What it checks | Checks |
|---|---|---|---|
| `slide` | `tb/vision/tb_slide_learn.v` | Detector: learning the background while the rods slide, and the center of a half hidden ball | 9 |
| `track` | `tb/vision/tb_ball_track.v` | Tracker: speed, bounces, hits, lost ball, prediction, time limit | 23 |
| `held` | `tb/vision/tb_ball_held.v` | "A player has the ball" and "goal" signals | 10 |
| `log` | `tb/vision/tb_track_log.v` | The memory with the last 8,192 results wraps and freezes correctly | 1 |
| `vision` | `tb/vision/tb_vision_tracker.v` | The whole vision block on a drawn table with noise, players and a ball that goes under two rods | all in one run |
| `strategy` | `tb/strategy/tb_goalie_strategy.v` | Every target and mode is the same as the Python model | 40,272 frames |
| `goalie` | `tb/top/tb_foos_goalie.v` | The current goalie design with models of the PCB, the drive and the switches | 58 |
| `pcb` | `tb/top/tb_goalie_pcb.v` | The bench build with the PCB | 33 |
| `direct` | `tb/top/tb_goalie_direct.v` | The backup build without the PCB | 32 |
| `python` | `Computer_LinuxCore/kria/test_goalie.py` | The Linux driver writes the right registers | 19 |

Motion and the PCB link have no testbench of their own. The `goalie`, `pcb` and
`direct` tests cover them from the outside.

## Simulations

These give numbers instead of pass or fail, so GitHub does not run them.

| Simulation | Question it answers |
|---|---|
| [sim/vision](../Computer_VerilogRTL/sim/vision/README.md) | How often does the detector find the ball in realistic play? |
| [sim/goalie](../Computer_VerilogRTL/sim/goalie/README.md) | How many shots does the goalie block, and how fast must the motor be? |
| [sim/waves](../Computer_VerilogRTL/sim/README.md) | What do a move and a serial frame look like? |

## On the real table

| Tested | Result |
|---|---|
| Serial link to the PCB | 579,670 frames per second, reads correctly at 10 of the 32 sample settings (6 to 15) |
| E-stop, home and limit switches | read correctly |
| Motor scale | 25 pulses per mm |
| Whole loop, camera to motor | running since 2026-12-08, all strategy modes seen |
| Detection rate of v6 | 40% of 95 frames checked by eye |

Not tested yet: detector v7 on the board, the rod encoders, and how
fast the stage can go before the belt slips.

## Add a test

1. Write a testbench in `Computer_VerilogRTL/tb/<block>/`. It must check itself, and print
   `FAIL` for anything wrong and `ALL TESTS PASSED` at the end.
2. Add one entry to `TESTS` in `run_tests.py`.
3. Run `python3 run_tests.py <name>`. Break the block on purpose once, to see that
   the test notices.

## Remake the figures and videos

```
cd Computer_VerilogRTL
sim/waves/run.sh                           data for the motion and link figures
python3 docs/figures/make_figures.py       draws every figure (needs matplotlib and opencv)
```

`docs/figures/make_play_data.py` and `sim/vision/video.py` say at the top how to
make the tracking data and the simulation video.
