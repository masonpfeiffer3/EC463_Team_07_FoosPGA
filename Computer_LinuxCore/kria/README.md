# Goalie tools for the KV260

These run on the board under Ubuntu. They set up the FPGA goalie block, keep
it armed and show its status. The FPGA itself does the tracking, the strategy
and the motor control.

| File | What |
|---|---|
| `goalie.sh` | Start here. Checks that the design is loaded, then homes and plays, calibrates or prints status |
| `goalie_auto.py` | Homing, calibration, arm and hold. Called by `goalie.sh` |
| `goalie_bringup.py` | One step at a time: link check, inputs, jog |
| `goalie.py` | The driver: millimetres in, register writes out |
| `goalie_panel.py` | Goalie panels for the on-screen display. Needs `foos_hud.py` |
| `pl_probe.py` | Reads one register from each FPGA block, to find which one hangs |
| `la_bench.py`, `la_decode.py` | Logic-analyser bench test, see `Computer_VerilogRTL/docs/BENCH_TEST.md` |
| `test_goalie.py` | Tests for `goalie.py`. Runs on a laptop: `python3 test_goalie.py` (needs numpy) |

`goalie.sh` needs `start_cam.sh` to have been run first. That file, `run_demo.sh`,
`vision.py` and `foos_hud.py` are not in this repo yet.
