# Vision

Camera pixels in, ball position, speed and prediction out, once per camera frame.

**Status:** v6 runs on the board. The files here are the draft v7, which is only
simulated. With its new switches off it finds and tracks the ball like v6.

| File | What | Page |
|---|---|---|
| `ball_detect.v` | Finds the ball in the picture | [DETECTION.md](DETECTION.md) |
| `ball_track.v` | Follows the ball, predicts where it crosses the goalie rod | [TRACKING.md](TRACKING.md) |
| `ball_held.v` | Says that a player covers the ball, or that it went into a goal | [below](#ball_heldv) |
| `track_log.v` | Keeps the last 8,192 results for Linux | [below](#track_logv) |
| `vision_regs.v` | Settings and status for Linux at `0xB003_0000` | [REGISTERS.md](../../../docs/REGISTERS.md) |
| `vision_tracker.v` | Top: connects the five files above | |

![Simulated bank shot with the tracker's prediction](../../docs/media/sim_bank_shot.gif)

*The real Verilog on simulated video, 21 times slower than real time. Green cross: detector.
White ring: tracker. Magenta: predicted path to the goalie rod.*

More: [full simulated drill](../../docs/media/sim_drill.mp4) ·
[30 seconds on the real table, v6](../../docs/media/camera_v6_live.mp4) ·
[v6 next to v7 on real frames](../../docs/media/camera_v6_vs_v7.mp4)

Everything runs on the 200 MHz pixel clock. Detection and tracking together need
about 80 clocks after the last pixel, which is 0.4 µs.

## ball_held.v

When a player stands on the ball the camera cannot see it, and the tracker says
"no ball". This block remembers where the ball was last seen. If the tracker gives
up and that spot is

- in a goal mouth, past the goalie rod or rolling in: `goal` = 1
- within 26 pixels of a rod: `held` = 1, with the rod number and the likely position
- anywhere else: neither

Both go back to 0 when the ball is seen again. In simulation the reported spot was
3 mm off (median). Test: `python3 run_tests.py held`.

## track_log.v

A ring memory with what the detector and tracker said in each of the last 8,192
frames (39 seconds). Linux reads it for the shot statistics and replays. Writing can
be frozen while a replay is read. It uses 4 UltraRAM blocks. Test:
`python3 run_tests.py log`.

## Test the whole block

`python3 run_tests.py vision` draws a noisy fake table and rolls a ball under two
rods while players kick. The ball must be found within 3 frames, the position must
be within 0.5 pixels, and the predicted crossing within 3 pixels.

## Who wrote it

From the EC551 class project: Conor Ruane wrote the first `ball_detect.v` and Kevin Zhang
`ball_track.v`. The headers of the files list what changed since.
