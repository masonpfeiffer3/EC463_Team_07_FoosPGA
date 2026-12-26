# Ball detection (`ball_detect.v`)

**Status:** v6 is on the board and finds the ball in 40% of the real frames we checked. v7 finds it
in 88% of the same frames, in simulation. It has not been built in Vivado yet.

## What it does

The white players, the lines and the shiny rods are as bright as the ball, so looking
for bright pixels does not work. Instead the block learns a picture of the empty
table and looks for what changed.

![The four steps on a real camera frame](../../docs/figures/detect_steps.png)

1. The camera sends one pixel per clock.
2. The learned background for that pixel comes out of memory.
3. A pixel counts if it is brighter than the background by more than 25.
4. Single pixels are removed. The ball is the average position of what is left, if it has
   the right size and shape. Here a rod splits the ball in two and the
   center is still right.

Where it looks depends on the tracker:

| Mode | When | Area |
|---|---|---|
| Search | the tracker has no ball | the whole table. It remembers the best 32 x 32 box |
| Seed | the frame after a search | around that box. If it still looks like a ball, report it |
| Window | the tracker follows a ball | only the window that the tracker asks for |

A new ball must be seen in two frames in a row. A foot that flashes past rarely is.

## What is new in v7

v6 hides a strip around each rod, because the white players look like the ball. That
also hides the ball whenever it is near a rod. v7 can work without these masks:
players must be painted dark, and the background is learned while the rods slide. It also
corrects the center when part of the ball is covered. How to switch it on is in
[VISION_V7.md](../../docs/VISION_V7.md).

![Detection rate on real frames](../../docs/figures/detect_results.svg)

![v6 and v7 on the same real frames](../../docs/media/camera_v6_vs_v7.gif)

*v6 loses the ball next to the rods. The full clip is
[here](../../docs/media/camera_v6_vs_v7.mp4). Hands are also reported as a ball by both versions.*

## Signals

| Signal | Direction | Meaning |
|---|---|---|
| `pix_valid`, `pix_data`, `pix_x`, `pix_y`, `pix_sof`, `pix_eof` | in | the pixel stream |
| `win_x0`, `win_x1`, `win_y0`, `win_y1`, `win_all` | in | where to look, from the tracker |
| `meas_valid` | out | high for one clock at the end of every frame |
| `meas_found` | out | 1 = there is a ball |
| `meas_x`, `meas_y` | out | center, in pixels x 16 |
| `meas_n` | out | how many pixels it has |
| `meas_partial` | out | part of it is under a mask |

The settings are registers `0x00` to `0x10` and `0x40` to `0x7C` in
[REGISTERS.md](../../../docs/REGISTERS.md). The background takes 8 UltraRAM blocks.

## Tests

| Test | Result |
|---|---|
| `python3 run_tests.py slide`: learning with moving players, half hidden ball | pass |
| `python3 run_tests.py vision`: whole vision block, position within 0.5 pixels | pass |
| 95 real camera frames checked by eye | v6 40%, v7 88%, good to about 7 to 10 points |
| [Simulator](../../sim/vision/README.md), 10 plays | v7 97.2% |
| Simulator, a player on the ball and at least 30% of it visible | v7 91.0% |

## Known limits

- v7 needs dark players on every rod. White ones would become part of the background.
- The goalie rod is the weakest spot (18 of 27 real frames), because that end is dim.
- Anything bright and ball sized that is not the ball can fool it, such as a hand.
- Only one black rod moves in the real recording, so v7 needs a test with all rods moving.
