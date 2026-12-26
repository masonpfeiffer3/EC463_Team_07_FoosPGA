# Goalie strategy (`goalie_strategy.v`)

**Status:** on the board since 2026-12-08.

## What it does

Once per camera frame it decides where the goalie's center man should stand.

![The two main modes](../../docs/figures/strategy_modes.svg)

The first line that applies wins:

| Code | Mode | When | Center man goes to |
|---|---|---|---|
| 0 | HOLD | not armed | the middle of the goal |
| 1 | CENTER | no ball for 30 frames | the middle of the goal |
| 2 | LOST | no ball, but not for long | stays where it is |
| 4 | INTERCEPT | a shot is coming | toward the predicted crossing |
| 3 | SHADOW | a ball, but no shot | on the line from the ball to the middle of the goal |

A new prediction is rough, so INTERCEPT goes only part of the way at first: 1/4 of
the way after 2 sightings, then 1/2, 3/4, and all the way from the 5th. The target is
then limited to the goal: 32 pixels (86 mm) to each side.

![One simulated shot](../../docs/figures/strategy_play.svg)

*The same bank shot as on the [tracking page](../vision/TRACKING.md). The ball numbers come from the
real vision Verilog, the goalie is a motor model.*

## Signals

| Signal | Meaning |
|---|---|
| `frame_valid` in | the tracker has a new result |
| `trk_state`, `trk_x`, `trk_y`, `pred_valid`, `pred_y`, `trk_k` in | that result |
| `armed` in | 0 = HOLD |
| `goal_y`, `goal_x`, `rod_x`, `clamp`, `lost_frames`, `max_step` in | settings, registers `0x6C` to `0x74` |
| `target`, `mode`, `target_valid` out | the answer, target in pixels x 16 |

The division for SHADOW takes one clock per bit, so the answer comes at most 34 clocks
(0.34 µs) after `frame_valid`. Size: about 450 LUTs, 200 flip-flops and 2 DSPs (Yosys estimate).

## Tests

- `python3 run_tests.py strategy` plays 40,272 frames and compares every target and mode
  with [goalie_model.py](../../sim/goalie/goalie_model.py). They are all the same. 34,272 of the frames come from
  28 simulated games, and 6,000 are random numbers over the whole input range.
- `python3 run_tests.py goalie` checks each mode in the complete goalie block.
- How many shots it blocks: [sim/goalie](../../sim/goalie/README.md).

To change the strategy, change the Python model first, try it in the simulation, make new
test vectors with `gen_vectors.py`, and then change the Verilog until the test passes.

## Known limits

- `trk_k` is tied to 5 in the current build, so INTERCEPT always goes all the way.
- It only slides. Rotating the goalie to clear the ball is not in here yet.
- Only the center man is placed. The outer two just come along.
