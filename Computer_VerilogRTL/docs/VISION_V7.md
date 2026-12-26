# Vision v7: ball detection without rod masks

**Status: draft.** Tested in simulation and on recorded camera frames. It has
not been built in Vivado or run on the board.

v6 hides a strip around every rod, because the white players look like the
ball. That also hides the ball whenever it is near a rod. v7 lets the masks be
switched off.

![v6 and v7 on the same camera frames](media/camera_v6_vs_v7.gif)

How the blocks work is explained in [DETECTION.md](../rtl/vision/DETECTION.md) and
[TRACKING.md](../rtl/vision/TRACKING.md).

## What is new

| Change | File | Switch |
|---|---|---|
| **Slide learning.** Slide every rod while the background is learned. Each pixel keeps its brightest value, so dark players are not in the background | `ball_detect.v` | CTRL[14] |
| **Partly hidden ball.** Its center is worked out from the edge that still shows | `ball_detect.v` | CTRL[15] |
| **Held and goal signals.** Says which rod is covering the ball, or that it went into a goal | `ball_held.v` (new) | always on, read only |

Both switches are 0 after reset, so detection and tracking work like v6 until
they are set. The ports of `vision_tracker` are the same as in the goalie build.

## Registers

| Address | Name | Bits |
|---|---|---|
| 0x00 | CTRL | [14] slide learning, [15] partly hidden ball fix |
| 0x34 | TRK_GOAL | [9:0] top of the goal mouth, [25:16] bottom, in pixels (150 and 232) |
| 0xC8 | HELD_POS | [13:0] x, [29:16] y, in pixels x 16 |
| 0xCC | HELD_INFO | [0] held, [1] goal, [6:4] rod, 0 to 7 from left to right |

The ID register still reads "VIS6", so software can't tell v7 apart yet.

## How to use it

1. **The players must be dark.** Slide learning keeps the brightest value, so
   white players would stay in the background.
2. Fill in MASK0..7 (left edge, right edge, slope) for all eight rods with bit
   31 at 0. The masks are then off, but the block still knows where the rods are.
3. Set BLOB min_count to 40 (it is 100 after reset), so that half a ball counts.
4. Take the ball and all hands off the table. Write CTRL with bits 14, 15 and
   16 set, and slide every rod back and forth for 10 seconds.

`vision.py` in EC551_Project does not know the new switches. It would clear
bits 14 and 15 when it changes a setting, so write the registers directly for now.

## Results

**Recorded frames** (one 30-second shooting drill, 95 frames checked by eye
with the ball visible and no hand near it, good to about 7 to 10 points):

| Setup | Ball found |
|---|---|
| v6, masks on | 40% |
| v6, masks off | 38% |
| v7, masks off | 88% |

Only a black rod moves in that recording. The goalie rod is the weakest spot
(18 of 27 frames), because that end of the table is dim.

**Simulator** (video made from table photos, dark players):

- 97% found in the 10 original plays. The longest gap is 16 frames.
- With a player on the ball, 91% found when at least 30% of the ball shows.
- A trapped, half covered ball: 0.9 mm median error, 9.9 mm without the fix.
- A fully covered ball is reported as held after 15 frames, 3 mm off (median).

## Vivado

`vivado/update_vision_v7.tcl` updates an existing v6 design. Check the timing
first: the last build had only 0.009 ns of slack. If timing fails, look at the
rod distance logic in `ball_held.v` and in state `S_ROD` of `ball_detect.v`.
Neither is in a hurry, so an extra register stage there is fine.
