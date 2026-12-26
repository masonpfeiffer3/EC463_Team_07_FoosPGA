# Ball tracking (`ball_track.v`)

**Status:** on the board, and used by the goalie.

## What it does

The detector gives one position per frame, and sometimes none. The tracker turns that into a
steady position and a speed, fills short gaps, and predicts where the ball will
cross the goalie rod.

![Tracker states](../../docs/figures/track_states.svg)

Each frame:

1. **Guess** where the ball is now: last position plus speed, bounced off any wall.
2. **Compare** the guess with what the detector saw, and correct the position and the
   speed by part of the difference (an alpha-beta filter).
3. **If the difference is large**, the ball was hit. Throw the old speed away and start again.
4. **If the ball was not seen**, keep the guess, for up to 15 frames.
5. **Predict** the crossing at the goalie rod, including bounces off the side walls.
6. **Tell the detector** where to look in the next frame.

![A bank shot and how the prediction improves](../../docs/figures/track_path.svg)

*One shot from the simulator. The first predictions are rough, because the speed comes from
only two or three sightings. From 115 ms before the crossing the prediction is
good, except for a few frames around the bounce.*

## Signals

| Signal | Meaning |
|---|---|
| `trk_valid` | high for one clock when the result is ready |
| `trk_state` | 0 searching, 1 locked, 2 coasting |
| `trk_x`, `trk_y` | position, pixels x 16 |
| `trk_vx`, `trk_vy` | speed, pixels per frame x 256 |
| `pred_valid`, `pred_y`, `pred_frames` | a shot is coming, where it crosses the rod, in how many frames |
| `trk_k` | sightings since the last hit, 1 to 8. Low means the speed is still rough |
| `evt_hit`, `evt_bounce` | the ball was hit, or bounced |

The settings are registers `0x20` to `0x30` in [REGISTERS.md](../../../docs/REGISTERS.md).

## Tests

`python3 run_tests.py track` runs 23 checks in 12 cases: a steady ball, a ball seen only every third
frame, a hit, bounces off all walls, the ball coming back from behind the goalie, a lost
ball, a half hidden ball, defending the left goal, and the time limit. The slowest frame
takes 47 clocks.

In the [simulator](../../sim/vision/README.md) the tracker is within 6 pixels of the ball in 98.2% of
all frames of the 10 standard plays with detector v7, and in 74% with v6 and today's white players (4
plays).

A clip of the tracker on the real table, with v6:
[camera_v6_live.mp4](../../docs/media/camera_v6_live.mp4).

## Known limits

- In the current build `trk_k` does not reach the strategy, so rough early predictions are
  trusted fully. The simulated shot above shows why that matters.
- It assumes a straight path. A ball that curves or slows down a lot is predicted late.
- The prediction takes about 5 sightings to settle, which is 25 ms.
