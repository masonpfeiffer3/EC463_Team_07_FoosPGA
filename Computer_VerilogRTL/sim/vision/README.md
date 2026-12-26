# Vision simulator

Runs the real vision Verilog, clock by clock, on video of our table and scores it against the true ball
position. The video is made from photos of the table with a computed ball, rods, moving players, noise and
motion blur.

![Bank shot in the simulator](../../docs/media/sim_bank_shot.gif)

*[Watch the whole play](../../docs/media/sim_drill.mp4) (400 frames, 20 times slower than real time).*

## Use it

You need Linux or WSL with Python 3 (numpy, opencv-python) and Verilator 5.

```
python3 run.py                            10 standard plays with v7, several minutes
python3 run.py drill_off_a                only this one
python3 run.py --list                     all names
MEN=white python3 run.py --rtl v6         v6 with masks and today's white players
python3 video.py drill_off_a -o play.mp4  draw a video of a play you ran (needs ffmpeg)
```

The first run of a play makes its frames, about 170 MB each, in `work/`. You can delete that folder at any time.

## Results

Run on 2026-12-26 with the files in this repo. "Found" means the detector is within 6 pixels (15 mm) of the
real ball.

| Setup | Plays | Found | Found when 30% of the ball shows | Tracker within 6 pixels | Longest gap |
|---|---|---|---|---|---|
| v6, masks on, white players | 4 (drill_off_a, drill_on_a, rally_off, rally_on) | 51.8% | 51.9% | 73.9% | 44 frames |
| v7, masks off, dark players | 10 standard | 97.2% | 97.3% | 98.2% | 16 frames |
| v7, a player on the ball | 6 (`held_...`) | 76.3% | 91.0% | 76.7% | 66 frames |

In the last row the ball is often fully covered, and then no camera can see it.

**Is it realistic?** On real camera frames v6 found the ball 40% of the time and v7 88%, so the simulator is somewhat
too kind. Use it to compare versions, not to predict the real rate. A few white players that the photo mask misses
stay white in the "dark players" video, but they do not move.

## How it works

| File | What |
|---|---|
| `run.py` | The list of plays, the register settings of v6 and v7, runs the Verilog and scores it |
| `gen.py` | Draws the frames: ball size, shading, blur and shadow as measured on the photos |
| `play.py` | Moves the ball like in a game: shots, passes, pins, blocks, goals |
| `held.py` | Plays where a man stops, holds and plays the ball |
| `harness.cpp` | Feeds the pixels to the Verilog and reads the registers after each frame |
| `video.py` | Draws the results on the frames |
| `table/` | Empty-table pictures with the LEDs off (`bg_p1_off`) and on (`bg_p4_on`), rod lines, and what covers the ball |

`work/results/<version>_<players>/<play>.csv` has every register value of every frame.
`work/frames_<players>/<play>/truth.json` has the real ball position.

## Add a play

Add an entry to `SCEN` in `run.py`: background (`bg`), number of frames (`n_run`), `start`, speed
`vel` in pixels per frame, and optionally `hits`, `events` or `play`. The hardest shots we have seen on the table were
about 15 mph, which is 13 pixels per frame.

The simulator comes from the EC551 class project
([real_table_sim](https://github.com/Ethanm1250/EC551_Project/tree/main/FoosPGA/test/real_table_sim)).
