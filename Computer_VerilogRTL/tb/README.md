# Testbenches

Every testbench checks itself and ends with a line that says whether everything passed. Run them from the top folder of the repo:

```
python3 run_tests.py --list
python3 run_tests.py track
```

| Folder | Testbench | Name in `run_tests.py` |
|---|---|---|
| `vision/` | `tb_slide_learn.v`, `tb_ball_track.v`, `tb_ball_held.v`, `tb_track_log.v`, `tb_vision_tracker.v` | `slide`, `track`, `held`, `log`, `vision` |
| `strategy/` | `tb_goalie_strategy.v` with `vectors.txt` | `strategy` |
| `top/` | `tb_foos_goalie.v`, `tb_goalie_pcb.v`, `tb_goalie_direct.v` | `goalie`, `pcb`, `direct` |

What each one covers is in [TESTING.md](../../docs/TESTING.md).
