# Goalie simulation

How many shots would the goalie block, and how fast does the motor have to be? This puts the tracker results from
the [vision simulator](../vision/README.md) through the strategy and a model of the motor.

![Blocked shots against acceleration](../../docs/figures/block_rate.svg)

*74 shots on goal from 28 simulated games with v6. A line per top speed.*

## What it says

- **Acceleration matters most.** The moves are short (at most 86 mm to each side), so going faster than 1.5 m/s adds
  almost nothing.
- At 1.5 m/s and 40 m/s² it blocks 50% of the shots on goal, and 58% at 80 m/s².
- With a perfect motor it would be 67.6%. The rest are seen too late.
- Standing still in the middle blocks 26%. Below 10 m/s² moving is no better than that.

These games have shots of up to 22 pixels per frame (about 25 mph), which is faster than what we see on the table (10
to 15 mph). The 10 standard plays with v7 have mostly shots up to 15 mph. There it blocks 11 of 18 at 1.5 m/s and
40 m/s². That is too few shots to say more than "roughly half to two thirds".

A shot counts as blocked if the center man is within 27 mm of the ball when it crosses the rod. The outer men and
the rebound are not simulated.

## Use it

```
cd ../vision && python3 run.py && cd ../goalie
python3 sim_goalie.py ../vision/work/results/v7_dark ../vision/work/frames_dark --sweep
```

| File | What |
|---|---|
| `goalie_model.py` | The strategy in Python. Gives exactly the same numbers as `goalie_strategy.v` |
| `sim_goalie.py` | Motor model and scoring |
| `gen_more.py` | Makes more games with other random seeds |
| `gen_vectors.py` | Writes `tb/strategy/vectors.txt` for the Verilog test |
| `analyse.py` | Extra questions: servo delay, reach, confidence steps |
| `sweep.json` | The numbers in the figure |

The motor numbers here are a model. The real top speed and acceleration of the stage still have to be measured.
