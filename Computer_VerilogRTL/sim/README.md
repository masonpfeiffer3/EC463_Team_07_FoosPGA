# Simulations

| Folder | What |
|---|---|
| [vision/](vision/README.md) | Plays video of the table through the real vision Verilog and counts how often it finds the ball |
| [goalie/](goalie/README.md) | Puts the strategy and a motor model behind it and counts blocked shots |
| `waves/` | Two short runs of the real motion and PCB link Verilog, for the figures |

The tests that pass or fail are in [tb/](../tb/README.md).

## waves

`waves/run.sh` takes less than a minute and needs only Verilator.

- `wave_move.v`: one goalie move, with a change of target on the way. It checks that the move ends exactly on the
  target. Figure on the [motion page](../rtl/motion/README.md).
- `wave_link.v`: one frame to the PCB and back. It checks both words. Figure on the
  [PCB link page](../rtl/link/README.md).
