# Top blocks

These are the blocks you add to a Vivado block design.

| File | Use | ID register |
|---|---|---|
| `foos_goalie_axi.v` | **Current design.** Strategy, motion and PCB link together, fed by the tracker | `0x60A11E03` |
| `goalie_pcb_axi.v` | Bench build. Motion and PCB link. Linux writes the target | `0x60A11E02` |
| `goalie_direct_axi.v` | Backup. Motion only, straight to the Pmod pins, [no PCB](../../docs/BACKUP_DIRECT.md) | `0x60A11E02` |

The ball tracker has its own top, [vision_tracker.v](../vision/README.md).

## foos_goalie_axi

**Status:** on the board at `0xB010_0000`. The two bench builds use `0xA000_0000`.

![Datapath](../../docs/figures/datapath.svg)

It holds the lower row of this figure, plus:

- **Registers** for Linux, all listed in [REGISTERS.md](../../../docs/REGISTERS.md).
- **Calibration** from camera pixels to motor pulses:
  `pulses = CAL_B + CAL_A * (target - goal center) / 65536`. `goalie.sh cal` measures both numbers.
- **Manual or auto.** In manual mode Linux writes the target, for homing and tests. In auto mode the
  strategy does.
- **Arming.** Linux must repeat the arm command at least every 0.5 seconds. If it stops, the goalie goes back to the center.
- **Clock crossings** between the 200 MHz tracker and link and the 100 MHz logic, see
  [ARCHITECTURE.md](../../../docs/ARCHITECTURE.md#clocks).
- **Input filter.** A switch counts only if three frames in a row agree.
- **E-stop.** It stops the motor at once, and motion only comes back after Linux clears the fault.

## Tests

```
python3 run_tests.py goalie pcb direct
```

58, 33 and 32 checks. The testbench plays the part of Linux, the tracker, the PCB, the drive and the
switches. It covers power-up, the search for the sample time, homing, moves, limits, watchdog, E-stop,
an unplugged switch, a drive alarm, all strategy modes, a dead Linux program and a dead camera. `goalie` is
the slowest test, because it simulates about 150 ms of motion.

## Put it in Vivado

See [vivado/README.md](../../vivado/README.md).
