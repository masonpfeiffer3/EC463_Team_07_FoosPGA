# Motion (`goalie_axis_core.v`)

**Status:** on the board. Drives the goalie's servo.

<img src="../../../Mechanical_RodActuation/images/v2_build.jpg" width="300" alt="The linear stage with the servo on the table">

*The motor this block drives, on the [linear stage](../../../Mechanical_RodActuation/README.md). One pulse
moves the rod 0.04 mm.*

## What it does

It takes a target position that may change at any moment and sends the pulses that bring the
motor there, without going over the speed and acceleration limits.

| File | What |
|---|---|
| `goalie_axis_core.v` | One motor: switching on, homing, limits, faults, position counter |
| `goalie_profile.v` | Chooses the speed, every 10.2 µs |
| `goalie_step_gen.v` | Turns the speed into step and direction pulses |

![A move from the real Verilog](../../docs/figures/motion_move.svg)

*Simulated with the settings of `goalie.sh fast`: 1.5 m/s and 40 m/s². At 120 ms the target
changes while the goalie is still moving the other way.*

**Speed.** The block never plans a whole move. Every 1,024 clocks it asks: is the distance left
shorter than the distance needed to stop? If so it slows down, otherwise it speeds up to
the limit. That is why a new target is fine at any time.

**Pulses.** A 32-bit counter adds the speed every clock, and each overflow is one pulse. The average
rate is exact, so no pulses get lost. A pulse is 4 µs long, and the direction changes at least
10 µs before the next one.

![Step and direction at a turn](../../docs/figures/motion_pulses.svg)

## Safety

| Feature | What happens |
|---|---|
| Not homed | targets are refused |
| E-stop, drive alarm or limit switch | stops at once and keeps the fault until Linux clears it |
| No new target for 100 ms (adjustable) | slows down and stops (watchdog) |
| Target outside the travel | cut to the soft limits |
| Servo off | the position counts as unknown, so it must home again |

## Settings

| Register | Unit | Convert from |
|---|---|---|
| VMAX, VMIN, HOME_VEL | pulses per clock x 2³² | `mm_per_s * 25 / 1e8 * 2^32` |
| ACCEL | speed change per 1,024 clocks | `mm_per_s2 * 25 * 1024 / 1e16 * 2^32` |
| TARGET, SOFT_MIN, SOFT_MAX | pulses | `mm * 25` |

[goalie.py](../../../Computer_LinuxCore/kria/goalie.py) does these conversions. All registers are in
[REGISTERS.md](../../../docs/REGISTERS.md).

## Tests

`python3 run_tests.py goalie pcb direct` test this block inside the three top blocks, with a model of the
drive that counts every pulse. They cover homing, moves, reversing, limits, watchdog, E-stop, an
unplugged switch, a drive alarm and the length of every pulse.

`sim/waves/run.sh` makes the move in the figure and checks that it ends exactly on the target.

## Known limits

- `position` counts the pulses that were sent. If the belt slips, this block does not know.
- One motor per block. Goalie rotation needs a second one.
- It has no testbench of its own yet, only through the top blocks.
