# Electrical_SystemArchitecture

Power, wiring and the breakout PCB between the KV260 and the motor drives.

**Status:** one motor is wired, the linear axis of the goalie. The PCB has connectors for 8.

![Power and wiring](../Computer_VerilogRTL/docs/figures/power.svg)

| Page | What |
|---|---|
| [KV260_Breakout-PCB](KV260_Breakout-PCB/README.md) | The board: schematic, layout, production files |
| [INTERFACES.md](../docs/INTERFACES.md) | Every pin, bit and connector between FPGA, PCB and drive |
| [PCB link](../Computer_VerilogRTL/rtl/link/README.md) | The Verilog that talks to the board |

## Supplies

| Supply | Goes to | Used for |
|---|---|---|
| 5 V (Mean Well LRS-35-5) | PCB J201 | PCB logic and switch inputs. The PCB makes 3.3 V from it |
| 24 V (Mean Well RS-25-24) | PCB J202 | The drive's enable and alarm-clear inputs. Set jumpers JP201 and JP202 to 24 V |
| 48 V (Mean Well LRS-600-48) | drive, and J627 on the PCB | Motor power. The PCB only checks whether it is there |
| 3.3 V from the KV260 | PCB J1 | Only the chip that sends signals back to the KV260, so an unpowered FPGA never gets a voltage on its pins |

## E-stop

The button has two contacts that open when it is pressed:

1. One is in the 120 V wire to the 48 V supply. Motor power goes away within a few hundred milliseconds.
2. The other goes to J626. The PCB switches off step, direction and enable at once, without the FPGA.

The 5 V and 24 V supplies stay on, so the FPGA can still see that the button was pressed. The motor is not braked, it rolls
to a stop.

> This is the wiring as it was planned in November, with a 10 A slow-blow fuse in the hot wire and a 10 Ω, 100 W
> braking resistor on the drive. Compare it with the table before you rely on it. For more than one motor the button
> should switch a contactor instead of the 48 V supply directly.

## Before you switch it on

- **J201 and J202 are the same connector side by side.** 24 V into the 5 V input destroys it. Measure first.
- Order: 5 V, 24 V, KV260 and its design, then 48 V last.
- Switch the 48 V off first before you load a design, reboot or touch the goalie rod.
- 48 V minus and the PCB's ground are connected at J627. Never clip a scope ground to anything else on the 48 V side.
- An unplugged switch or a broken wire reads as "pressed" and stops the motor.

## Tests

| What | Result |
|---|---|
| KiCad board rules and board against schematic | 0 errors, see the [PCB page](KV260_Breakout-PCB/README.md) |
| Serial link with the real board | 579,670 frames per second, sample settings 6 to 15 work |
| Simulation of the link and of an E-stop during a move | `python3 run_tests.py pcb` |
