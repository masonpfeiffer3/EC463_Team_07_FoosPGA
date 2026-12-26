# KV260 breakout PCB, rev A1

This board sits between the KV260 Pmod connector and the motor drives. It turns
one serial link from the FPGA into the step, direction and enable signals for
8 motor axes, and reads back the home and limit switches, drive alarms and
E-stop. It was ordered from JLCPCB on 2026-11-08 and is the board on the table.

![Top of the board](docs/board_top.png)

Read the schematic without KiCad: [docs/schematic.pdf](docs/schematic.pdf).
To open the project, use **KiCad 10** or newer and open `KV260_Breakout-PCB.kicad_pro`.

| File | What |
|---|---|
| `power.kicad_sch` | 5 V and 24 V inputs, protection, 3.3 V regulator |
| `pmod.kicad_sch` | Connector to the KV260, buffers, output-enable safety gate |
| `out_chain.kicad_sch` | Four 74AHCT595 shift registers and the drive output stage |
| `in_chain.kicad_sch` | Input filters and four 74HCT165 shift registers |
| `io.kicad_sch` | Connectors for drives, encoders, switches and E-stop |
| `KV260_Breakout-PCB.kicad_pcb` | The 4-layer board layout |
| `foospga-motor-io.kicad_sym` | Our own schematic symbols |
| `production/` | What was sent to JLCPCB: Gerbers and drill files (zip), parts list, part positions |

## Fix the schematic before the next revision

Two late changes were made on the board layout but not in the schematic. The
board is right and the schematic is out of date.

**Do not run "Update PCB from Schematic" until these are fixed. It would undo both.**

| Part | Board (correct) | Schematic (old) | Why it matters |
|---|---|---|---|
| U405, U406, U407 (74LVC06A) and C405, C406, C407 | +3V3 | +5V | The 74LVC06A is rated for 1.65 to 3.6 V |
| R203 (24 V LED resistor) | 10k | 4.7k | 4.7k ran at the resistor's 100 mW limit |

R203 also still has the 4.7k part number (C23162) in the board, the schematic
and `production/bom.csv`. Change it before ordering again.

## Checks

Run with KiCad 10.0.9 on 2026-12-26:

- Board rules: 0 errors, 0 unconnected pads. 9 warnings: 6 silkscreen lines at
  the board edge that were already accepted, and 3 footprints that differ from
  KiCad's current library.
- Board against schematic: 11 differences. 7 are the two changes above, and 4
  are the mounting holes, which are only on the board.
- Schematic rules: 0 errors, 1 warning (`ENC_MOSI` is used only once).
- Gerbers made from this layout match the ordered ones on every copper, mask,
  paste, outline and drill layer. The silkscreen differs only in the logo.
