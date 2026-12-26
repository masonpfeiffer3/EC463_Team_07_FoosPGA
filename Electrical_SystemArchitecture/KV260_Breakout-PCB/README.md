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
| `production/` | What was sent to JLCPCB: Gerbers and drill files (zip), parts list (R203 corrected since), part positions |

## Changes since the order

The copper is the same as the ordered board. On 2026-12-25 the schematic was
brought up to date with two changes that had only been made on the layout:

- U405, U406, U407 (74LVC06A) and C405, C406, C407 are on +3V3. The schematic
  still had them on +5V, and these chips are rated for 1.65 to 3.6 V.
- R203 (24 V LED resistor) is 10k. The schematic still had 4.7k.

R203 also had the part number of a 4.7k resistor (C23162). It is now C25804,
the same 10k part as the other 0603 resistors, in the schematic, the layout and
`production/bom.csv`. That is the only change to the files in `production/`.

"Update PCB from Schematic" is safe to use again, but leave "Delete footprints
with no symbols" off. The four mounting holes are only on the layout.

## Checks

Run with KiCad 10.0.9 on 2026-12-26:

- Board rules: 0 errors, 0 unconnected pads. 9 warnings: 6 silkscreen lines at
  the board edge that were already accepted, and 3 footprints that differ from
  KiCad's current library.
- Board against schematic: 4 differences, all of them the mounting holes.
- Schematic rules: 0 errors, 1 warning (`ENC_MOSI` is used only once).
- Gerbers made from this layout match the ordered ones on every copper, mask,
  paste, outline and drill layer. The silkscreen differs only in the logo.
