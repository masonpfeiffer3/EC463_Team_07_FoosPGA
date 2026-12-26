# Backup: drive the goalie straight from the Pmod pins (no PCB)

If the PCB isn't ready, this runs the same full demo: camera → tracking → prediction → goalie motor, with the live page. The PCB is replaced by a breadboard like the Pico 2 W bench test.

**What changes:** only the FPGA top level and the XDC.
- `goalie_direct_axi.v` replaces the '595/'165 serializer with 8 direct pins. It uses the same motion core and the same register map and ID.
- STATUS bit 24 marks this build.
- So `goalie.py`, `goalie_loop.py`, `Arducam_frames.py`, the strategy and the web page run unchanged; the bring-up tool just skips the SDI phase sweep.

Simulated: `tb_goalie_direct.v` 32/32, and `goalie.py` co-simulated against it (cocotb, 20/20, every STEP pulse counted at the pin).

## 1. Pmod J2 pin-out

KV260 J2 is numbered with odd pins on the top row.

| Pmod | KV260 | Signal | Dir | Breadboard | Active |
|---|---|---|---|---|---|
| 1 | J2.1 | `STEP_N` | out | BSS138 LV1 → HV1 → drive **10 PULSE−** | LOW = pulse |
| 2 | J2.3 | `DIR_N` | out | BSS138 LV2 → HV2 → drive **12 SIGN−** | LOW = opto on |
| 3 | J2.5 | `SRV_ON` | out | 1 kΩ → Q1 2N2222 base; collector → drive **3 DI1** | HIGH = servo on |
| 4 | J2.7 | `ALM_CLR` | out | 1 kΩ → Q2 2N2222 base; collector → drive **4 DI2** (optional) | HIGH = reset |
| 7 | J2.2 | `DO1_N` | in | drive **7 DO+**; 10 kΩ pull-up to 3.3 V | LOW = DO1 on (ready) |
| 8 | J2.4 | `ESTOP_N` | in | E-stop 2nd NC contact to GND; 10 kΩ pull-up | LOW = loop closed = OK |
| 9 | J2.6 | `HOME_N` | in | home switch COM→GND, NC→pin; 10 kΩ pull-up (optional) | LOW = clear |
| 10 | J2.8 | `LIM_N` | in | limit switch COM→GND, NC→pin; 10 kΩ pull-up (optional) | LOW = clear |
| 6 / 12 | J2.11 / J2.12 | 3.3 V | — | BSS138 LV, the four pull-ups | — |
| 5 / 11 | J2.9 / J2.10 | GND | — | common logic ground | — |

**Every input fails safe.** Open means pressed, unplugged or a broken wire, and it reads HIGH, which the FPGA treats as "stop": E-stop open, switch hit, or drive not ready. Unused switch inputs must therefore be **jumpered to GND**, or limits/homing will refuse to run. The E-stop pin needs a jumper to GND until the button is wired.

## 2. Breadboard (same parts as the Pico test, `motor-bench-test.md` §3)

```
 5 V supply (LRS-35-5 or USB 5 V) ──┬── BSS138 module HV ── drive 9 PULSE+, 11 SIGN+
                                    │
 KV260 J2.11 (3.3 V) ───────────────┼── BSS138 module LV, 10 k pull-ups (DO1, E-stop, switches)
 J2.1 STEP_N ── LV1   HV1 ── drive 10 PULSE−
 J2.3 DIR_N  ── LV2   HV2 ── drive 12 SIGN−
 J2.5 SRV_ON ── 1 k ── Q1 base   (10 k base→emitter)   Q1 collector ── drive 3 DI1
 J2.7 ALM_CLR── 1 k ── Q2 base   (10 k base→emitter)   Q2 collector ── drive 4 DI2
 J2.2 DO1_N  ───────────────────────────────────────── drive 7 DO+      drive 8 DO− ── GND
 24 V supply + ─────────────────────────────────────── drive 6 ICOM
 GND: KV260 J2.9, BSS138 GND, Q1/Q2 emitters, 5 V −, 24 V −, drive 8 DO−
 48 V stays on the drive's own isolated side: never connects to this GND.
```

Same rules as the Pico test:
- **The BSS138 module needs all three supplies:** HV = 5 V, LV = 3.3 V and GND. The KV260 Pmod has no 5 V, so use the 5 V supply bought for the PCB or a USB 5 V.
- **Never use the BSS138 on DI1/DI2.** ICOM is 24 V; use the transistors.
- 24 V − **must** go to the common GND, because it is the return for the DI current.
- Check the 2N2222 pinout with a meter's diode test first.

Drive settings are unchanged (P02.01 = 1, P02.21 = 1, braking resistor, P10.04 = 1). **Set P04.05 = 2000 pulses/rev:** that keeps the BSS138 stage below ~30 kHz at goalie speeds (20 pulses/mm on a 100 mm/rev belt → 1.5 m/s = 30 kHz). The Pico test only proved this stage at a few kHz.

## 3. Build the bitstream (new Vivado project)

1. File → Project → New → `goalie_direct`. Make it a separate project from `goalie_axis.xpr`: the two XDCs put different signals on the same pins. Choose RTL project, no sources, board **Kria KV260**.
2. Tcl console: `source <path>/vivado/add_goalie_direct.tcl`
3. Generate Bitstream. Copy `goalie_direct_wrapper.bit` and its `.hwh` to the KV260 under the **same base name**, e.g. `foospga_direct.bit` and `foospga_direct.hwh`. The `.hwh` is in `goalie_direct.gen/sources_1/bd/goalie_direct/hw_handoff/`.

## 4. Bring-up (same tools as with the PCB)

Order: KV260 + bitstream **first**, then 24 V/5 V, then 48 V. Before the bitstream is loaded, the Pmod pins are not driven by our logic. Power down in reverse order: **48 V off before any reboot or bitstream reload.**

```
python3 goalie_bringup.py load foospga_direct.bit   # prints goalie_direct_axi_0 at 0xA0000000
python3 goalie_bringup.py link                      # "goalie_direct_axi [direct Pmod pins, no PCB]", 100,000 samples/s
python3 goalie_bringup.py inputs                    # E-stop jumper/button, DO1 (after 48 V), switches
python3 goalie_bringup.py jog --usteps-per-mm 1     # first moves in pulses, then 'cal 4000'
python3 goalie_bringup.py jog --usteps-per-mm K     # direction (+10 = toward the top of the camera picture)
```

Before connecting the drive, the logic analyser can go straight on J2.1/J2.3/J2.5. Run `jog` and you'll see STEP_N pulses of 4 µs low / ≥ 4 µs high, DIR_N settling ≥ 10 µs before the first pulse, and SRV_ON high while enabled. At this speed no special bitstream is needed.

## 5. Full demo

Exactly as in `RUN_ON_HARDWARE.md` §6–7:

```
python3 Arducam_frames.py --device 0 --goalie fpga --goalie-base 0xA0000000 \
    --usteps-per-mm K --max-speed-mm-s 500 --accel-mm-s2 5000 --clamp-mm 86 --home here
```

It starts **HELD** at the goal centre. Check the predictions on the live page, then press **Arm**. With switches wired, add `--home switch --home-mm M --limits` (§5b of the runbook).

## 6. Safety without the PCB

| PCB did | This build does |
|---|---|
| OE_N hardware interlock: E-stop loop open cuts STEP/DIR/EN at the '595 | Logic interlock: STEP_N/DIR_N go idle and SRV_ON goes low **within 3 clocks** of ESTOP_N going high (before the filter), plus latched F_ESTOP |
| Opto/driver isolation on the PCB | The drive's own optos isolate the 48 V side; the breadboard is 3.3/5/24 V only |

The interlock is logic now, so the **real** stop is still the E-stop's first NC contact cutting the 48 V supply's AC line (`goalie-mvp.md`). Test both before the demo:
- Press the E-stop while moving. 48 V drops, the page shows F_ESTOP / NOT READY, and the axis doesn't restart on release (Clear faults → Re-home → Arm).
- `kill -9` the Python process while moving. The watchdog stops the axis within about 0.1 s.
