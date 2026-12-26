# Logic-analyser bench test (no PCB, no motor)

Proves the whole KV260 side before the breakout PCB arrives: Python → AXI →
motion core → serializer → Pmod pins. The decoder replays what the PCB's
'595s would do with the captured SCLK/SDO/STROBE and counts every STEP pulse,
so you can check it against the FPGA's POSITION register.

Simulated end to end (`tb_la_bench.v`, not in this repo): the decoder reproduces POSITION
exactly from both a VCD and a 24 MS/s CSV capture.

## 1. Build a SLOW_TEST bitstream
Block design → double-click the `goalie_pcb_axi` module → set **SLOW_TEST = 1**
→ generate the bitstream. Save the `.bit` + `.hwh` as e.g. `foospga_slow.*` so
it can't be mistaken for the real build. (Everything else is unchanged.)

| | Normal | SLOW_TEST = 1 |
|---|---|---|
| SCLK | 20 MHz | **2 MHz** (12 samples/bit at 24 MS/s) |
| Frame | ~1.78 µs | ~17.3 µs |
| STEP high / low (FPGA side) | 4 / 4 µs | 40 / 40 µs |
| DIR setup | 10 µs | 100 µs |
| Max step rate | 125 kHz | ~12.5 kHz |

STATUS bit 23 reads 1 on a SLOW_TEST build. `la_bench.py` warns if it's 0.
**Never drive the real motor at speed with a SLOW_TEST build.**

## 2. Wire it (KV260 off)
KV260 labels (J2 odd/even), not Digilent numbering:

| Signal | KV260 J2 | Analyser |
|---|---|---|
| SCLK | J2.1 | D0 |
| SDO | J2.3 | D1 |
| STROBE | J2.7 | D2 |
| OUT_EN | J2.2 | D3 |
| GND | J2.9 (or J2.10) | GND |
| **SDI** | **J2.5** | **10 kΩ to 3.3 V (J2.11)**: no analyser channel |

Meter J2.9/J2.11 for GND/3.3 V before connecting. The SDI pull-up makes every
input bit read 1: E-stop OK, switches closed, drive DO1 "ready", so the axis
enables. (48 V reads "absent" and the loopback check fails, but those only
affect status.) Don't call `home()`: the home switch never opens. The script
uses `home_here()`.

## 3. Run
On the KV260 (copy `goalie.py` and `la_bench.py` from `Computer_LinuxCore/kria/` next to the bitstream):
```
sudo -i; source /etc/profile.d/pynq_venv.sh
python3 la_bench.py foospga_slow.bit
```
When it says so, start a capture of **≥ 8 s at 24 MS/s** on D0–D3, then
press Enter. It runs: servo on → +1000 → −500 → toward +2000 then retargets
to +200 mid-move (a real reversal) → 0 → servo off, and prints the final
POSITION.

Capture with PulseView (then File → Export → Value Change Dump), or:
```
sigrok-cli -d fx2lafw --config samplerate=24m --time 8s --channels D0,D1,D2,D3 -O vcd -o capture.vcd
```

## 4. Decode (on the PC, Python 3, no packages needed)
```
python3 Computer_LinuxCore/kria/la_decode.py capture.vcd --expect-net 0
```
(use the POSITION `la_bench.py` printed). Add `--events pins.csv` to dump every
reconstructed pin change.

Expected report (numbers worked out for that sequence; the simulation ran a shorter version of it):
```
frame period median                ~17.3 us                 OK
EN -> 1 ... EN -> 0
steps while EN = 0                 0                         OK
forward / backward                 ~3000 / ~3000
net (should equal final POSITION)  0                         OK
runs (direction x count):  +1000  -1500  +~2000  -~1500      (3rd/4th depend on timing)
STEP high min / low min            >= 33 us                  OK
DIR setup before STEP, min         >= 83 us                  OK
fastest step rate seen             ~5300 Hz   (5000 cruise; one-frame jitter per interval)
```

## If something is off
| Symptom | Likely cause |
|---|---|
| frame period nonsense / 0 frames | Normal (20 MHz) bitstream loaded, or D0/D2 swapped |
| frames OK, no STEP pulses | Axis not enabled: E-stop bit 0 → check the SDI pull-up |
| EN never goes to 1 | `servo_on()` raised: read the printed faults |
| net ≠ POSITION | Capture started late or ended early, or sample rate < 24 MS/s; re-capture |
| steps while EN = 0 > 0 | Real bug: stop and find it before connecting a motor |
