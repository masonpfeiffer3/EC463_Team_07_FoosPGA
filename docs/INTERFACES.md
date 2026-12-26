# Interface between the KV260 and the breakout PCB

What each wire, bit and connector means. The Verilog, the Python and the PCB all follow this page, so change
it together with them.

![The two 32-bit words](../Computer_VerilogRTL/docs/figures/link_words.svg)

## Motor numbers

Even numbers slide a rod, odd numbers turn it. Only motor 0 is connected today.

| Motor | 0, 1 | 2, 3 | 4, 5 | 6, 7 |
|---|---|---|---|---|
| Rod | goalie | defense | midfield | attack |

## Pins between the KV260 (J2) and the PCB (J1)

| KV260 pin | FPGA pin | Signal | Direction | |
|---|---|---|---|---|
| J2.1 | H12 | `SCLK` | to PCB | 20 MHz |
| J2.3 | E10 | `SDO` | to PCB | output word |
| J2.5 | D10 | `SDI` | to FPGA | input word |
| J2.7 | C11 | `STROBE` | to PCB | start of a frame |
| J2.2 | B10 | `OUT_EN` | to PCB | 0 = every output off |
| J2.4 | E12 | `ENC_CLK` | to PCB | encoders, not used yet |
| J2.6 | D11 | `ENC_MOSI` | to PCB | encoders, not used yet |
| J2.8 | B11 | `ENC_MISO` | to FPGA | encoders, not used yet |
| J2.9, J2.10 | | GND | | |
| J2.11, J2.12 | | 3.3 V | | powers only the chip that drives `SDI` and `ENC_MISO` |

All signals are 3.3 V. Keep the cable under 150 mm.

## Output word, FPGA to PCB

Bit 31 goes first.

| Bits | Signal | 1 means |
|---|---|---|
| 7:0 | `STEP` | pulse, bit n = motor n |
| 15:8 | `DIR` | direction, bit 8 + n = motor n |
| 23:16 | `EN` | servo on, bit 16 + n = motor n |
| 24 | `CAM_TRIGGER` | camera trigger |
| 27:25 | `ENC_ADDR` | which encoder |
| 28 | `ENC_EN` | an encoder is selected |
| 29 | `ALM_CLR` | clear the alarm of all drives |
| 30 | `SPARE_OUT` | |
| 31 | `STATUS_LED` | LED on the PCB. Also comes back as input bit 30 |

## Input word, PCB to FPGA

A bit is 1 when its input is connected to GND. Switches are wired normally closed, so 1 is normal, and a pressed
switch or a broken wire both read 0.

| Bits | Signal | 1 means |
|---|---|---|
| 3:0 | `HOME` | home switch not pressed, bit n = motor 2n |
| 7:4 | `LIM` | limit switch not pressed, bit 4 + n = motor 2n |
| 15:8 | `ALM` | drive ready, bit 8 + n = motor n |
| 27:16 | | not used, reads 0 |
| 28 | `ESTOP_OK` | E-stop released |
| 29 | `MPWR_N` | 48 V is **missing** |
| 30 | `OUT_LOOPBACK` | output bit 31 of the previous frame |
| 31 | `SPARE_IN` | |

Normal values: `0x3000_0011` with 48 V off, `0x1000_0111` with 48 V and the servo on. Bit 30 blinks on
top of that.

## Timing

![One frame](../Computer_VerilogRTL/docs/figures/link_frame.svg)

| | Value |
|---|---|
| Clock | 20 MHz |
| `STROBE` low | 100 ns |
| Frame | 1.73 µs, 579,670 per second measured |
| Outputs change | one frame after they are sent |
| `SDI` sample settings that work | 6 to 15, 11 in use |
| Step pulse | 4 µs high, 4 µs low |
| Direction before step | 10 µs |

## What keeps the motors off

The outputs are on only while `OUT_EN` is 1 **and** the E-stop is released. A gate on the PCB does this, without the
FPGA. When the outputs are off, resistors hold every step, direction and enable signal at 0. That is also the state
while the KV260 boots or is unplugged.

## Connectors for the goalie

| Connector | What | Wiring |
|---|---|---|
| J601 | drive of motor 0 | 1 +5 V to PULSE+, 2 PULSE-, 3 +5 V to SIGN+, 4 SIGN-, 5 24 V to ICOM, 6 DI1 servo on, 7 DI2 clear alarm, 8 GND to DO-, 9 DO+ ready |
| J617 | home switch | 2 signal, 3 GND, normally closed |
| J621 | limit switch | 2 signal, 3 GND, normally closed |
| J626 | E-stop | 1 signal, 2 GND, normally closed |
| J201, J202 | 5 V and 24 V supply | **the same connector side by side.** 24 V into J201 destroys the 5 V input |
| J627 | senses the 48 V | 1 48 V+, 2 48 V- |

J602 to J608 are the other drives, J609 to J616 the encoders, J618 to J620 and J622 to J624 the other switches.

## Drive settings (StepperOnline DSY-400RS)

| Parameter | Value | Why |
|---|---|---|
| P04.05 | 2000 | pulses per motor turn. With 80 mm per turn this gives 25 pulses per mm |
| P04.21 | 0 | step and direction |
| P02.21 | 1 | the drive's output says "servo ready" |
| Address switch 1 | on | with all switches off the drive starts with a red alarm light |
