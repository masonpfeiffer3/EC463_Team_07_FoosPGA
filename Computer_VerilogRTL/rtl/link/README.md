# PCB link (`pcb_chain_io.v`)

**Status:** on the board. 579,670 frames per second measured.

## What it does

The KV260 has only 8 free pins, and 8 motors with their switches need far more. This block sends
32 output bits and reads 32 input bits over 5 of those pins, using shift registers on the
[breakout PCB](../../../Electrical_SystemArchitecture/KV260_Breakout-PCB/README.md) (74AHCT595 for outputs, 74HCT165 for inputs).

![One frame from the real Verilog](../../docs/figures/link_frame.svg)

One frame:

1. `STROBE` goes low for 100 ns. The PCB takes a snapshot of the switches.
2. `STROBE` goes high. The bits sent in the previous frame appear at the outputs, all at once.
3. 32 clock pulses send the next outputs and bring in the snapshot.

Then it starts again, without a break. An output is therefore at most about two frames old (3.5 µs).

![The two 32-bit words](../../docs/figures/link_words.svg)

Grey fields are not used by the goalie. The meaning of every bit is in [INTERFACES.md](../../../docs/INTERFACES.md).

## Finding the right moment to read

The input bits come back late, after two cables and two chips. The delay is not known in advance,
so the block can sample at 32 different times, 5 ns apart (`SDI_PHASE`). The setup program tries all
of them and takes the middle of the ones that work. On our board 6 to 15 work, and it uses 11.

To check the wires, output bit 31 is wired back to input bit 30. In test mode the block flips it
every frame and counts the frames where it does not come back.

## Signals

| Signal | Meaning |
|---|---|
| `out_word`, `in_word` | the two words |
| `sdi_phase` | when to sample, in 5 ns steps |
| `loopback_test`, `loopback_ok` | wire check |
| `frame_toggle` | flips once per frame, so the 100 MHz side knows there is a new `in_word` |
| `out_en` | goes high after two frames. Until then the PCB keeps every motor off |
| `sclk`, `sdo`, `sdi`, `strobe` | the wires, pins in [goalie_pcb.xdc](../../constraints/goalie_pcb.xdc) |

## Tests

- `python3 run_tests.py goalie pcb` run it against a model of the PCB with a 30 ns cable delay,
  including the search for the sample time.
- `sim/waves/run.sh` makes the figure and checks both words. It gives 1,730 ns per frame. The real board gives
  1,725 ns.

## Known limits

- The sample time goes back to 9 after each load, so the search must run every time.
- Keep the E-stop released during the search. It reports "no good phase" otherwise.
- The encoder pins are held low. Reading the rod encoders is not written yet.
