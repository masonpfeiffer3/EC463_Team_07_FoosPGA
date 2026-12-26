# Registers

All registers are 32 bits. Linux reads and writes them through `/dev/mem`, see
[goalie.py](../Computer_LinuxCore/kria/goalie.py). The lists follow the headers of
[vision_regs.v](../Computer_VerilogRTL/rtl/vision/vision_regs.v) and
[foos_goalie_axi.v](../Computer_VerilogRTL/rtl/top/foos_goalie_axi.v). If they ever differ, the
Verilog is right.

RW = read and write, RO = read only, WO = write only (any value unless a value is given).

> Read the ID register first. Reading an address where nothing is mapped freezes the board.

## Vision, `0xB003_0000`

### Settings

| Offset | Name | Bits | After reset |
|---|---|---|---|
| `0x00` | CTRL | see below | `0x0000_0E19` |
| `0x04` | CROP_X | [9:0] left, [25:16] right, pixels | 0, 639 |
| `0x08` | CROP_Y | [9:0] top, [25:16] bottom, pixels | 0, 399 |
| `0x0C` | BLOB | [9:0] fewest pixels of a ball, [25:16] most | 100, 600 |
| `0x10` | BALL | [9:0] pixels of a whole ball | 160 |
| `0x20` | TRK_GAIN | [7:0] alpha, [15:8] beta, x 256 | 128, 32 |
| `0x24` | TRK_ROD | [9:0] goalie rod x, [23:16] pixels off the guess that count as a hit | 600, 12 |
| `0x28` | TRK_WALL | [9:0] top wall, [25:16] bottom wall (where the ball center bounces) | 7, 392 |
| `0x2C` | TRK_WIN | [7:0] search window, half size, [15:8] frames to coast | 24, 15 |
| `0x30` | TRK_XWALL | [9:0] left wall, [25:16] right wall | 0, 639 |
| `0x34` | TRK_GOAL | [9:0] goal mouth top, [25:16] bottom | 150, 232 |
| `0x40` to `0x5C` | MASK0 to MASK7 | [9:0] left edge at row 0, [25:16] right edge, [31] on | 0 |
| `0x60` to `0x7C` | SLOPE0 to SLOPE7 | [7:0] signed, pixels to the right per 256 rows | 0 |

CTRL bits:

| Bit | Meaning | After reset |
|---|---|---|
| 7:0 | how much brighter than the background a pixel must be | 25 |
| 8 | old mode: plain brightness instead of background | 0 |
| 9 | show the rod masks on the display | 1 |
| 10 | count only pixels that got brighter | 1 |
| 11 | learn the background again after a big light change | 1 |
| 12 | rescue: try the best search box while coasting | 0 |
| 13 | freeze the track log | 0 |
| 14 | slide learning (v7) | 0 |
| 15 | correct the center of a partly hidden ball (v7) | 0 |
| 16 | write 1 to learn the background now, reads 0 | |

### Status, read only

| Offset | Name | Bits |
|---|---|---|
| `0x80` | DET_POS | [13:0] x, [29:16] y (pixels x 16), [30] found, [31] background ready |
| `0x84` | DET_INFO | [11:0] pixels, [13:12] mode (0 search, 1 seed, 2 window), [14] learning, [15] seed valid, [26:16] best box, [27] partly hidden |
| `0x88` | TRK_POS | [13:0] x, [29:16] y (pixels x 16), [31:30] state (0 searching, 1 locked, 2 coasting) |
| `0x8C` | TRK_VEL | [15:0] vx, [31:16] vy, signed, pixels per frame x 256 |
| `0x90` | TRK_PRED | [13:0] y at the rod (pixels x 16), [15] valid, [27:16] frames to go, [28] bounce, [29] hit |
| `0x94` | FRAME | [15:0] detector frames, [31:16] tracker frames |
| `0x98` | ID | `0x5649_5336` ("VIS6") |
| `0x9C` | TRK_INFO | [3:0] sightings since the last hit, [8:4] frames since the last sighting |
| `0xC8` | HELD_POS | [13:0] x, [29:16] y (pixels x 16) of a covered ball |
| `0xCC` | HELD_INFO | [0] held, [1] goal, [6:4] rod, 0 to 7 from left to right |

### Track log and display

| Offset | Name | | Bits |
|---|---|---|---|
| `0xA0` | LOG_RADDR | RW | [12:0] record to read |
| `0xA4` to `0xB0` | LOG_DATA0 to 3 | RO | that record. Read them in order: DATA0 takes a copy and moves on to the next record |
| `0xB4` | LOG_HEAD | RO | [12:0] where the next record goes, [31] frozen |
| `0xB8` | LOG_COUNT | RO | records since reset |
| `0xBC` | DISP_CTRL | RW | [0] predicted path, [1] text, [2] blend the path. Reset 7 |
| `0xC0` | HUD_ADDR | RW | [11:0] text cell, row x 120 + column |
| `0xC4` | HUD_DATA | WO | [7:0] character, [11:8] color, [12] dark box. Moves on by one cell |

## Goalie, `0xB010_0000`

The bench builds `goalie_pcb_axi` and `goalie_direct_axi` have the registers `0x00` to `0x64`, at
`0xA000_0000`.

### Motor

| Offset | Name | | Meaning | After reset |
|---|---|---|---|---|
| `0x00` | ID | RO | `0x60A1_1E03` (bench builds `0x60A1_1E02`) | |
| `0x04` | CONTROL | RW | see below | `0x100` |
| `0x08` | STATUS | RO | see below | |
| `0x0C` | TARGET | RW | target in pulses, signed. Also feeds the watchdog | 0 |
| `0x10` | VMAX | RW | top speed, pulses per clock x 2³² | 0 |
| `0x14` | VMIN | RW | start and stop speed | 0 |
| `0x18` | ACCEL | RW | speed change per 1,024 clocks | 0 |
| `0x1C`, `0x20` | SOFT_MIN, SOFT_MAX | RW | travel limits in pulses | none |
| `0x24` | POSITION | RO | pulses sent | |
| `0x28` | VELOCITY | RO | speed now | |
| `0x2C` | SET_POS | WO | "the carriage is here", only while stopped | |
| `0x30` | WDOG_TIMEOUT | RW | clocks without a target before it stops, 0 = off | 10,000,000 (100 ms) |
| `0x34` | WDOG_KICK | WO | feeds the watchdog | |
| `0x38` | FAULT_CLEAR | WO | clears faults | |
| `0x3C` | STOP | WO | slow down and stop | |
| `0x40` | HOME | WO | look for the home switch | |
| `0x44` | HOME_VEL | RW | speed of that search | 0 |
| `0x48` | HOME_POS | RW | position of the switch, in pulses | 0 |
| `0x4C` | ACT_TARGET | RO | the target after limiting | |

CONTROL bits: 0 servo on, 1 invert direction, 2 invert enable, 3 invert drive ready, 4 ignore drive ready,
5 clear the drive's alarm, 6 use the limit switches, 7 link test, 8 refuse targets until homed.

STATUS bits (bit 23 is 1 in the slow bench build):

| Bit | Meaning | Bit | Meaning |
|---|---|---|---|
| 0 | servo is on and ready | 11 | fault: watchdog |
| 1 | moving | 12 | fault: a pulse was dropped |
| 2 | on target | 13 | fault: ran into a limit switch |
| 3 | direction | 14 | homed |
| 4 | servo-on is being sent | 15 | homing |
| 5 | drive says ready | 16 | E-stop released |
| 6 | on the home switch | 17 | fault: E-stop was pressed |
| 7 | on the limit switch | 18 | 48 V present |
| 8 | STOP in effect | 19 | switch inputs valid |
| 9 | fault: drive stopped being ready | 20 | link check ok |
| 10 | fault: drive never got ready | 21, 22 | outputs on, everything halted |

### PCB link

| Offset | Name | | Meaning | After reset |
|---|---|---|---|---|
| `0x50` | INPUTS | RO | last input word, see [INTERFACES.md](INTERFACES.md) | |
| `0x54` | OUTPUTS | RO | output word being sent | |
| `0x58` | SDI_PHASE | RW | when to sample, 0 to 31, 5 ns steps | 9 |
| `0x5C` | LOOPBACK_ERRS | RO | failed link checks. Any write clears it | |
| `0x60` | IO_SPARE | RW | [0] camera trigger, [1] spare output | 0 |
| `0x64` | FRAME_COUNT | RO | frames received | |

### Strategy (only in `foos_goalie_axi`)

| Offset | Name | | Meaning | After reset |
|---|---|---|---|---|
| `0x68` | STRAT_CTRL | RW | [0] auto, [1] arm, [2] use the prediction, [3] use shadow | `0x0C` |
| `0x6C` | GOAL | RW | [9:0] goal center y, [25:16] goal line x, pixels | 191, 585 |
| `0x70` | ROD | RW | [9:0] goalie rod x, [25:16] how far from the center, pixels | 555, 32 |
| `0x74` | STRAT_OPT | RW | [7:0] frames without a ball before CENTER, [31:16] largest step per frame (0 = any) | 30, 0 |
| `0x78` | CAL_A | RW | pulses per (pixel x 16), x 65,536, signed | 0 |
| `0x7C` | CAL_B | RW | pulses at the goal center | 0 |
| `0x80` | CAL_C | RW | the other way round, for the display | 0 |
| `0x84` | ARM_TIMEOUT | RW | clocks before it disarms by itself, 0 = never | 50,000,000 (0.5 s) |
| `0x88` | HEARTBEAT | WO | stay armed | |
| `0x8C` | STRAT_STATUS | RO | [13:0] target (pixels x 16), [18:16] mode, [19] armed, [20] auto | |
| `0x90` | STRAT_PULSES | RO | target in pulses | |
| `0x94` | POS_PX | RO | [13:0] motor position in pixels x 16 | |
| `0x98` | VIS_FRAMES | RO | tracker results received | |
| `0x9C` | TRK_IN | RO | last one: [13:0] y, [15:14] state, [16] prediction valid, [20:17] sightings | |
