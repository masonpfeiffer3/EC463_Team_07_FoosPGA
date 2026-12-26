# FoosPGA (Team 07)

FoosPGA is a foosball table that plays against you. A camera above the table
watches the ball 210 times a second. An FPGA (the AMD Kria KV260) finds the
ball, works out where it is going, and moves the goalie in front of it with a
servo motor.

![The camera video with the ball position found by two versions of the detector](Computer_VerilogRTL/docs/media/camera_v6_vs_v7.gif)

*The real table through our camera, slowed down about 7 times. Left: the detector that is
on the board today. Right: the new version, run in simulation on the same
frames. The green cross is where each one says the ball is.*

**What works today:** the goalie blocks shots on the real table by sliding side
to side. [Video of a block](https://drive.google.com/file/d/1Ahwail-u7em3bweGSIf3e8ezzEB0pEan/view?usp=sharing).
**What is next:** the new ball detector on the board, then goalie rotation.

## How it works

![Datapath from the camera to the motor](Computer_VerilogRTL/docs/figures/datapath.svg)

Each block has its own page with what it does, a figure, its tests and what
is still missing.

| Block | Page | On the board | Simulated |
|---|---|---|---|
| Capture and display | [EC551_Project](https://github.com/Ethanm1250/EC551_Project), not here yet | yes | there |
| Detect: find the ball | [DETECTION.md](Computer_VerilogRTL/rtl/vision/DETECTION.md) | v6 yes, v7 not yet | yes |
| Track: speed and prediction | [TRACKING.md](Computer_VerilogRTL/rtl/vision/TRACKING.md) | yes | yes |
| Strategy: where to stand | [rtl/strategy](Computer_VerilogRTL/rtl/strategy/README.md) | yes | yes |
| Motion: speed ramp and motor pulses | [rtl/motion](Computer_VerilogRTL/rtl/motion/README.md) | yes | yes |
| PCB link: 5 wires to 8 motors | [rtl/link](Computer_VerilogRTL/rtl/link/README.md) | yes | yes |
| Top blocks for Vivado | [rtl/top](Computer_VerilogRTL/rtl/top/README.md) | yes | yes |
| Breakout PCB | [KV260_Breakout-PCB](Electrical_SystemArchitecture/KV260_Breakout-PCB/README.md) | yes | |
| Linux tools | [kria](Computer_LinuxCore/kria/README.md) | yes | driver only |
| Linear stage | [Mechanical_RodActuation](Mechanical_RodActuation/README.md) | yes | |

## Start here

| You want to | Read |
|---|---|
| See how the blocks connect, their timing and clocks | [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) |
| Run or add a test | [docs/TESTING.md](docs/TESTING.md) |
| Look up a register | [docs/REGISTERS.md](docs/REGISTERS.md) |
| Look up a PCB bit, pin or connector | [docs/INTERFACES.md](docs/INTERFACES.md) |
| Run the goalie on the table | [Computer_LinuxCore/kria](Computer_LinuxCore/kria/README.md) |

Every test runs with one command, on any Linux machine or WSL. No board and no
Vivado needed:

```
sudo apt install verilator python3-numpy
python3 run_tests.py
```

GitHub runs the same command on every push. The result is the check mark next
to the commit.

## Folders

| Folder | What |
|---|---|
| `Computer_VerilogRTL` | The FPGA design: Verilog, testbenches, simulations, Vivado scripts |
| `Computer_LinuxCore` | Python programs that run on the KV260 under Ubuntu |
| `Computer_RTOSControl` | For code on the KV260's real-time processor. Empty, not used so far |
| `Electrical_SystemArchitecture` | Wiring, power and the breakout PCB (KiCad) |
| `Mechanical_RodActuation` | The linear stage that slides the goalie rod |
| `DataSheets` | Camera, servo and power supply manuals |
| `docs` | Pages about the whole system |

## Working on this repo

1. Make a branch from `main`, and keep it to one topic.
2. Run `python3 run_tests.py` before you push.
3. Open a pull request and let a teammate look at it.
4. If you change a register, a signal or a pin, change its page in the same
   pull request.

## Team

<p align="center">
<img src="./images/thisismyteam.png" width="50%" alt="Team 07">
</p>

- [Team Google Drive](https://drive.google.com/drive/u/1/folders/1HSWW8e8HxwHPLZcLo6FfCO6m2fV2Ahi7)
- [Team Board](https://app.notion.com/p/Team07_ProjectBoard-3da2b21b7a028070acded2745a7e6e01?source=copy_link)

The ball detector and tracker started in the EC551 class project by Ethan
Manfredi, Kevin Zhang, Conor Ruane and Michael Salak.
