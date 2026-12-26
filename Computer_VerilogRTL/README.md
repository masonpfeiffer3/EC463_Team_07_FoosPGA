# Computer_VerilogRTL

The FPGA design: ball detection and tracking, the goalie strategy, the motor control and the link to
the breakout PCB. It runs in the programmable logic of the KV260.

![Datapath](docs/figures/datapath.svg)

| Folder | What | Page |
|---|---|---|
| `rtl/vision/` | Camera pixels in, ball position and prediction out | [Overview](rtl/vision/README.md), [detection](rtl/vision/DETECTION.md), [tracking](rtl/vision/TRACKING.md) |
| `rtl/strategy/` | Ball position in, goalie target out | [README](rtl/strategy/README.md) |
| `rtl/motion/` | Target in, motor pulses out | [README](rtl/motion/README.md) |
| `rtl/link/` | Serial link to the breakout PCB | [README](rtl/link/README.md) |
| `rtl/top/` | The blocks that go into Vivado, with their registers | [README](rtl/top/README.md) |
| `tb/` | Testbenches, in the same folder names as `rtl/` | [README](tb/README.md) |
| `sim/` | Simulations of detection and of the goalie | [README](sim/README.md) |
| `vivado/`, `constraints/` | Scripts that add the blocks to a Vivado design, and the pins | [README](vivado/README.md) |
| `docs/` | Vision v7 guide, bench test, backup build, figures and videos | |

How the blocks fit together is in [ARCHITECTURE.md](../docs/ARCHITECTURE.md), and the registers are in
[REGISTERS.md](../docs/REGISTERS.md).

## Run the tests

From the top folder of the repo:

```
sudo apt install verilator python3-numpy
python3 run_tests.py
```

More in [TESTING.md](../docs/TESTING.md).

## Not here yet

- Camera capture and display. They are in
  [EC551_Project](https://github.com/Ethanm1250/EC551_Project).
- The full Vivado block design.
- `tb_la_bench.v`, the simulation of the logic-analyser bench test that
  `docs/BENCH_TEST.md` mentions. It has not been found yet.
