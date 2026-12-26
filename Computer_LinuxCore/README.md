# Computer_LinuxCore

Programs that run on the KV260's ARM processor under Ubuntu. They do not take part in the fast loop. The FPGA
does the tracking, the strategy and the motor control by itself. Linux switches things on, checks them and shows
what is going on.

| Folder | What |
|---|---|
| [kria/](kria/README.md) | Start, calibrate and watch the goalie |

The camera setup, the display program and `vision.py` are still in
[EC551_Project](https://github.com/Ethanm1250/EC551_Project/tree/main/FoosPGA/sw/kria).
