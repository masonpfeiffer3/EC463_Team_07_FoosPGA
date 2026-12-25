#!/usr/bin/env python3
"""
pl_probe.py: read one register from each AXI block, in order, printing BEFORE
each read. If the board freezes, the last line on the screen says which read
hung. Reads only; writes nothing.

    sudo ./start_cam.sh            # first, always (sets AFI_FS, loads cam_track)
    sudo python3 pl_probe.py       # or: sudo python3 pl_probe.py goalie   (goalie only)
    sudo python3 pl_probe.py write # goalie write test: SDI_PHASE read, written back
                                   # with the SAME value, read again (changes nothing)
"""
import mmap, os, sys, time

AFI_FS = 0xFD615000
BLOCKS = [                          # (name, base, offset)  from the Vivado address map
    ("axi_gpio_0      ", 0xB0020000, 0x0),
    ("axi_iic_0 (SR)  ", 0xB0000000, 0x104),
    ("vision_tracker_0", 0xB0030000, 0x0),
    ("foos_goalie_axi ", 0xB0100000, 0x0),   # ID, expect 0x60A11E03
]

def wr(base, off, val):
    fd = os.open("/dev/mem", os.O_RDWR | os.O_SYNC)
    try:
        m = mmap.mmap(fd, 0x1000, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE, offset=base)
    finally:
        os.close(fd)
    import numpy as np
    np.frombuffer(m, np.uint32)[off >> 2] = np.uint32(val)   # one aligned 32-bit write
    m.close()

def rd(base, off):
    fd = os.open("/dev/mem", os.O_RDWR | os.O_SYNC)
    try:
        m = mmap.mmap(fd, 0x1000, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE, offset=base)
    finally:
        os.close(fd)
    import numpy as np
    v = int(np.frombuffer(m, np.uint32)[off >> 2])     # one aligned 32-bit read
    m.close()
    return v

def say(s):
    print(s, flush=True)
    time.sleep(0.5)                 # give SSH time to send the line before a possible hang

with open("/sys/class/fpga_manager/fpga0/state") as f:
    say(f"fpga state: {f.read().strip()}")
say(f"AFI_FS = 0x{rd(AFI_FS, 0) & 0xF00:X}  (expect 0xA00; if 0x0, run start_cam.sh first)")

if sys.argv[1:] == ["write"]:
    G, SDI_PHASE, FRAME_COUNT = 0xB0100000, 0x58, 0x64
    say(f"goalie ID      = 0x{rd(G, 0):08X}")
    say(f"FRAME_COUNT    = {rd(G, FRAME_COUNT)}")
    ph = rd(G, SDI_PHASE)
    say(f"SDI_PHASE      = {ph}")
    say(f"writing SDI_PHASE = {ph} (same value) ...")
    wr(G, SDI_PHASE, ph)
    say(f"    write returned; SDI_PHASE now {rd(G, SDI_PHASE)}")
    say("write test passed")
    sys.exit(0)

only = sys.argv[1:] == ["goalie"]
for name, base, off in BLOCKS:
    if only and "goalie" not in name:
        continue
    say(f"reading {name} @ 0x{base + off:08X} ...")
    say(f"    = 0x{rd(base, off):08X}")
say("all reads returned")
