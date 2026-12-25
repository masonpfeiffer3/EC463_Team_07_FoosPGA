"""
la_bench.py -- runs a known motion sequence on the KV260 for the logic-analyser
test (no PCB, no motor). Use with the SLOW_TEST=1 bitstream.

    sudo -i; source /etc/profile.d/pynq_venv.sh
    cd /home/ubuntu/goalie
    python3 la_bench.py foospga_slow.bit

Before running: 10 k from SDI (J2.5) to 3.3 V (J2.11), analyser on SCLK /
SDO / STROBE / OUT_EN (see BENCH_TEST.md). Start the capture when told to.
At the end it prints the final POSITION: pass it to
    la_decode.py capture.vcd --expect-net <POSITION>

Uses the same goalie.py as the game loop, with 1 "mm" = 1 drive pulse, so the
numbers below are pulses and pulses/s.
"""

import sys
import time

from pynq import Overlay

import goalie as G

STEP_RATE = 5_000          # pulses/s cruise (SLOW_TEST max is ~12.5 kHz)
ACCEL = 50_000             # pulses/s^2


def move_to(g, target, timeout=5.0, label=""):
    """A target every 20 ms (like camera frames, feeds the watchdog) until settled."""
    t0 = time.time()
    while time.time() - t0 < timeout:
        g.set_target_mm(target)
        st = g.status()
        if st["at_target"] and not st["moving"]:
            break
        time.sleep(0.02)
    pos = round(g.position_mm())
    print(f"  {label:<28} target {target:6d}   POSITION {pos:6d}")
    return pos


def main():
    bit = sys.argv[1] if len(sys.argv) > 1 else "foospga_slow.bit"
    ol = Overlay(bit)                                   # loads the bitstream + clocks
    base = ol.ip_dict["goalie_pcb_axi_0"]["phys_addr"]
    g = G.Goalie(G.DevMem(base), G.GoalieConfig(
        usteps_per_mm=1.0, max_speed_mm_s=STEP_RATE, accel_mm_s2=ACCEL, vmin_mm_s=500,
        travel_mm=100_000, wdog_ms=100.0))

    ok, msg = g.check()
    print(f"goalie at 0x{base:08X}: {msg}")
    if not ok:
        sys.exit("register check failed")
    if not g.slow_build:
        print("WARNING: not a SLOW_TEST bitstream; a 24 MS/s analyser cannot decode 20 MHz SCLK.")
    f0 = g.r.read(G.FRAME_COUNT); time.sleep(0.1); f1 = g.r.read(G.FRAME_COUNT)
    print(f"frames/s: {(f1 - f0) * 10:,}  (SLOW_TEST expects ~58,000)")
    print("inputs:", g.inputs())
    if not g.inputs()["estop_ok"]:
        sys.exit("E-stop bit reads 0: is the 10 k pull-up from SDI (J2.5) to 3.3 V fitted?")

    input("\nStart the logic-analyser capture now (>= 8 s), then press Enter... ")
    time.sleep(0.5)

    print(g.enable())                 # EN bit -> 1; DO1 reads 'ready' via the pull-up
    print(g.home_here(0))             # POSITION := 0, HOMED
    time.sleep(0.2)
    print("\nSequence:")
    move_to(g, 1000, label="1) out to +1000")
    move_to(g, -500, label="2) back to -500")
    # 3) head for +2000, and after 0.4 s (around +1000, at cruise) switch to +200,
    #    which is now BEHIND: decelerate, reverse at zero speed, come back.
    t0 = time.time()
    while time.time() - t0 < 0.4:
        g.set_target_mm(2000); time.sleep(0.02)
    print(f"  3) retarget mid-move at POSITION {round(g.position_mm())}")
    move_to(g, 200, label="   ...to +200")
    final = move_to(g, 0, label="4) home to 0")
    # No pause here: the watchdog is armed, and a loop that goes quiet for longer
    # than wdog_ms is exactly what it exists to catch. disable() turns it off first.
    g.disable()                       # EN bit -> 0
    print(f"\nDone. Stop the capture, then on the PC:\n"
          f"  python3 la_decode.py capture.vcd --expect-net {final}")
    print("faults:", g.faults() or "none")


if __name__ == "__main__":
    main()
