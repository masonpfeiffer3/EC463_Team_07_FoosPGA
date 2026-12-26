"""
goalie_bringup.py -- step-by-step bring-up of the real PCB + drive + motor,
before running the full camera loop. Run as root on the KV260:

    sudo -i; source /etc/profile.d/pynq_venv.sh; cd /home/ubuntu/goalie

    python3 goalie_bringup.py load foospga.bit   # 1. bitstream + clocks (once per boot)
    python3 goalie_bringup.py link               # 2. serial link to the PCB, SDI phase, inputs
    python3 goalie_bringup.py inputs             # 3. watch E-stop / switches / DO1 live (10 s)
    python3 goalie_bringup.py jog --usteps-per-mm 1    # 4. first motion, in raw pulses
    python3 goalie_bringup.py jog --usteps-per-mm 40   # 5. ...then in mm once calibrated
    python3 goalie_bringup.py jog --usteps-per-mm 40 --travel-mm 120   # 5b. creep -> --home-mm
    python3 goalie_bringup.py jog --usteps-per-mm 40 --home-mm -95 --limits   # h, limit test

Every command takes --base (default 0xB0100000). jog also takes the motion
options of the game loop (--max-speed-mm-s, --accel-mm-s2, --travel-mm,
--dir-invert, --do1-invert, --ignore-ready, --limits).

jog commands (type, then Enter):
    10 / -10      move relative, in mm (pulses with --usteps-per-mm 1)
    g 40          go to absolute 40
    z             go to 0 (the point where jog started = goal center if you put it there)
    cal 4000      move +4000 PULSES, then type the distance you measured -> pulses per mm
    creep         step 0.5 toward the HOME end until the home switch reads pressed;
                  the position there is your --home-mm (run without --limits)
    h             home-switch search (needs --home-mm): FPGA seeks the switch at
                  --home-speed-mm-s, then position := --home-mm
    p             print position + status        i   print inputs
    c             clear faults                   q   stop, servo off, quit
While jog runs, a background thread re-sends the target every 20 ms (the FPGA
watchdog stops the axis 100 ms after the last one, exactly as in the game).
"""

import argparse
import sys
import threading
import time

import goalie as G


def regs_for(args):
    return G.DevMem(args.base)


def cmd_load(args):
    from pynq import Overlay                    # only this command needs PYNQ
    ol = Overlay(args.bit)
    names = [k for k in ol.ip_dict if k.startswith(("goalie_pcb_axi", "goalie_direct_axi"))]
    if not names:
        sys.exit(f"no goalie block in {args.bit}: {list(ol.ip_dict)}")
    ip = ol.ip_dict[names[0]]
    print(f"loaded {args.bit}: {names[0]} at 0x{ip['phys_addr']:08X}"
          + ("" if ip["phys_addr"] == 0xB0100000 else "   <- pass --goalie-base / --base with this"))
    print("PL clocks:", {k: v for k, v in getattr(ol, "clock_dict", {}).items()} or "(from .hwh)")
    g = G.Goalie(G.DevMem(ip["phys_addr"]), G.GoalieConfig(1.0, 1.0, 1.0))
    print(g.check()[1])


def cmd_link(args):
    g = G.Goalie(regs_for(args), G.GoalieConfig(1.0, 1.0, 1.0))
    ok, msg = g.check()
    print("check:", msg)
    if not ok:
        sys.exit(1)
    f0 = g.r.read(G.FRAME_COUNT); time.sleep(0.1); f1 = g.r.read(G.FRAME_COUNT)
    fps = (f1 - f0) % 2**32 * 10
    if g.direct_build:
        print(f"input samples/s: {fps:,}  (direct build: 100,000)")
    else:
        print(f"frames/s: {fps:,}  (normal build ~560,000; SLOW_TEST ~58,000)")
    if g.slow_build:
        print("WARNING: this is the SLOW_TEST bench bitstream. Load the normal one for the motor.")
    if not g.direct_build:
        print(f"SDI phase now: {g.r.read(G.SDI_PHASE)}")
        try:
            g.sweep_sdi_phase(verbose=args.verbose)
        except RuntimeError as e:
            sys.exit(f"SDI sweep: {e}")
    st = g.status()
    print("inputs_valid", st["inputs_valid"], " loopback_ok", st["loopback_ok"],
          " estop_ok", st["estop_ok"], " motor_power", st["motor_power"], " out_en", st["out_en"])
    print("inputs:", g.inputs())
    if not g.direct_build:
        print("NOTE: the SDI phase resets to 9 when the bitstream is reloaded; re-run 'link' after 'load'.")


def cmd_inputs(args):
    g = G.Goalie(regs_for(args), G.GoalieConfig(1.0, 1.0, 1.0))
    ok, msg = g.check()
    if not ok:
        sys.exit(msg)
    print("press E-stop / switches now. Ctrl+C to stop early.")
    last, t0 = None, time.monotonic()
    try:
        while time.monotonic() - t0 < args.seconds:
            v = g.inputs()
            if v != last:
                print(f"{time.monotonic() - t0:6.2f} s  {v}")
                last = v
            time.sleep(0.02)
    except KeyboardInterrupt:
        pass


class Feeder:
    """Re-sends the current target every 20 ms so the watchdog stays fed."""
    def __init__(self, g):
        self.g, self.target, self.run = g, 0.0, True
        self.lock = threading.Lock()
        self.err = None
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self.run:
            with self.lock:
                try:
                    self.g.set_target_mm(self.target)
                except Exception as e:
                    self.err = e
            time.sleep(0.02)

    def call(self, fn, *a):
        with self.lock:                           # one thread on the registers at a time
            return fn(*a)


def show(g, f):
    st = f.call(g.status)
    pos = f.call(g.position_mm)
    flags = ", ".join(k for k in ("enabled", "homed", "moving", "at_target", "drive_ready",
                                  "estop_ok", "home_sw", "lim_sw") if st[k])
    faults = [k for k in G.FAULTS if st[k]]
    print(f"  target {f.target:+9.2f}   position {pos:+9.2f}   [{flags}]"
          + (f"   FAULTS {faults}" if faults else ""))


def wait_settle(g, f, timeout=10.0, quiet=False):
    time.sleep(0.05)
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        st = f.call(g.status)
        if (st["at_target"] and not st["moving"]) or any(st[k] for k in G.FAULTS):
            break
        time.sleep(0.02)
    if not quiet:
        show(g, f)


def cmd_jog(args):
    cfg = G.GoalieConfig(args.usteps_per_mm, args.max_speed_mm_s, args.accel_mm_s2,
                         travel_mm=args.travel_mm, vmin_mm_s=args.vmin_mm_s,
                         limits=args.limits, dir_invert=args.dir_invert,
                         do1_invert=args.do1_invert, ignore_ready=args.ignore_ready,
                         home_mm=args.home_mm, home_speed_mm_s=args.home_speed_mm_s)
    g = G.Goalie(regs_for(args), cfg)
    ok, msg = g.check()
    print("check:", msg)
    if not ok:
        sys.exit(1)
    if g.slow_build:
        sys.exit("SLOW_TEST bitstream loaded: load the normal build before moving the motor.")
    print(f"units: 1 = {1 / abs(args.usteps_per_mm):g} mm-equivalent; speed {args.max_speed_mm_s}, "
          f"accel {args.accel_mm_s2}, soft limits +/-{args.travel_mm}")
    input("Figure where you want 0 (goal centre), hand clear of the rod, E-stop in reach. Enter... ")
    try:
        print(g.enable())
    except RuntimeError as e:
        sys.exit(str(e))
    print(g.home_here(0.0))
    f = Feeder(g)
    show(g, f)
    try:
        while True:
            try:
                line = input("jog> ").strip().split()
            except EOFError:
                break
            if not line:
                continue
            c = line[0].lower()
            try:
                if c == "q":
                    break
                elif c == "p":
                    show(g, f)
                elif c == "i":
                    print(" ", f.call(g.inputs))
                elif c == "c":
                    f.call(g.clear_faults)
                    show(g, f)
                elif c == "z":
                    f.target = 0.0
                    wait_settle(g, f)
                elif c == "g":
                    f.target = float(line[1])
                    wait_settle(g, f)
                elif c == "h":
                    if args.home_mm is None:
                        print("  h needs --home-mm (figure y on the switch; measure it with creep)")
                        continue
                    with f.lock:                  # feeder paused: homing turns the watchdog off
                        print(" ", g.home())
                        # soft limits may sit inside the switch: next target is clamped
                        f.target = max(-args.travel_mm, min(args.travel_mm, args.home_mm))
                    show(g, f)
                elif c == "creep":
                    step = -0.5 if args.usteps_per_mm > 0 else 0.5    # toward fewer pulses
                    step = step if abs(args.usteps_per_mm) != 1.0 else step * 20
                    for _ in range(2000):
                        if f.call(g.status)["home_sw"]:
                            break
                        before = f.call(g.position_mm)
                        f.target += step
                        wait_settle(g, f, quiet=True)
                        st = f.call(g.status)
                        if any(st[k] for k in G.FAULTS):
                            break
                        if abs(f.call(g.position_mm) - before) < abs(step) / 4:
                            f.target -= step          # clamped: back to where it really is
                            print("  stopped at the soft limit: restart jog with a larger "
                                  "--travel-mm (beyond the switch, short of the end stop)")
                            break
                    show(g, f)
                    if f.call(g.status)["home_sw"]:
                        print(f"  on the home switch at {f.call(g.position_mm):+.1f} "
                              f"-> --home-mm {f.call(g.position_mm):.1f}")
                    else:
                        print("  switch never read pressed: wiring, or it is at the other end "
                              "(the home switch must be at the end that FEWER pulses moves toward)")
                elif c == "cal":
                    n = float(line[1]) if len(line) > 1 else 4000.0
                    start = f.call(g.position_mm)
                    f.target = start + n / args.usteps_per_mm
                    wait_settle(g, f)
                    mm = float(input(f"  moved {n:g} pulses: measured distance in mm? "))
                    k = n / mm
                    print(f"  -> --usteps-per-mm {k:.3f}   (negative if +pulses moved toward -y)")
                else:
                    f.target = f.target + float(line[0])
                    wait_settle(g, f)
            except (ValueError, IndexError) as e:
                print("  ?", e)
            if f.err:
                print("  feeder:", f.err)
                f.err = None
    except KeyboardInterrupt:
        print()
    finally:
        f.run = False
        time.sleep(0.05)
        g.disable()
        print("servo off. faults:", g.faults() or "none")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--base", type=lambda s: int(s, 0), default=0xB0100000)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("load"); p.add_argument("bit")
    p = sub.add_parser("link"); p.add_argument("-v", "--verbose", action="store_true")
    p = sub.add_parser("inputs"); p.add_argument("--seconds", type=float, default=10.0)
    p = sub.add_parser("jog")
    p.add_argument("--usteps-per-mm", type=float, default=1.0,
                   help="1 = work in raw drive pulses (for calibrating)")
    p.add_argument("--max-speed-mm-s", type=float, default=None)
    p.add_argument("--accel-mm-s2", type=float, default=None)
    p.add_argument("--vmin-mm-s", type=float, default=None)
    p.add_argument("--travel-mm", type=float, default=None,
                   help="soft limits +/- this from the start point")
    p.add_argument("--home-mm", type=float, default=None,
                   help="figure y (mm) when the carriage is on the home switch, for 'h'")
    p.add_argument("--home-speed-mm-s", type=float, default=None)
    for flag in ("--limits", "--dir-invert", "--do1-invert", "--ignore-ready"):
        p.add_argument(flag, action="store_true")
    args = ap.parse_args()
    # pulse-mode defaults are gentle: 2 kHz cruise, 20 kHz/s ramp, +/-20000 pulses
    if args.cmd == "jog":
        raw = abs(args.usteps_per_mm) == 1.0
        args.max_speed_mm_s = args.max_speed_mm_s or (2000.0 if raw else 100.0)
        args.accel_mm_s2 = args.accel_mm_s2 or (20000.0 if raw else 1000.0)
        args.vmin_mm_s = args.vmin_mm_s or (200.0 if raw else 5.0)
        args.travel_mm = args.travel_mm or (20000.0 if raw else 60.0)
        args.home_speed_mm_s = args.home_speed_mm_s or (1000.0 if raw else 10.0)
    {"load": cmd_load, "link": cmd_link, "inputs": cmd_inputs, "jog": cmd_jog}[args.cmd](args)


if __name__ == "__main__":
    main()
