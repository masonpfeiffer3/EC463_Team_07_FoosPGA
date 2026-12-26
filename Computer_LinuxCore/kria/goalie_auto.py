"""
goalie_auto.py -- run the goalie from the FPGA strategy (foos_goalie_axi)

The loop camera -> tracker -> strategy -> motor runs entirely in the FPGA.
This program only sets it up, keeps the ARM heartbeat alive, and shows what
it does. Needs the cam_track bitstream with foos_goalie_axi (ID 0x60A11E03),
loaded the usual way (xmutil loadapp cam_track), and root.

    sudo python3 goalie_auto.py cal  --usteps-per-mm K            # once: camera <-> motor
    sudo python3 goalie_auto.py run  --usteps-per-mm K --held     # strategy runs, goalie parked
    sudo python3 goalie_auto.py run  --usteps-per-mm K            # play
    sudo python3 goalie_auto.py status

While `run` is going, type a letter + Enter:
    a  arm (play)      h  hold (park at the goal centre, strategy still shown)
    c  clear faults    q  stop: back to MANUAL, servo off
Ctrl+C = q. If this program dies, the FPGA disarms by itself within
ARM_TIMEOUT (0.5 s) and parks the goalie; if the camera stops, the watchdog
stops the axis.

Coordinates
    The strategy works in camera pixels (y down the picture, x16 inside).
    The motor works in mm from the goal centre (goalie.py, homed so that
    0 mm = centre man at the goal centre). `cal` measures how the two line up
    and saves goalie_auto.json:
        mm = (y_px - centre_px) * mm_per_px        (mm_per_px negative if +mm is up)
    which becomes CAL_A / CAL_B / CAL_C in the FPGA.
"""
import argparse
import json
import os
import sys
import threading
import time

import goalie as G

# strategy registers (foos_goalie_axi.v)
STRAT_CTRL, GOAL, ROD, STRAT_OPT = 0x68, 0x6C, 0x70, 0x74
CAL_A, CAL_B, CAL_C, ARM_TIMEOUT, HEARTBEAT = 0x78, 0x7C, 0x80, 0x84, 0x88
STRAT_STATUS, STRAT_PULSES, POS_PX, VIS_FRAMES, TRK_IN = 0x8C, 0x90, 0x94, 0x98, 0x9C
S_AUTO, S_ARM, S_PRED, S_SHADOW = 1, 2, 4, 8
MODES = ["HOLD", "CENTER", "LOST", "SHADOW", "INTERCEPT", "?", "?", "?"]

HERE = os.path.dirname(os.path.abspath(__file__))
CFG_FILE = os.path.join(HERE, "goalie_auto.json")
DEFAULTS = {
    "goal_y": 191, "goal_x": 585, "rod_x": 555,   # px (measure goal_y on a snapshot!)
    "clamp_mm": 86.0,                             # 208 mm goal / 2 - 17.5 mm ball radius
    "mm_per_px": -2.688,                          # across the table: 3.72 px/cm; sign: see cal
    "centre_px": 191.0,                           # where the centre man is at 0 mm
    "lost_frames": 30, "max_step": 0,
}


def load_cfg():
    c = dict(DEFAULTS)
    if os.path.exists(CFG_FILE):
        c.update(json.load(open(CFG_FILE)))
    return c


def cal_regs(c, k):
    """CAL_A/B/C from the saved line-up and K pulses/mm (see foos_goalie_axi.v).
       pulses = K * mm = K * mm_per_px * (y - centre_px)
       FPGA:   pulses = CAL_B + CAL_A * (y16 - goal_y*16) / 65536"""
    a = k * c["mm_per_px"] / 16.0                        # pulses per (px x 16)
    cal_a = int(round(a * 65536))
    cal_b = int(round(k * c["mm_per_px"] * (c["goal_y"] - c["centre_px"])))
    cal_c = int(round(65536 / a)) if a else 0             # (px x16) per pulse
    return cal_a, cal_b, cal_c


def make_goalie(a, travel_mm):
    cfg = G.GoalieConfig(
        usteps_per_mm=a.usteps_per_mm, max_speed_mm_s=a.max_speed_mm_s, accel_mm_s2=a.accel_mm_s2,
        travel_mm=travel_mm, wdog_ms=a.wdog_ms, home_mm=a.home_mm, limits=a.limits,
        dir_invert=a.dir_invert, do1_invert=a.do1_invert, ignore_ready=a.ignore_ready)
    g = G.Goalie(G.DevMem(a.base), cfg)
    ok, msg = g.check()
    print("check:", msg)
    if not ok:
        sys.exit(1)
    if not g.has_strategy:
        sys.exit("this bitstream has goalie_pcb_axi without the strategy (ID ...02): "
                 "use goalie_bringup.py, or load the cam_track build with foos_goalie_axi")
    return g


def bring_up(g, a):
    """Servo on + homing. On any failure (or Ctrl+C) the axis is stopped and the servo
    switched off before exiting, so nothing keeps running in the FPGA."""
    try:
        _bring_up(g, a)
    except BaseException as e:
        try:
            g.disable()
        finally:
            if isinstance(e, KeyboardInterrupt):
                sys.exit("\nstopped during bring-up: servo off")
            sys.exit(f"{e}\nservo off.")


def _bring_up(g, a):
    if a.home == "here":
        input("Servo is off: slide the CENTRE man to the goal centre by hand, then Enter... ")
    print(g.enable())
    if a.home == "switch":
        print("seeking the home switch...")
        print(g.home())
    elif a.home == "span":
        print("homing: home switch -> far limit switch -> middle (creeping, ~30 s)...")
        print(g.home_span(center_offset_mm=a.center_offset_mm))
    else:
        print(g.home_here(0.0))


def write_strategy(g, c, a, ctrl):
    r = g.r
    cal_a, cal_b, cal_c = cal_regs(c, a.usteps_per_mm)
    clamp_px = int(round(c["clamp_mm"] / abs(c["mm_per_px"])))
    r.write(GOAL, (c["goal_x"] << 16) | c["goal_y"])
    r.write(ROD, (clamp_px << 16) | c["rod_x"])
    r.write(STRAT_OPT, (c["max_step"] << 16) | c["lost_frames"])
    r.write(CAL_A, G._u32(cal_a)); r.write(CAL_B, G._u32(cal_b)); r.write(CAL_C, G._u32(cal_c))
    r.write(ARM_TIMEOUT, 50_000_000)
    # The FPGA's watchdog counter has been running since the last kick (end of
    # homing), with the timeout at 0 it can't trip. Kick it right before setting
    # the timeout, or a slow bring-up (span homing ~1 s back to the middle)
    # latches F_WDOG the instant the timeout is written. Camera frames in AUTO
    # (every ~5 ms) keep kicking it from here on.
    r.write(G.WDOG_KICK, 1)
    r.write(STRAT_CTRL, ctrl)
    r.write(G.WDOG_TIMEOUT, G._u32(round(a.wdog_ms * 1e-3 * G.F_CLK)))
    print(f"strategy: goal y {c['goal_y']} px, goal x {c['goal_x']}, rod x {c['rod_x']}, "
          f"clamp +/-{clamp_px} px ({c['clamp_mm']} mm); CAL_A {cal_a} CAL_B {cal_b} CAL_C {cal_c}")


def status_line(g):
    r = g.r
    s = r.read(STRAT_STATUS)
    t16, mode, armed, auto = s & 0x3FFF, (s >> 16) & 7, (s >> 19) & 1, (s >> 20) & 1
    pos16 = r.read(POS_PX) & 0x3FFF
    ti = r.read(TRK_IN)
    st = g.status()
    faults = [f for f in G.FAULTS if st[f]]
    return (f"{MODES[mode]:<9} {'ARMED' if armed else 'held '} {'AUTO' if auto else 'MAN '}  "
            f"target y {t16 / 16:6.1f} px   goalie y {pos16 / 16:6.1f} px   "
            f"ball y {(ti & 0x3FFF) / 16:6.1f} state {(ti >> 14) & 3} k {(ti >> 17) & 15:2d}   "
            f"{'FAULTS ' + ' '.join(faults) if faults else ''}")


def cmd_run(a):
    c = load_cfg()
    if c.get("usteps_per_mm") != a.usteps_per_mm:      # lets the HUD show mm (goalie_panel.py)
        c["usteps_per_mm"] = a.usteps_per_mm
        json.dump(c, open(CFG_FILE, "w"), indent=1)
    g = make_goalie(a, travel_mm=c["clamp_mm"] + 5.0)
    bring_up(g, a)
    base_ctrl = S_AUTO | S_PRED | S_SHADOW
    write_strategy(g, c, a, base_ctrl | (0 if a.held else S_ARM))
    print("running: a = arm, h = hold, c = clear faults, q = quit")
    state = {"arm": not a.held, "quit": False, "cmd": None}

    def keys():
        for line in sys.stdin:
            state["cmd"] = line.strip()[:1].lower()
            if state["cmd"] == "q":
                break
    threading.Thread(target=keys, daemon=True).start()
    f0, t0, last = g.r.read(VIS_FRAMES), time.monotonic(), 0.0
    try:
        while True:
            cmd, state["cmd"] = state["cmd"], None
            if cmd == "q":
                break
            if cmd == "a":
                state["arm"] = True
            elif cmd == "h":
                state["arm"] = False
            elif cmd == "c":
                g.clear_faults()
            g.r.write(STRAT_CTRL, base_ctrl | (S_ARM if state["arm"] else 0))   # = heartbeat
            now = time.monotonic()
            if now - last >= 0.5:
                f1 = g.r.read(VIS_FRAMES)
                fps = (f1 - f0) / (now - t0)
                f0, t0, last = f1, now, now
                print(f"{fps:5.0f} fps  " + status_line(g), flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        print()
    finally:
        g.r.write(STRAT_CTRL, S_PRED | S_SHADOW)            # MANUAL, disarmed
        g.disable()
        print("stopped: MANUAL, servo off. faults:", g.faults() or "none")


def cmd_cal(a):
    """Two known motor positions -> where the camera sees the centre man."""
    c = load_cfg()
    g = make_goalie(a, travel_mm=c["clamp_mm"] + 5.0)
    bring_up(g, a)
    g.r.write(STRAT_CTRL, S_PRED | S_SHADOW)                # MANUAL
    pts = []
    for mm in (-a.cal_mm, a.cal_mm):
        t0 = time.monotonic()
        while time.monotonic() - t0 < 2.0:                   # feed the watchdog while it moves
            g.set_target_mm(mm)
            time.sleep(0.02)
        print(f"centre man at {mm:+.0f} mm. Read its y in camera px (vision.py snap + an image "
              f"viewer, or the HUD) and type it:")
        while True:
            try:
                g.set_target_mm(mm)
                y = float(input("  y px = "))
                break
            except ValueError:
                print("  a number, please")
        pts.append((mm, y))
    g.disable()
    (m1, y1), (m2, y2) = pts
    mm_per_px = (m2 - m1) / (y2 - y1)
    centre = y1 - m1 / mm_per_px
    c.update(mm_per_px=mm_per_px, centre_px=centre)
    json.dump(c, open(CFG_FILE, "w"), indent=1)
    print(f"mm per px {mm_per_px:+.3f} ({abs(10 / mm_per_px):.2f} px/cm; expect ~3.72), "
          f"centre man at 0 mm = y {centre:.1f} px. Saved {CFG_FILE}.")
    print(f"goal centre is set to y = {c['goal_y']} px: edit goal_y in the file if your "
          f"snapshot says otherwise.")


def cmd_status(a):
    r = G.DevMem(a.base)
    g = G.Goalie(r, G.GoalieConfig(1.0, 1.0, 1.0))
    ok, msg = g.check()
    print("check:", msg)
    if ok and g.has_strategy:
        print(status_line(g))
        print("tracker frames received:", r.read(VIS_FRAMES))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("cmd", choices=["run", "cal", "status"])
    ap.add_argument("--base", type=lambda s: int(s, 0), default=0xB0100000)
    ap.add_argument("--usteps-per-mm", type=float, default=None, help="from goalie_bringup.py cal")
    ap.add_argument("--max-speed-mm-s", type=float, default=500.0, help="start low, raise in steps")
    ap.add_argument("--accel-mm-s2", type=float, default=5000.0, help="start low, raise in steps")
    ap.add_argument("--wdog-ms", type=float, default=50.0, help="~10 camera frames")
    ap.add_argument("--home", choices=["here", "switch", "span"], default="here",
                    help="here: you centre it by hand; switch: home switch = --home-mm; "
                         "span: home switch, then limit switch, then the middle (needs --limits)")
    ap.add_argument("--center-offset-mm", type=float, default=0.0,
                    help="span homing: goal centre is this far from the switch middle "
                         "(+ = toward the limit switch)")
    ap.add_argument("--home-mm", type=float, default=None)
    ap.add_argument("--limits", action="store_true")
    ap.add_argument("--dir-invert", action="store_true")
    ap.add_argument("--do1-invert", action="store_true")
    ap.add_argument("--ignore-ready", action="store_true")
    ap.add_argument("--held", action="store_true", help="start parked (strategy shown, not played)")
    ap.add_argument("--cal-mm", type=float, default=40.0, help="cal: move to -/+ this")
    a = ap.parse_args()
    if a.home == "span" and not a.limits:
        ap.error("--home span needs --limits (the far switch is what stops the creep)")
    if a.cmd != "status" and a.usteps_per_mm is None:
        ap.error("--usteps-per-mm is required (measure it with goalie_bringup.py jog -> cal)")
    {"run": cmd_run, "cal": cmd_cal, "status": cmd_status}[a.cmd](a)


if __name__ == "__main__":
    main()
