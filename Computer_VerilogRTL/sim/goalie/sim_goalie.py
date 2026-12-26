"""
sim_goalie.py -- closed-loop goalie simulation on the vision test kit's games

    python3 sim_goalie.py ../vision/work/results/v7_dark ../vision/work/frames_dark [--sweep]

(run sim/vision/run.py first; the two folders are the tracker results and the truth)

For each game scenario: the REAL vision RTL's per-frame tracker output (the
test kit's Verilator run) goes through goalie_model.Strategy (the bit-exact
model of goalie_strategy.v) and a motor model (trapezoid: max speed, max
acceleration, plus a fixed delay for the servo). Every shot at the goalie rod
is scored against the ground truth: was the centre man within `reach` of the
ball's real crossing point at the real crossing time?

Timing model
  frame f is exposed at t = f*T (T = 1/210 s); the tracker's result for it is
  ready at the end of readout, ~ (f+1)*T. The new target reaches the motor
  `delay` later (servo + step generator). The FPGA's ramp re-plans every 10 us,
  so the motor is modelled as a continuous trapezoid chasing the latest target.

Units: px across the table (2.69 mm/px), frames, seconds.
"""
import argparse
import glob
import json
import math
import os

import numpy as np

import goalie_model as GM

T = 1.0 / 210.0                 # camera frame period, s
MM_PER_PX = 10.0 / 3.72         # across the table: 3.72 px/cm


def load_frames(csv):
    rows = np.genfromtxt(csv, delimiter=",", names=True)
    out = []
    for r in rows:
        out.append(dict(
            f=int(r["frame"]), state=int(r["state"]),
            x16=int(round(r["tx"] * 16)), y16=int(round(r["ty"] * 16)),
            pv=int(r["pred_ok"]), py16=int(round(r["pred_y"] * 16)),
            k=int(r["k"]), learning=int(r["learning"])))
    return out


def shots_from_truth(tr):
    """Unique crossings of the goalie rod: (t_cross_frames, y_cross)."""
    seen = {}
    for t in tr["truth"]:
        if t.get("cross") is None or t.get("x") is None:
            continue
        if not (1 <= t["cross_in"] <= 60):
            continue
        key = (round(t["cross"], 2), round(t["f"] + t["cross_in"], 2))
        seen.setdefault(key, t["f"])
    return [(fc, yc, f0) for (yc, fc), f0 in seen.items()]


class Motor:
    """Trapezoid chasing a moving target, like goalie_profile.v (reverse only at 0 speed)."""
    def __init__(self, pos, vmax, acc):
        self.pos, self.vel, self.vmax, self.acc = float(pos), 0.0, vmax, acc

    def run(self, target, dt):
        err = target - self.pos
        v, a = self.vel, self.acc
        stop = v * v / (2 * a)
        if v != 0 and (err * v <= 0 or abs(err) <= stop):      # wrong way, or must brake now
            dv = -math.copysign(min(abs(v), a * dt), v)
        else:
            want = math.copysign(self.vmax, err) if abs(err) > 1e-6 else 0.0
            dv = max(-a * dt, min(a * dt, want - v))
        nv = v + dv
        step = 0.5 * (v + nv) * dt
        if v == 0 and abs(step) >= abs(err):                    # tiny move: arrive
            self.pos, self.vel = target, 0.0
            return
        self.pos += step
        self.vel = nv
        if abs(target - self.pos) < 0.02 and abs(self.vel) < a * dt:
            self.pos, self.vel = target, 0.0


def simulate(frames, tr, params, vmax_mm_s, acc_mm_s2, delay_s=0.003, reach_px=10.0,
             goal_half_px=38.0, armed=True, sub=20):
    strat = GM.Strategy(params)
    vmax = vmax_mm_s / MM_PER_PX
    acc = acc_mm_s2 / MM_PER_PX
    motor = Motor(params.goal_y, vmax, acc)
    # targets in time order: (time they reach the motor, target px)
    events = []
    log = []
    for fr in frames:
        if fr["learning"]:
            continue
        tgt16, mode = strat.step(armed, fr["state"], fr["x16"], fr["y16"], fr["pv"], fr["py16"], fr["k"])
        events.append(((fr["f"] + 1) * T + delay_s, tgt16 / 16.0))
        log.append((fr["f"], mode, tgt16 / 16.0))
    # run the motor through time, sample at every shot's crossing time
    shots = sorted(shots_from_truth(tr))
    t0 = events[0][0] - T
    t_end = events[-1][0] + 0.2
    pos_at = {}
    sample_times = sorted(set(fc * T for fc, _, _ in shots))
    si = 0
    ei = 0
    target = float(params.goal_y)
    t = t0
    dt = T / sub
    trace = []
    while t < t_end:
        while ei < len(events) and events[ei][0] <= t:
            target = events[ei][1]
            ei += 1
        while si < len(sample_times) and sample_times[si] <= t:
            pos_at[sample_times[si]] = motor.pos
            si += 1
        motor.run(target, dt)
        t += dt
        trace.append((t, motor.pos, target))
    res = []
    for fc, yc, f0 in shots:
        on_target = abs(yc - params.goal_y) <= goal_half_px
        pos = pos_at.get(fc * T)
        blocked = pos is not None and abs(pos - yc) <= reach_px
        res.append(dict(t_frames=fc, y=yc, on_target=on_target, pos=pos, blocked=blocked,
                        lead=fc - f0))
    return res, log, trace


def summarise(all_res):
    on = [r for r in all_res if r["on_target"]]
    saved = sum(r["blocked"] for r in on)
    return len(on), saved, (100.0 * saved / len(on) if on else float("nan"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("res_dir")
    ap.add_argument("scen_dir")
    ap.add_argument("--sweep", action="store_true")
    ap.add_argument("--json", default=None)
    a = ap.parse_args()
    data = []
    for csv in sorted(glob.glob(os.path.join(a.res_dir, "*.csv"))):
        name = os.path.basename(csv)[:-4]
        tp = os.path.join(a.scen_dir, name, "truth.json")
        if not os.path.exists(tp):
            continue
        tr = json.load(open(tp))
        if not tr["cfg"].get("play") is not None:
            continue
        data.append((name, load_frames(csv), tr))
    print(f"{len(data)} game scenarios: {', '.join(d[0] for d in data)}")

    strategies = {
        "centre only":       dict(use_pred=False, use_shadow=False),
        "shadow only":       dict(use_pred=False),
        "intercept, no shadow": dict(use_shadow=False),
        "shadow + intercept": dict(),
    }
    speeds = [500, 1000, 1500, 2000, 3000] if a.sweep else [1500]
    accs = [5000, 10000, 20000, 40000, 80000] if a.sweep else [20000]
    table = {}
    for sname, kw in strategies.items():
        for v in speeds:
            for ac in accs:
                allr = []
                for name, frames, tr in data:
                    r, _, _ = simulate(frames, tr, GM.Params(**kw), v, ac)
                    allr += r
                n, s, pct = summarise(allr)
                table[(sname, v, ac)] = (n, s, pct)
    for sname in strategies:
        print(f"\n== {sname}: % of on-target shots blocked (rows: max speed mm/s, cols: accel m/s^2)")
        print("        " + "".join(f"{ac / 1000:>7.0f}" for ac in accs))
        for v in speeds:
            print(f"{v:>6}  " + "".join(f"{table[(sname, v, ac)][2]:7.1f}" for ac in accs))
    n = table[(list(strategies)[0], speeds[0], accs[0])][0]
    print(f"\n({n} on-target shots in total)")
    if a.json:
        json.dump({f"{k[0]}|{k[1]}|{k[2]}": v for k, v in table.items()}, open(a.json, "w"), indent=1)


if __name__ == "__main__":
    main()
