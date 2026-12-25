"""analyse.py -- extra questions for the goalie simulation (see RESULTS.md)."""
import glob, json, os, sys
import numpy as np
import goalie_model as GM
import sim_goalie as S

R = sys.argv[1]; D = sys.argv[2]
data = []
for csv in sorted(glob.glob(os.path.join(R, "*.csv"))):
    n = os.path.basename(csv)[:-4]
    tr = json.load(open(os.path.join(D, n, "truth.json")))
    data.append((n, S.load_frames(csv), tr))

def rate(kw=None, v=1500, a=40000, delay=0.003, reach=10.0, wfn=None):
    old = GM.k_weight
    if wfn: GM.k_weight = wfn
    allr = []
    for n, fr, tr in data:
        r, _, _ = S.simulate(fr, tr, GM.Params(**(kw or {})), v, a, delay_s=delay, reach_px=reach)
        allr += r
    GM.k_weight = old
    on = [r for r in allr if r["on_target"]]
    return 100.0 * sum(r["blocked"] for r in on) / len(on), on

base, on = rate()
leads = np.array([r["lead"] for r in on])
print(f"on-target shots: {len(on)}; frames from first sighting on the way to the crossing:"
      f" median {np.median(leads):.1f} ({np.median(leads)*4.76:.0f} ms), 10% {np.percentile(leads,10):.1f}, 90% {np.percentile(leads,90):.1f}")
print(f"baseline (shadow+intercept, 1.5 m/s, 40 m/s^2, 3 ms delay, reach 10 px): {base:.1f}%")
print(f"ideal motor (instant, 3 ms delay):            {rate(v=1e6, a=1e9)[0]:.1f}%   <- limit set by the tracker")
print(f"ideal motor, no delay:                         {rate(v=1e6, a=1e9, delay=0)[0]:.1f}%")
for d in (0.0, 0.006, 0.010):
    print(f"servo delay {d*1000:.0f} ms (1.5 m/s, 40 m/s^2):          {rate(delay=d)[0]:.1f}%")
for reach in (7.0, 13.0):
    print(f"reach {reach:.0f} px ({reach*2.69:.0f} mm):                     {rate(reach=reach)[0]:.1f}%")
aggr = lambda k: 0 if k <= 1 else min(2 * (k - 1), 4)
full = lambda k: 0 if k <= 1 else 4
print(f"weights k=2:1/2 3:1 (aggressive):              {rate(wfn=aggr)[0]:.1f}%")
print(f"weights k>=2: all the way (no blending):       {rate(wfn=full)[0]:.1f}%")
for a in (20000, 80000):
    print(f"accel {a/1000:.0f} m/s^2: default weights {rate(a=a)[0]:.1f}%  aggressive {rate(a=a, wfn=aggr)[0]:.1f}%  full {rate(a=a, wfn=full)[0]:.1f}%")
print(f"lost_frames 10:                                {rate(kw=dict(lost_frames=10))[0]:.1f}%")
print(f"max_step 64 (4 px/frame):                      {rate(kw=dict(max_step=64))[0]:.1f}%")
