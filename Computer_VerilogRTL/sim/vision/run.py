#!/usr/bin/env python3
"""
run.py -- run the real vision Verilog on video of the table and score it.

  python3 run.py                         the 10 standard plays, v7 settings
  python3 run.py held_goalie_on          just this one (--list shows all names)
  MEN=white python3 run.py --rtl v6      today's white men, masks on

The first run builds the Verilator program and the frames (into work/).
Needs python3 with numpy and opencv, and verilator 5.
"""
import argparse, json, os, subprocess, sys
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import gen, held

RT = os.path.dirname(os.path.abspath(__file__))
RTL = os.path.normpath(os.path.join(RT, '..', '..', 'rtl', 'vision'))
FULL_AREA = np.pi * gen.BALL_R ** 2          # a whole ball is ~163 px
MM_PER_PX = 2.455

# ----------------------------------------------------------------------------- scenarios
def kicks_many(n_run, seed=3, white_only=False):
    """Players on several rods kicking now and then (feet out past the masks)."""
    rng = np.random.default_rng(seed)
    ks = []
    for start in range(10, n_run - 20, 9):
        rod = int(rng.integers(0, 8))
        ks.append({'rod': rod, 'y': float(rng.uniform(90, 300)), 'side': int(rng.choice([-1, 1])),
                   'white': bool(white_only or rng.random() < 0.5), 'start': start, 'len': int(rng.integers(6, 14))})
    return ks

SCEN = {
    # speed sweep, LED off
    'slow_off':    {'bg': 'off', 'n_run': 220, 'start': (140, 110), 'vel': (2.5, 1.2)},
    'medium_off':  {'bg': 'off', 'n_run': 220, 'start': (130, 120), 'vel': (7.0, 3.1)},
    'fast_off':    {'bg': 'off', 'n_run': 200, 'start': (130, 140), 'vel': (11.5, 4.5)},
    'vfast_off':   {'bg': 'off', 'n_run': 160, 'start': (130, 100), 'vel': (24.0, 9.0)},
    # LED on
    'medium_on':   {'bg': 'on', 'n_run': 220, 'start': (130, 120), 'vel': (7.0, 3.1)},
    'fast_on':     {'bg': 'on', 'n_run': 200, 'start': (130, 140), 'vel': (14.0, 5.5)},
    'wall_on':     {'bg': 'on', 'n_run': 220, 'start': (120, 74), 'vel': (4.0, 0.25)},   # along the top wall
    'wall_off':    {'bg': 'off', 'n_run': 220, 'start': (120, 74), 'vel': (4.0, 0.25)},
    # washed-out (low contrast) version of the LED-off scene
    'medium_lo':   {'bg': 'off_lo', 'n_run': 220, 'start': (130, 120), 'vel': (7.0, 3.1)},
    # ball rolls, slows down and stops, sits still
    'stop_off':    {'bg': 'off', 'n_run': 240, 'start': (150, 200), 'vel': (6.0, -2.0), 'decel': 0.06},
    # moving players
    'kicks_off':   {'bg': 'off', 'n_run': 240, 'start': (130, 120), 'vel': (7.0, 3.1),
                    'events': {'kicks': kicks_many(240)}},
    'kicks_on':    {'bg': 'on', 'n_run': 240, 'start': (130, 120), 'vel': (7.0, 3.1),
                    'events': {'kicks': kicks_many(240, seed=5)}},
    # wires shift when rods move
    'wires_off':   {'bg': 'off', 'n_run': 220, 'start': (130, 120), 'vel': (7.0, 3.1),
                    'events': {'wire_moves': [{'start': s, 'len': 12, 'dx': 2, 'dy': -2} for s in range(20, 200, 40)]}},
    # camera mount wobble after hits
    'shake_off':   {'bg': 'off', 'n_run': 220, 'start': (130, 120), 'vel': (7.0, 3.1),
                    'shakes': [{'start': s, 'len': 15, 'amp': 1.5} for s in (40, 110, 170)]},
    # LEDs switched on after the background was learned with them off
    'light_change':{'bg': 'off', 'n_run': 200, 'start': (130, 120), 'vel': (7.0, 3.1), 'switch_bg': (60, 'on')},
    # a real game: ALL rods sliding up and down, the ball hit back and forth
    'game2_off':   {'bg': 'off', 'n_run': 300, 'start': (300, 150), 'vel': (8.0, 3.0),
                    'hits': [(40, (-12.0, 4.0)), (95, (18.0, -6.0)), (150, (-6.0, -7.0)), (210, (22.0, 5.0)), (250, (-9.0, 2.0))],
                    'events': {'slides': {'amp': [14, 10, 12, 9, 13, 11, 8, 15], 'period': [37, 53, 41, 61, 47, 59, 43, 31],
                                          'phase': [0, 1, 2, 3, 4, 5, 0.5, 1.5]},
                               'kicks': kicks_many(300, seed=11)}},
    'game2_on':    {'bg': 'on', 'n_run': 300, 'start': (300, 150), 'vel': (8.0, 3.0),
                    'hits': [(40, (-12.0, 4.0)), (95, (18.0, -6.0)), (150, (-6.0, -7.0)), (210, (22.0, 5.0)), (250, (-9.0, 2.0))],
                    'events': {'slides': {'amp': [14, 10, 12, 9, 13, 11, 8, 15], 'period': [37, 53, 41, 61, 47, 59, 43, 31],
                                          'phase': [0, 1, 2, 3, 4, 5, 0.5, 1.5]},
                               'kicks': kicks_many(300, seed=12)}},
    # same fast shot with a short exposure (1/3 of the frame instead of 95 %)
    'fast_off_shortexp':  {'bg': 'off', 'n_run': 200, 'start': (130, 140), 'vel': (14.0, 5.5), 'exposure': 0.33},
    'vfast_off_shortexp': {'bg': 'off', 'n_run': 160, 'start': (130, 100), 'vel': (24.0, 9.0), 'exposure': 0.33},
    # ball appears late (dropped in), noise higher (more gain)
    'drop_noisy':  {'bg': 'off', 'n_run': 200, 'start': (330, 240), 'vel': (-6.0, -4.0), 'ball_from': 40, 'noise': 4.0},
}

# ---- game-like play (play.py): players hit the ball AT THE RODS (under the masks),
#      pin-and-shoot from the 3-bar, goalie / defence blocks, goals and re-serves.
#      These are the tracker tests: lots of shots at the right goalie (rod 8).
SLIDES = {'amp': [10, 8, 9, 7, 10, 8, 6, 12], 'period': [37, 53, 41, 61, 47, 59, 43, 31],
          'phase': [0, 1, 2, 3, 4, 5, 0.5, 1.5]}
DRILL = {'white_scale': 0.3, 'pin_p': 0.6, 'shoot_p': 0.35, 'pass_p': 0.05, 'block_p': 0.0,
         'touch_p': 0.9, 'gone_len': (15, 30), 'shot_v': (6.0, 13.0)}
SLOW = dict(DRILL, shot_v=(5.0, 10.0))
for _name, _bg, _seed, _pl in [('drill_off_a', 'off', 41, DRILL), ('drill_on_a', 'on', 43, DRILL),
                               ('drill_off_b', 'off', 47, DRILL), ('drill_on_b', 'on', 42, DRILL),
                               ('slowshot_off', 'off', 44, SLOW), ('slowshot_on', 'on', 45, SLOW)]:
    SCEN[_name] = {'bg': _bg, 'n_run': 400, 'start': (380, 150), 'vel': (4.0, 1.0), 'seed': _seed,
                   'play': _pl, 'events': {'slides': SLIDES, 'kicks': kicks_many(400, seed=_seed)}}
for _name, _bg in [('rally_off', 'off'), ('rally_on', 'on')]:
    SCEN[_name] = {'bg': _bg, 'n_run': 400, 'start': (342, 120), 'vel': (6.0, 2.0), 'seed': 22,
                   'play': {'shot_v': (6.0, 13.0)}, 'events': {'slides': SLIDES, 'kicks': kicks_many(400, seed=9)}}
held.scens(SCEN, SLIDES)          # plays where a man stops, holds and plays the ball
PLAYS = ['drill_off_a', 'drill_on_a', 'drill_off_b', 'drill_on_b', 'slowshot_off', 'slowshot_on',
         'rally_off', 'rally_on']

# ----------------------------------------------------------------------------- settings
# CTRL bits: 10 brighter-only, 11 auto re-learn, 14 slide learning, 15 partly hidden ball
COMMON = {'thresh': 25, 'area': 160, 'max': 600, 'crop': list(gen.CROP),
          'walls': [int(gen.Y_LO), int(gen.Y_HI)], 'xwalls': [int(gen.X_LO), int(gen.X_HI)],
          'rod': gen.ROD_X, 'alpha': 128, 'beta': 32, 'hit': 12, 'win': 24, 'coast': 15,
          'masks': gen.mask_slanted(11)}
SETTINGS = {
    'v6': dict(COMMON, min=100, ctrl_extra=1 << 10 | 1 << 11),
    'v7': dict(COMMON, min=40, masks_off=1, ctrl_extra=1 << 10 | 1 << 11 | 1 << 14 | 1 << 15),
}

# ----------------------------------------------------------------------------- run + score
def build_rtl():
    exe = os.path.join(gen.WORK, 'obj', 'harness')
    os.makedirs(gen.WORK, exist_ok=True)
    src = [os.path.join(RTL, f) for f in ('vision_tracker.v', 'vision_regs.v', 'ball_detect.v',
                                          'ball_track.v', 'ball_held.v', 'track_log.v')]
    # SLIDE_FRAMES=256: learn for 256 frames instead of 2048, to keep the runs short
    r = subprocess.run(['verilator', '--cc', '--exe', '--build', '-O3', '--x-assign', 'fast',
                        '--x-initial', 'fast', '-Wno-fatal', '-Wno-lint', '-Wno-style',
                        '--top-module', 'vision_tracker', '-GSLIDE_FRAMES=256',
                        '-Mdir', os.path.dirname(exe), *src, os.path.join(RT, 'harness.cpp'),
                        '-o', 'harness'], capture_output=True, text=True)
    if r.returncode:
        sys.exit(r.stderr[-3000:])
    return exe

def simulate(exe, sname, scen):
    """Returns (truth, one row per frame from the RTL's registers)."""
    d = gen.scen_dir(scen)
    if not os.path.exists(os.path.join(d, 'truth.json')) or not os.path.exists(os.path.join(d, 'frames.bin')):
        gen.build(scen, SCEN[scen])
    tr = json.load(open(os.path.join(d, 'truth.json')))
    w, ctrl = gen.regs(SETTINGS[sname])
    rdir = os.path.join(gen.WORK, 'results', f'{sname}_{gen.MEN}')
    os.makedirs(rdir, exist_ok=True)
    rf, out = (os.path.join(rdir, scen + e) for e in ('.regs', '.csv'))
    with open(rf, 'w') as f:
        for a, v in w:
            f.write(f'-1 {a:x} {v:x}\n')
        f.write(f'-1 0 {ctrl | (1 << 16):x}\n')          # bit 16: learn the background
    subprocess.run([exe, os.path.join(d, 'frames.bin'), str(tr['n_learn'] + tr['n_run']), rf, out],
                   check=True, capture_output=True)
    return tr, np.genfromtxt(out, delimiter=',', names=True)

def score(tr, rows):
    """found = the detector's answer is within 6 px of the real ball."""
    m = dict(n=0, found=0, n30=0, found30=0, track=0, wrong=0, longest=0)
    err, gap = [], 0
    for r in rows[tr['n_learn']:]:
        t = tr['truth'][int(r['frame'])]
        has = t.get('x') is not None
        e = np.hypot(r['mx'] - t['x'], r['my'] - t['y']) if has and r['found'] else 999
        ok = e <= 6
        m['wrong'] += bool(r['found']) and not ok
        if not has:
            gap = 0
            continue
        seen = t['vis'] >= 0.3 * FULL_AREA
        m['n'] += 1; m['found'] += ok
        m['n30'] += seen; m['found30'] += ok and seen
        m['track'] += bool(r['state'] in (1, 2) and np.hypot(r['tx'] - t['x'], r['ty'] - t['y']) <= 6)
        if ok: err.append(e * MM_PER_PX)
        gap = 0 if ok else gap + 1
        m['longest'] = max(m['longest'], gap)
    m['err'] = err
    return m

def show(name, m):
    p = lambda a, b: 100.0 * a / max(1, b)
    e = np.percentile(m['err'] or [0], [50, 95])
    print(f"{name:18s} found {p(m['found'], m['n']):5.1f}%   when 30% shows {p(m['found30'], m['n30']):5.1f}%   "
          f"tracked {p(m['track'], m['n']):5.1f}%   wrong {m['wrong']:3d}   "
          f"error {e[0]:4.1f} / {e[1]:4.1f} mm   longest gap {m['longest']:3d}", flush=True)

def one(a):
    return a[2], score(*simulate(*a))

STANDARD = PLAYS + ['game2_off', 'game2_on']

if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('scenario', nargs='*', default=[])
    ap.add_argument('--rtl', choices=list(SETTINGS), default='v7', help='register settings to use')
    ap.add_argument('--list', action='store_true')
    ap.add_argument('-j', type=int, default=os.cpu_count())
    a = ap.parse_args()
    if a.list:
        sys.exit('\n'.join(SCEN))
    exe = build_rtl()
    tot = None
    with ProcessPoolExecutor(a.j) as ex:
        for sc, m in ex.map(one, [(exe, a.rtl, s) for s in (a.scenario or STANDARD)]):
            show(sc, m)
            if tot is None: tot = m
            else: tot = {k: max(tot[k], m[k]) if k == 'longest' else tot[k] + m[k] for k in m}
    show('ALL', tot)
