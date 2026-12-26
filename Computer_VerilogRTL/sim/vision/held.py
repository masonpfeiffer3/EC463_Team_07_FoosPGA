"""
held.py -- plays where a man has the ball: trap, front pin, dribble, clear.

Every play is 100 frames: a shot comes in, the man stops it, holds it, and plays
it on.  make() returns the ball path, where the man is in every frame, and the
name of the phase for scoring.
"""
import numpy as np
import gen

def add(pts, man, phase, x, y, vx, vy, m, k):
    man[len(pts)] = m
    pts.append((float(x), float(y), float(vx), float(vy), True))
    phase.append(k)

def make(rod, seed, n=400, slot=100):
    rng = np.random.default_rng(seed)
    pts, man, phase = [], {}, []
    y = rng.uniform(120, 260)
    kinds = ['trap', 'pin', 'dribble', 'clear']
    rx = lambda yy: gen.rod_x(rod, yy)
    while len(pts) < n:
        k = kinds[(len(pts) // slot) % 4]
        y = float(np.clip(y, 115, 265))
        # the shot comes in from the left at 6..13 px/frame
        v, vy = rng.uniform(6, 13), rng.uniform(-2, 2)
        ex = rx(y) + {'trap': -9, 'pin': -9, 'dribble': -8, 'clear': -9}[k]
        m = min(18, int((ex - gen.X_LO - 10) / v))
        for j in range(m, 0, -1):
            add(pts, man, phase, ex - v * j, y - vy * j, v, vy, (rx(y), y, 0), 'shot in')
        hold = slot - m - 22
        for j in range(hold):
            if k == 'trap':                                  # stopped against the man
                p, mm = (rx(y) - 9, y), (rx(y), y, -4)
            elif k == 'pin':                                 # foot on top of the ball
                p, mm = (rx(y) - 10, y), (rx(y), y, -10)
            elif k == 'dribble':
                yy = y + 14 * np.sin(2 * np.pi * j / 40)
                p = (rx(yy) - 8, yy)
                mm = (rx(yy), yy - 12 * np.sign(np.cos(2 * np.pi * j / 40)), -6)
            else:
                p, mm = (rx(y) - 9, y), ((rx(y), y, -4) if j < hold - 6 else (rx(y), y, 3))
            q = pts[-1]
            add(pts, man, phase, p[0], p[1], p[0] - q[0] if j else 0, p[1] - q[1] if j else 0, mm, k)
        # and is played back to the left
        v, vy = -rng.uniform(5, 13), rng.uniform(-3, 3)
        x0, y0 = pts[-1][0], pts[-1][1]
        for j in range(1, 23):
            x, yy = x0 + v * j, y0 + vy * j
            if x < gen.X_LO + 8:
                x = 2 * (gen.X_LO + 8) - x
            yy = float(np.clip(yy, gen.Y_LO, gen.Y_HI))
            add(pts, man, phase, x, yy, v, vy, (rx(y0), y0, -10 if j < 6 else 0), 'played out')
        y = pts[-1][1] + rng.uniform(-20, 20)
        while len(pts) % slot:
            pts.append(pts[-1]); man[len(pts) - 1] = man[len(pts) - 2]; phase.append(phase[-1])
        for j in range(1, 6):                                # a short gap with no ball
            pts[-j] = pts[-j][:4] + (False,)
    return pts[:n], man, phase[:n]

def scens(table, slides):
    for rod, name in ((7, 'goalie'), (4, 'fivebar'), (2, 'threebar')):
        for bg in ('off', 'on'):
            p, m, ph = make(rod, rod * 10 + (bg == 'on'))
            table[f'held_{name}_{bg}'] = {'bg': bg, 'n_run': 400, 'seed': rod, 'pts': p, 'phase': ph,
                                          'events': {'slides': slides, 'man': m}}
