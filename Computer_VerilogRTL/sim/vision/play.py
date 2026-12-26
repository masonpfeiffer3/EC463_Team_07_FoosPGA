"""
play.py -- game-like ball motion for the tracker tests.

Unlike gen.path (straight lines, hits at fixed frames), here the ball is hit by
the PLAYERS: velocity changes happen where the ball reaches a rod, i.e. under
the rod masks, the way it happens on the real table.

  black rods (0, 1, 3, 5) shoot toward +x (the right goal, our goalie = rod 7)
  white rods (2, 4, 6, 7) shoot toward -x

Actions when the ball reaches a rod (chosen at random):
  pass   new medium-speed velocity
  shoot  fast, aimed at the opponent's goal (sometimes banked off a side wall)
  pin    the ball is stopped in front of the foot (half under the mask) for a
         while, maybe pulled sideways, then shot hard (the 3-bar pin shot)
  block  bounce back off the player (defence / goalie)
  miss   ball passes through

Goals: if the ball reaches an end wall inside the goal mouth it is gone, and
is served again from the side wall at mid-field some frames later.

Returns per-frame (x, y, vx, vy, present), the frames where a player changed
the velocity, and every crossing of the goalie rod line moving +x.
"""
import numpy as np
import gen

GOAL_Y0, GOAL_Y1 = 156.0, 226.0      # goal mouth (ball centre limits), ~20 cm of 68
MID_X = 0.5 * (gen.X_LO + gen.X_HI)
BLACK = (0, 1, 3, 5)
GOALIE = 7


def rod_line(i, y):
    return gen.rod_x(i, y)


def path_play(cfg, n):
    rng = np.random.default_rng(cfg.get('seed', 21))
    p = dict(pass_p=0.25, shoot_p=0.30, pin_p=0.20, block_p=0.15, decel=0.02,
             shot_v=(10.0, 22.0), pass_v=(4.0, 10.0), pin_len=(10, 40), gone_len=(25, 50),
             goalie_block=0.5, pin_rods=(3, 5), bank_p=0.3, white_scale=1.0, touch_p=0.55)
    p.update(cfg.get('play', {}))
    x, y = cfg.get('start', (MID_X, 120.0))
    vx, vy = cfg.get('vel', (6.0, 2.0))
    present, gone_left, pin_left, pin_dir, pin_rod = True, 0, 0, 1, None
    pull = 0.0
    pts, hits, crosses = [], [], []

    def shot_vel(sign, speed, x0, y0):
        # aim at a point in the opponent's goal mouth (or a bank off a side wall)
        gx = gen.X_HI if sign > 0 else gen.X_LO
        gy = rng.uniform(GOAL_Y0 - 30, GOAL_Y1 + 30)
        if rng.random() < p['bank_p']:
            # banked: aim at the mirror image of the target in the near side wall
            gy = 2 * gen.Y_LO - gy if rng.random() < 0.5 else 2 * gen.Y_HI - gy
        d = np.array([gx - x0, gy - y0])
        d /= np.linalg.norm(d)
        return speed * d[0], speed * d[1]

    for f in range(n):
        pts.append((x, y, vx, vy, present))
        if not present:
            gone_left -= 1
            if gone_left <= 0:
                # serve from the side wall at mid-field
                present = True
                x, y = MID_X + rng.uniform(-15, 15), gen.Y_LO + 2
                vx, vy = rng.uniform(-2.5, 2.5), rng.uniform(2.5, 5.0)
            continue
        if pin_left > 0:
            pin_left -= 1
            # small wobble, and sometimes a sideways pull just before the shot
            if pin_left < 6 and pull:
                y = float(np.clip(y + pull, gen.Y_LO + 5, gen.Y_HI - 5))
            x = rod_line(pin_rod, y) + pin_dir * 9.0 + rng.uniform(-0.3, 0.3)
            vx, vy = 0.0, (pull if (pin_left < 6 and pull) else 0.0)
            if pin_left == 0:
                vx, vy = shot_vel(pin_dir, rng.uniform(*p['shot_v']), x, y)
                hits.append(f + 1)
            continue
        # a slow ball next to a rod is always played; a dead ball elsewhere is re-served
        sp = np.hypot(vx, vy)
        if sp < 1.0:
            near = [i for i in range(8) if abs(x - rod_line(i, y)) < 16]
            if near:
                i = near[0]
                team_sign = 1 if i in BLACK else -1
                hits.append(f + 1)
                if i in p['pin_rods'] and rng.random() < 0.5:
                    pin_left = int(rng.integers(*p['pin_len']))
                    pin_dir, pin_rod = team_sign, i
                    pull = float(rng.choice([0.0, 5.0, -5.0]))
                    x, vx, vy = rod_line(i, y) + team_sign * 9.0, 0.0, 0.0
                    continue
                vx, vy = shot_vel(team_sign, rng.uniform(*p['shot_v']), x, y)
                x = rod_line(i, y) + (6.0 if vx > 0 else -6.0)
                continue
            if sp < 0.2:
                present = False
                gone_left = int(rng.integers(*p['gone_len']))
                continue
        # friction
        if sp > 0:
            k = max(0.0, sp - p['decel']) / sp
            vx, vy = vx * k, vy * k
        nx, ny = x + vx, y + vy
        # first rod crossed on this step (in the order the ball meets them)
        best = None
        for i in range(8):
            a0 = x - rod_line(i, y)
            a1 = nx - rod_line(i, ny)
            if a0 == 0 or (a0 < 0) != (a1 < 0):
                t = a0 / (a0 - a1) if a0 != a1 else 0.0
                if best is None or t < best[1]:
                    best = (i, t)
        hit_now = False
        if best is not None:
            i, t = best
            cx, cy = x + t * vx, y + t * vy
            if i == GOALIE and vx > 0:
                crosses.append((f + t, cy))
            team_sign = 1 if i in BLACK else -1
            r = rng.random()
            act = None
            if i == GOALIE:
                act = 'block' if r < p['goalie_block'] else None
            else:
                # does the player touch it at all? (white rods scaled for the shooting drills)
                touch = p['touch_p'] * (1.0 if i in BLACK else p['white_scale'])
                if rng.random() < touch:
                    r = rng.random() * sum([p['pass_p'], p['shoot_p'], p['pin_p'], p['block_p']])
                    c = np.cumsum([p['pass_p'], p['shoot_p'], p['pin_p'], p['block_p']])
                    act = ('pass' if r < c[0] else 'shoot' if r < c[1] else
                           'pin' if r < c[2] else 'block')
                if act == 'pin' and i not in p['pin_rods']:
                    act = 'shoot'
            if act is not None:
                hit_now = True
                hits.append(f + 1)
                if act == 'pin':
                    pin_left = int(rng.integers(*p['pin_len']))
                    pin_dir, pin_rod = team_sign, i
                    pull = float(rng.choice([0.0, 0.0, 5.0, -5.0]))
                    x = rod_line(i, cy) + team_sign * 9.0
                    y, vx, vy = cy, 0.0, 0.0
                    continue
                if act == 'block':
                    vx2 = -vx * rng.uniform(0.4, 0.8)
                    vy2 = rng.uniform(-4, 4)
                elif act == 'pass':
                    s = rng.uniform(*p['pass_v'])
                    ang = rng.uniform(-1.1, 1.1)
                    vx2, vy2 = team_sign * s * np.cos(ang), s * np.sin(ang)
                else:
                    vx2, vy2 = shot_vel(team_sign, rng.uniform(*p['shot_v']), cx, cy)
                side = 1 if vx2 > 0 else -1
                # the ball leaves the foot from just in front of the rod
                x0 = rod_line(i, cy) + side * 6.0
                nx, ny = x0 + vx2 * (1 - t), cy + vy2 * (1 - t)
                vx, vy = vx2, vy2
        # walls
        if ny < gen.Y_LO: ny, vy = 2 * gen.Y_LO - ny, -vy
        if ny > gen.Y_HI: ny, vy = 2 * gen.Y_HI - ny, -vy
        for wall, sgn in ((gen.X_HI, 1), (gen.X_LO, -1)):
            if (nx - wall) * sgn > 0:
                if GOAL_Y0 <= ny <= GOAL_Y1:
                    present = False
                    gone_left = int(rng.integers(*p['gone_len']))
                else:
                    nx, vx = 2 * wall - nx, -vx * 0.8
        x, y = nx, ny
    return pts, sorted(set(hits)), crosses


def truth_cross(f, hits, crosses, pts):
    """The next crossing of the goalie rod (moving +x) that no player touch comes
    before -- i.e. one the tracker could predict at frame f. (y, frames ahead) or None."""
    if not pts[f][4]:
        return None
    nh = [h for h in hits if h > f]
    nxt_hit = nh[0] if nh else 1e9
    for (tc, yc) in crosses:
        if tc >= f:
            # a goalie block happens at the crossing itself: still counts
            if tc < nxt_hit or (nxt_hit - 1 <= tc < nxt_hit):
                # ball must be present all the way
                if all(pts[g][4] for g in range(f, min(len(pts), int(tc) + 1))):
                    return (yc, tc - f)
            return None
    return None
