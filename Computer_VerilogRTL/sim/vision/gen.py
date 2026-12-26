"""
gen.py -- realistic test sequences built from the real table photos.

Each scenario -> work/frames_<men>/<name>/frames.bin   (uint8, N x 400 x 640)
                 work/frames_<men>/<name>/truth.json   (per frame: ball center, visible px, crossing at rod)

The ball: radius 7.2 px (measured: ~14.5 px across), anti-aliased, shaded like a
lit sphere, brightness = local illumination x ball/floor ratio (measured per
photo), motion-blurred over the exposure (495 of 520 lines = 95 % of a frame),
hidden under rods / players / wires (occluder map from the photo), faint shadow.
Camera: gaussian noise, small frame-to-frame brightness flicker.
"""
import json, os, sys
import cv2
import numpy as np

W, H = 640, 400
RT = os.path.dirname(os.path.abspath(__file__))
TABLE = os.path.join(RT, 'table')
WORK = os.path.join(RT, 'work')                # generated frames and results (not in git)
# MEN=dark: every man painted dark (v7, slide learning).  MEN=white: the table as it is (v6)
MEN = os.environ.get('MEN', 'dark')
DARK = MEN == 'dark'

# ----------------------------------------------------------------------------- scene
def load_bg(name):
    return cv2.imread(os.path.join(TABLE, f'bg_{name}.png'), 0).astype(np.float32)

BG = {
    'off_lo': load_bg('p1_off'),                       # photo 1 as it is (washed out)
    'on':     load_bg('p4_on'),
}
# photo 1 with its contrast stretched to match photo 2's (ball 243 on floor 111)
BG['off'] = np.clip((BG['off_lo'] - 119.0) * 1.8 + 111.0, 0, 255)
RATIO = {'off_lo': 177 / 119, 'off': 243 / 111, 'on': 234 / 102}   # ball / floor brightness

def _illum(v):
    # lighting estimate: close away dark things narrower than ~17 px (cables, rods,
    # black players), then a wide median to ignore white lines
    c = cv2.morphologyEx(v.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((17, 17), np.uint8))
    return cv2.medianBlur(c, 41).astype(np.float32)
FLOOR = {k: _illum(v) for k, v in BG.items()}
OCC = np.load(os.path.join(TABLE, 'occluders.npy'), allow_pickle=True).item()
FITS = np.load(os.path.join(TABLE, 'rodfits.npy'))
_yy, _xx = np.mgrid[0:400, 0:640].astype(np.float32)
_steel = np.zeros((400, 640), bool)             # every rod hides at least 7 px along its whole length
for _i in range(8):
    _steel |= np.abs(_xx - (FITS[_i][0] * _yy + FITS[_i][1])) <= 3.5
OCC['rod'] = OCC['rod'] | (_steel & (_yy >= 60) & (_yy <= 322))
OCC_ALL = (OCC['rod'] | OCC['players'] | OCC['wires']).astype(np.float32)
YY, XX = np.mgrid[0:H, 0:W].astype(np.float32)

def _player_blobs():
    # compact blobs near each rod (drop long thin bits of field lines)
    n, lab, st, _ = cv2.connectedComponentsWithStats(OCC['players'].astype(np.uint8))
    keep = np.zeros(n, bool)
    for i in range(1, n):
        x, y, w, h, a = st[i]
        keep[i] = a >= 30 and w <= 26 and h <= 34 and h >= 8 and w >= 8 and a >= 0.45 * w * h
    return keep[lab]
PLAYERS = _player_blobs()
_dil = cv2.dilate(PLAYERS.astype(np.uint8), np.ones((5, 5), np.uint8))
NOPLAYERS = {k: cv2.inpaint(np.clip(v, 0, 255).astype(np.uint8), _dil, 5, cv2.INPAINT_TELEA).astype(np.float32)
             for k, v in BG.items()}

def rod_x(i, y):
    a, c = FITS[i]
    return a * y + c

# Playfield (ball CENTER limits) -- from the photos
X_LO, X_HI = 106.0, 578.0
Y_LO, Y_HI = 70.0, 312.0
CROP = (98, 585, 60, 320)
GOALIE = 7                                   # right-most rod
ROD_X = int(round(rod_x(GOALIE, 190)))       # 553

BALL_R = 7.2

# ----------------------------------------------------------------------------- ball path
def path(start, vel, n, stop_at=None, decel=0.0, hits=()):
    """Straight motion with bounces off all four walls. decel: px/frame^2 friction.
    hits: [(frame, (vx, vy)), ...] -- a player hits the ball: new velocity."""
    x, y = start
    vx, vy = vel
    hits = dict((h[0], h[1]) for h in hits)
    pts = []
    for f in range(n):
        if f in hits:
            vx, vy = hits[f]
        pts.append((x, y, vx, vy))
        sp = np.hypot(vx, vy)
        if decel and sp > 0:
            k = max(0.0, sp - decel) / sp
            vx, vy = vx * k, vy * k
        x, y = x + vx, y + vy
        if y < Y_LO: y, vy = 2 * Y_LO - y, -vy
        if y > Y_HI: y, vy = 2 * Y_HI - y, -vy
        if x < X_LO: x, vx = 2 * X_LO - x, -vx
        if x > X_HI: x, vx = 2 * X_HI - x, -vx
    return pts

def crossing(pts, f):
    """True y where the ball (moving +x) next crosses the goalie rod, and in how many frames."""
    for g in range(f, len(pts) - 1):
        (x0, y0, vx, _), (x1, y1, _, _) = pts[g], pts[g + 1]
        if vx <= 0 and g == f:
            return None
        if vx <= 0:
            return None
        if x0 <= ROD_X < x1 and abs(x1 - x0) < 60:
            t = (ROD_X - x0) / (x1 - x0)
            return (y0 + t * (y1 - y0), g - f + t)
    return None

# ----------------------------------------------------------------------------- rendering
SS = 4
def disc_alpha(cx, cy, r):
    """Anti-aliased disc coverage (4x4 supersampling) in a local box."""
    x0, y0 = int(np.floor(cx - r - 2)), int(np.floor(cy - r - 2))
    n = int(2 * r + 5)
    offs = (np.arange(SS) + 0.5) / SS - 0.5
    gx = (np.arange(n)[:, None] + offs[None, :]).ravel() + x0
    gy = gx - x0 + y0
    d2 = (gx[None, :] - cx) ** 2 + (gy[:, None] - cy) ** 2
    cov = (d2 <= r * r).astype(np.float32)
    cov = cov.reshape(n, SS, n, SS).mean(axis=(1, 3))
    rr = np.sqrt(((np.arange(n) + x0)[None, :] - cx) ** 2 + ((np.arange(n) + y0)[:, None] - cy) ** 2)
    shade = np.clip(1.0 - 0.22 * (rr / r) ** 2, 0.7, 1.0)
    return x0, y0, cov, shade

def paste(img, x0, y0, patch, op):
    h, w = patch.shape
    xa, ya, xb, yb = max(0, x0), max(0, y0), min(W, x0 + w), min(H, y0 + h)
    if xa >= xb or ya >= yb:
        return
    p = patch[ya - y0:yb - y0, xa - x0:xb - x0]
    op(img[ya:yb, xa:xb], p, (ya, yb, xa, xb))

def render(bgk, scene_extra, ball_sub, occ):
    """scene_extra: (image, occluder) after events; ball_sub: list of sub-exposure centers."""
    base, occ_e = scene_extra
    floor, ratio = FLOOR[bgk], RATIO[bgk]
    acc = np.zeros((H, W), np.float32)
    vis_px = 0.0
    for (cx, cy) in ball_sub:
        img = base.copy()
        # faint shadow (down-left), measured ~ -12 levels
        sx, sy = cx - 3, cy + 4
        x0, y0, cov, _ = disc_alpha(sx, sy, BALL_R)
        def shadow(dst, p, s):
            dst *= (1.0 - 0.10 * p)
        paste(img, x0, y0, cov, shadow)
        x0, y0, cov, shade = disc_alpha(cx, cy, BALL_R)
        def ball(dst, p, s):
            ya, yb, xa, xb = s
            a = p * (1.0 - occ_e[ya:yb, xa:xb])
            bv = np.minimum(255.0, floor[ya:yb, xa:xb] * ratio * shade[ya - y0:yb - y0, xa - x0:xb - x0])
            dst[:] = dst * (1 - a) + bv * a
        paste(img, x0, y0, cov, ball)
        # visible pixels of the ball (for scoring)
        h, w = cov.shape
        xa, ya, xb, yb = max(0, x0), max(0, y0), min(W, x0 + w), min(H, y0 + h)
        if xa < xb and ya < yb:
            vis_px += float((cov[ya - y0:yb - y0, xa - x0:xb - x0] * (1 - occ_e[ya:yb, xa:xb])).sum())
        acc += img
    return acc / len(ball_sub), vis_px / len(ball_sub)

# ----------------------------------------------------------------------------- events
def scene_events(bgk, f, ev):
    """Returns (image, occluder) for frame f with kicks / wire moves applied."""
    img = BG[bgk].copy()
    occ = OCC_ALL.copy()
    sl = ev.get('slides')
    if sl:
        # every listed rod slides up and down: its players move, the floor stays
        img = NOPLAYERS[bgk].copy()
        occ = (OCC['rod'] | OCC['wires']).astype(np.float32)
        for i in range(8):
            a = sl['amp'][i] if i < len(sl['amp']) else 0.0
            dy = int(round(a * np.sin(2 * np.pi * f / sl['period'][i] + sl['phase'][i]))) if a else 0
            strip = np.abs(XX - rod_x(i, YY)) <= 16
            pm = PLAYERS & strip
            src = BG[bgk]
            if dy:
                pm2 = np.roll(pm, dy, axis=0); src2 = np.roll(src, dy, axis=0)
            else:
                pm2, src2 = pm, src
            img[pm2] = src2[pm2]
            occ[pm2] = 1.0
        rodm = OCC['rod']
        img[rodm] = BG[bgk][rodm]
    for k in ev.get('kicks', []):
        if k['start'] <= f < k['start'] + k['len']:
            # a player's feet swinging out past the rod: a 9 x 10 blob of player colour,
            # sweeping out and back over the kick
            ph = (f - k['start']) / max(1, k['len'] - 1)
            reach = 10 + 12 * np.sin(np.pi * ph)            # 10 .. 22 px from the rod
            yc = k['y']
            xc = rod_x(k['rod'], yc) + k['side'] * reach
            col = 230.0 if k['white'] else 35.0
            m = ((np.abs(XX - xc) <= 4.5) & (np.abs(YY - yc) <= 5)).astype(np.float32)
            m = cv2.GaussianBlur(m, (3, 3), 0.8)
            img = img * (1 - m) + col * m
            occ = np.maximum(occ, (m > 0.5).astype(np.float32))
            # the player itself turns: its pixels near the rod change too
            body = (np.abs(XX - rod_x(k['rod'], YY)) <= 9) & (np.abs(YY - yc) <= 8)
            img[body] = np.clip(img[body] + (40 if k['white'] else -25), 0, 255)
    for wv in ev.get('wire_moves', []):
        if wv['start'] <= f < wv['start'] + wv['len']:
            wmask = OCC['wires']
            img[wmask] = FLOOR[bgk][wmask]
            M = np.float32([[1, 0, wv['dx']], [0, 1, wv['dy']]])
            shifted = cv2.warpAffine(BG[bgk], M, (W, H))
            wm2 = cv2.warpAffine(wmask.astype(np.float32), M, (W, H)) > 0.5
            img[wm2] = shifted[wm2]
    return img, occ

# ----------------------------------------------------------------------------- scenario
def scen_dir(name):
    return os.path.join(WORK, 'frames_' + MEN, name)

def build(name, cfg):
    out = scen_dir(name)
    os.makedirs(out, exist_ok=True)
    rng = np.random.default_rng(cfg.get('seed', 7))
    n_learn = cfg.get('n_learn', 264 if DARK else 72)
    n_run = cfg['n_run']
    sigma = cfg.get('noise', 2.0)
    flick = cfg.get('flicker', 0.01)
    exposure = cfg.get('exposure', 0.95)        # fraction of the frame time
    blur_steps = 8
    ev = cfg.get('events', {})
    if 'pts' in cfg:
        pts, play_hits, play_cross = cfg['pts'], [], []
    elif 'play' in cfg:
        import play
        pts, play_hits, play_cross = play.path_play(cfg, n_run)
    else:
        pts = path(cfg['start'], cfg['vel'], n_run, decel=cfg.get('decel', 0.0), hits=cfg.get('hits', ()))
        pts = [p + (True,) for p in pts]
    ball_from = cfg.get('ball_from', 0)
    frames = np.zeros((n_learn + n_run, H, W), np.uint8)
    truth = []
    for f in range(n_learn + n_run):
        r = f - n_learn
        bgk = cfg['bg']
        if 'switch_bg' in cfg and r >= cfg['switch_bg'][0]:
            bgk = cfg['switch_bg'][1]
        scene = apply_events(bgk, r, ev) if r >= 0 else learn_scene(cfg['bg'], f)
        if r >= ball_from and pts[r][4]:
            x, y, vx, vy, _ = pts[r]
            subs = [(x + vx * exposure * (k / (blur_steps - 1) - 0.5),
                     y + vy * exposure * (k / (blur_steps - 1) - 0.5)) for k in range(blur_steps)]
            img, vis = render(bgk, scene, subs, OCC_ALL)
            if 'play' in cfg:
                cr = play.truth_cross(r, play_hits, play_cross, pts)
            else:
                cr = crossing([q[:4] for q in pts], r)
            truth.append({'f': f, 'x': x, 'y': y, 'vx': vx, 'vy': vy, 'vis': vis,
                          'cross': cr[0] if cr else None, 'cross_in': cr[1] if cr else None})
        else:
            img = scene[0]
            truth.append({'f': f, 'x': None})
        # camera shake: a decaying wobble after each event
        for sh in cfg.get('shakes', []):
            t = r - sh['start']
            if 0 <= t < sh['len']:
                amp = sh['amp'] * np.exp(-t / (sh['len'] / 3.0))
                dx, dy = amp * np.sin(1.7 * t), amp * 0.6 * np.cos(2.3 * t)
                M = np.float32([[1, 0, dx], [0, 1, dy]])
                img = cv2.warpAffine(img, M, (W, H), borderMode=cv2.BORDER_REPLICATE)
        g = 1.0 + flick * rng.standard_normal()
        img = img * g + sigma * rng.standard_normal((H, W))
        frames[f] = np.clip(np.round(img), 0, 255).astype(np.uint8)
    frames.tofile(os.path.join(out, 'frames.bin'))
    json.dump({'n_learn': n_learn, 'n_run': n_run, 'truth': truth, 
               'cfg': {k: v for k, v in cfg.items() if k not in ('pts', 'events')}, 'phase': cfg.get('phase'),
               'hits': [n_learn + h for h in play_hits] if 'play' in cfg else [],
               'rod_x': ROD_X}, open(os.path.join(out, 'truth.json'), 'w'))
    return out

# ----------------------------------------------------------------------------- settings
def mask_strips(pad=13):
    """Vertical mask strips covering each (tilted) rod +/- pad over the playfield."""
    s = []
    for i in range(8):
        xs = [rod_x(i, y) for y in (CROP[2], CROP[3])]
        s.append((int(np.floor(min(xs) - pad)), int(np.ceil(max(xs) + pad))))
    return s

WHITE_RODS = (2, 4, 6, 7)        # rods 3, 5, 7, 8 counted from 1 (from the photos)

def mask_slanted(pad=11, pad_black=None):
    """Slanted masks that follow each rod: (x0 at row 0, x1 at row 0, slope per 256 rows).
    pad_black: narrower half-width for rods with black players (None = same as pad)."""
    out = []
    for i in range(8):
        p = pad if (pad_black is None or i in WHITE_RODS) else pad_black
        a, c = FITS[i]
        slope = int(round(a * 256))
        x0 = int(round(c - p)); x1 = int(round(c + p))
        out.append((x0, x1, slope))
    return out

def regs(settings):
    """settings -> list of (addr, value) register writes (see vision_regs.v)."""
    s = settings
    w = []
    w.append((0x04, (s['crop'][1] << 16) | s['crop'][0]))
    w.append((0x08, (s['crop'][3] << 16) | s['crop'][2]))
    w.append((0x0C, (s['max'] << 16) | s['min']))
    w.append((0x10, s['area']))
    w.append((0x20, (s['beta'] << 8) | s['alpha']))
    w.append((0x24, (s['hit'] << 16) | s['rod']))
    w.append((0x28, (s['walls'][1] << 16) | s['walls'][0]))
    w.append((0x2C, (s['coast'] << 8) | s['win']))
    if 'xwalls' in s:
        w.append((0x30, (s['xwalls'][1] << 16) | s['xwalls'][0]))
    for i in range(8):
        if i < len(s['masks']):
            m = s['masks'][i]
            a, b = m[0], m[1]
            sl = m[2] if len(m) > 2 else 0
            w.append((0x40 + 4 * i, ((0 if s.get('masks_off') else 1) << 31) | (b << 16) | a))
            w.append((0x60 + 4 * i, sl & 0xFF))
        else:
            w.append((0x40 + 4 * i, 0))
            w.append((0x60 + 4 * i, 0))
    ctrl = s['thresh'] | (1 << 9) | (s.get('ctrl_extra', 0)) | (s.get('dark', 0) << 24)
    w.append((0x00, ctrl))
    return w, ctrl

# ----------------------------------------------------------------------------- the players
def apply_events(bgk, f, ev):
    """scene_events, plus the man who has the ball (held.py plays)."""
    if DARK:
        ev = dict(ev)
        ev['kicks'] = [dict(k, white=False) for k in ev.get('kicks', [])]
    img, occ = scene_events(bgk, f, ev)
    m = ev.get('man', {}).get(f)
    if m:
        rx, my, reach = m                       # rod x, man y, how far the foot reaches
        x0, x1 = rx - 7 + min(reach, 0), rx + 7 + max(reach, 0)
        k = ((XX >= x0) & (XX <= x1) & (np.abs(YY - my) <= 6)).astype(np.float32)          # the man, from above
        k = np.maximum(k, ((np.abs(XX - rx) <= 6) & (YY >= my - 16) & (YY <= my - 6)).astype(np.float32))  # collar
        k = cv2.GaussianBlur(k, (3, 3), 0.8)
        img = img * (1 - k) + (40.0 if DARK else 200.0) * k
        occ = np.maximum(occ, (k > 0.5).astype(np.float32))
    return img, occ

_learn = {}
def learn_scene(bgk, f):
    """What the camera sees while the background is learned (no ball)."""
    if not DARK:
        return BG[bgk].copy(), OCC_ALL
    # slide learning: every rod slides by +/- 32 px while the RTL keeps the brightest value
    f = f // 4 * 4                              # the RTL uses every 4th frame
    if (bgk, f) not in _learn:
        _learn.clear()
        _learn[(bgk, f)] = apply_events(bgk, f, {'slides': {
            'amp': [32] * 8, 'period': [90, 107, 131, 97, 113, 149, 101, 121],
            'phase': [0, 1, 2, 3, 4, 5, .5, 1.5]}})
    return _learn[(bgk, f)]

def darken_men():
    white = np.zeros((H, W), bool)
    for i in WHITE_RODS:
        white |= np.abs(XX - rod_x(i, YY)) <= 16
    for k in BG:
        BG[k] = BG[k].copy()
        BG[k][PLAYERS & white] *= 0.2
        BG[k][PLAYERS] = np.minimum(BG[k][PLAYERS], 50)
if DARK:
    darken_men()

if __name__ == '__main__':
    print('rods at mid-height:', [round(rod_x(i, 190), 1) for i in range(8)], 'goalie rod_x', ROD_X)
    print('mask strips (pad 13):', mask_strips())
