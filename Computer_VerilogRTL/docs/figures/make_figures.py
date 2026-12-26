#!/usr/bin/env python3
"""
make_figures.py -- draws every figure used in the README files.

  python3 make_figures.py            all of them
  python3 make_figures.py move       only the ones with this in the name

Needs numpy, matplotlib and opencv.  The SVG files keep their text as text, so
they can also be edited by hand (Inkscape, PowerPoint, draw.io).  The numbers
are in data/; sim/waves/run.sh and make_play_data.py make them from the Verilog.
"""
import logging, os, sys
import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyArrowPatch, Rectangle
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, 'data')
plt.rcParams.update({'font.family': ['Arial', 'Liberation Sans'], 'font.size': 10, 'svg.fonttype': 'none',
                     'axes.spines.top': False, 'axes.spines.right': False, 'axes.linewidth': 0.8,
                     'axes.titlesize': 10, 'axes.titleweight': 'bold', 'axes.titlelocation': 'left',
                     'legend.frameon': False, 'figure.facecolor': 'white', 'savefig.facecolor': 'white',
                     'svg.hashsalt': 'foospga'})
logging.getLogger('matplotlib.font_manager').setLevel(logging.ERROR)      # no Arial: use Liberation Sans
BLACK, DARK, MID, LIGHT, PALE = '#000000', '#404040', '#808080', '#b8b8b8', '#ececec'

def load(name):
    return np.genfromtxt(os.path.join(DATA, name), delimiter=',', names=True)

def save(fig, name):
    fig.savefig(os.path.join(HERE, name), bbox_inches='tight', dpi=170,
                metadata={'Date': None} if name.endswith('.svg') else None)
    plt.close(fig)
    print(name)

def canvas(w, h, scale=0.092):
    fig = plt.figure(figsize=(w * scale, h * scale))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, w); ax.set_ylim(0, h); ax.axis('off')
    return fig, ax

def box(ax, x, y, w, h, title, sub='', fill='white', style='-', size=10):
    ax.add_patch(Rectangle((x, y), w, h, fc=fill, ec=BLACK, lw=1, ls=style))
    n = sub.count('\n') + 1 if sub else 0
    ax.text(x + w / 2, y + h / 2 + 1.25 * n, title, ha='center', va='center', weight='bold', size=size)
    if sub:
        ax.text(x + w / 2, y + h / 2 - 1.4, sub, ha='center', va='center', size=8.5, color=DARK, linespacing=1.25)

def arrow(ax, a, b, label='', dx=0, dy=1.2, ha='center', style='-|>', ls='-', color=BLACK):
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle=style, mutation_scale=10, lw=1, color=color, ls=ls,
                                 shrinkA=0, shrinkB=0))
    if label:
        ax.text((a[0] + b[0]) / 2 + dx, (a[1] + b[1]) / 2 + dy, label, ha=ha, va='center', size=8.5, color=DARK,
                linespacing=1.2)

# ------------------------------------------------------------------ the whole system
def datapath():
    fig, ax = canvas(112, 50)
    ax.add_patch(Rectangle((20.5, 13), 69.5, 35, fc=PALE, ec=MID, lw=1))
    ax.text(21.5, 46, 'KV260 FPGA', weight='bold', va='center')
    y1, y2, h = 32, 17, 10
    box(ax, 1, y1, 12, h, 'Camera', 'OV9281\n210 frames/s')
    box(ax, 23, y1, 13, h, 'Capture', 'pixels, one\nper clock', style='--')
    box(ax, 45, y1, 15, h, 'Detect', 'ball_detect\nwhere is the ball')
    box(ax, 70, y1, 16, h, 'Track', 'ball_track\nspeed, prediction')
    box(ax, 70, y2, 16, h, 'Strategy', 'goalie_strategy\nwhere to stand')
    box(ax, 45, y2, 15, h, 'Motion', 'goalie_axis_core\nspeed ramp, pulses')
    box(ax, 23, y2, 13, h, 'PCB link', 'pcb_chain_io\n32 bits each way')
    box(ax, 1, y2, 12, h, 'Breakout\nPCB', '')
    box(ax, 1, 1, 12, 8, 'Servo drive', 'and motor')
    box(ax, 94, 24.5, 16, 10, 'Linux', 'settings, arming,\ndisplay text')
    m = h / 2
    arrow(ax, (13, y1 + m), (23, y1 + m), 'MIPI', dx=-1.3)
    arrow(ax, (36, y1 + m), (45, y1 + m), '8-bit grey\npixels', dy=2.2)
    arrow(ax, (60, y1 + m + 1.6), (70, y1 + m + 1.6), 'x, y')
    arrow(ax, (70, y1 + m - 1.6), (60, y1 + m - 1.6), 'window', dy=-1.3)
    arrow(ax, (78, y1), (78, y2 + h), 'x, y, state, prediction\n(once per frame)', dx=-0.8, dy=0, ha='right')
    arrow(ax, (70, y2 + m), (60, y2 + m), 'target\npulses', dy=2.2)
    arrow(ax, (45, y2 + m), (36, y2 + m), 'step\ndirection\nenable', dy=2.8)
    arrow(ax, (23, y2 + m + 1.6), (13, y2 + m + 1.6), 'serial', dx=-1.3)
    arrow(ax, (13, y2 + m - 1.6), (23, y2 + m - 1.6), 'switches', dx=-1.3, dy=-1.3)
    arrow(ax, (7, y2), (7, 9), 'step, direction, enable', dx=1, dy=-2.2, ha='left')
    arrow(ax, (94, 31.5), (90, 31.5), '', style='<|-|>')
    ax.text(92, 36.3, 'AXI', ha='center', size=8.5, color=DARK)
    ax.text(94, 21.5, 'Dashed: not in this repo yet\n(it is in EC551_Project).', size=8.5, color=DARK, va='top',
            linespacing=1.3)
    save(fig, 'datapath.svg')

def frame_time():
    fig, ax = plt.subplots(figsize=(8.6, 2.0))
    ax.barh(1, 4.74, left=0, height=.5, color=LIGHT, ec=BLACK, lw=.8)
    ax.barh(1, 4.74, left=4.74, height=.5, color=LIGHT, ec=BLACK, lw=.8)
    ax.barh(0, 5.0, left=4.7407, height=.5, color=DARK, ec=BLACK, lw=.8)
    ax.text(2.37, 1, 'frame 1 arrives (4.7 ms)', ha='center', va='center')
    ax.text(7.11, 1, 'frame 2 arrives', ha='center', va='center')
    ax.text(7.24, 0, 'motor follows the target from frame 1', ha='center', va='center', color='white')
    ax.annotate('detect, track, decide:\n0.7 µs in total', (4.74, 0.0), (1.6, -0.05), va='center', ha='center',
                arrowprops=dict(arrowstyle='-|>', lw=1))
    ax.set_yticks([]); ax.spines['left'].set_visible(False)
    ax.set_xlim(0, 9.8); ax.set_ylim(-.5, 1.5); ax.set_xlabel('time (ms)')
    save(fig, 'frame_time.svg')

# ------------------------------------------------------------------ detection
def detect_steps():
    cam = cv2.imread(os.path.join(DATA, 'camera_frame.png'), 0)
    bg = cv2.imread(os.path.join(DATA, 'background.png'), 0)
    ch = (cam.astype(int) - bg > 25).astype(np.uint8)
    ch[:60] = 0; ch[320:] = 0
    keep = (cv2.boxFilter(ch, -1, (3, 3), normalize=False, borderType=cv2.BORDER_CONSTANT) >= 5) & (ch > 0)
    x0, x1, y0, y1 = 430, 530, 82, 182
    yy, xx = np.nonzero(keep[y0:y1, x0:x1])               # the RTL averages every pixel in its window
    c = np.array([x0 + xx.mean(), y0 + yy.mean()])
    lift = lambda im: np.clip(im[y0:y1, x0:x1] * 1.6, 0, 255)
    fig, axs = plt.subplots(1, 4, figsize=(9.6, 2.9))
    pics = [(lift(cam), '1. Camera picture'), (lift(bg), '2. Learned background'),
            (255 - 255 * ch[y0:y1, x0:x1], '3. Brighter by more than 25'),
            (255 - 255 * keep[y0:y1, x0:x1].astype(int), '4. Speckle removed, center')]
    for ax, (im, t) in zip(axs, pics):
        ax.imshow(im, cmap='gray', vmin=0, vmax=255, extent=(x0, x1, y1, y0), interpolation='nearest')
        ax.set_title(t, weight='normal'); ax.set_xticks([]); ax.set_yticks([])
        for s in ax.spines.values(): s.set_visible(True)
    axs[3].plot(*(c + .5), '+', ms=22, mew=1.6, color=MID)
    axs[3].text(x1 - 3, y1 - 5, f'x {c[0]:.1f}, y {c[1]:.1f}', ha='right')
    fig.tight_layout(w_pad=0.8)
    save(fig, 'detect_steps.png')

def detect_results():
    fig, ax = plt.subplots(figsize=(6.4, 1.9))
    names = ['v6, masks on\n(on the board)', 'v6, masks off', 'v7, masks off\n(simulated)']
    v = [40, 38, 88]
    ax.barh(names[::-1], v[::-1], color=[BLACK, LIGHT, LIGHT], ec=BLACK, lw=.8, height=.6)
    for i, a in enumerate(v[::-1]):
        ax.text(a + 1.5, i, f'{a}%', va='center')
    ax.set_xlim(0, 100); ax.set_xlabel('ball found, % of 95 real camera frames checked by eye'); ax.tick_params(left=False)
    save(fig, 'detect_results.svg')

# ------------------------------------------------------------------ tracking
def track_path():
    p = load('play.csv')
    a, b, f0 = 183, 214, 190
    s = p[a:b + 1]
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(9.4, 3.5), gridspec_kw={'width_ratios': [1.1, 1]})
    ax.plot(s['ball_x'], s['ball_y'], '-', color=LIGHT, lw=6, solid_capstyle='round', label='real ball')
    ok = s['found'] == 1
    ax.plot(s['x'][ok], s['y'][ok], 'o', ms=3.5, color=BLACK, label='tracker, ball seen')
    ax.plot(s['x'][~ok], s['y'][~ok], 'o', ms=5, mfc='white', mec=BLACK, label='tracker, ball missed')
    q = p[f0]
    x, y = q['x'], q['y']
    dx, dy = 3.67, 8.15                                   # the tracker's speed in that frame
    k = (312 - y) / dy
    ax.plot([x, x + k * dx, 555], [y, 312, q['pred_y']], '--', color=BLACK, lw=1, label='path predicted in frame 8')
    ax.plot(555, q['pred_y'], 's', ms=9, mfc='none', mec=BLACK)
    ax.axvline(555, color=MID, lw=1); ax.text(553, 163, 'goalie rod', ha='right', color=DARK)
    ax.axhline(312, color=MID, lw=1); ax.text(441, 317.5, 'side wall', color=DARK, va='center')
    ax.set_xlim(438, 572); ax.set_ylim(322, 158); ax.set_xlabel('x (px)'); ax.set_ylabel('y (px)')
    ax.legend(loc='upper center', bbox_to_anchor=(0.54, 1.0), fontsize=8.5)
    ax.set_title('A bank shot')
    err = np.where(s['pred_ok'] == 1, np.abs(s['pred_y'] - s['cross_y']) * 2.69, np.nan)
    t = -s['cross_in'] / 210.9 * 1000
    bx.plot(t, err, '-o', ms=3.5, color=BLACK, lw=1)
    bx.axhspan(0, 27, color=PALE); bx.text(-2, 215, 'Shaded: close enough to block (27 mm,\nthe ball\'s radius plus half a foot)', ha='right', va='top', color=DARK, size=8.5)
    bx.set_xlabel('time before the ball reaches the rod (ms)'); bx.set_ylabel('prediction error (mm)')
    bx.set_ylim(0, 240); bx.set_xlim(-150, 0); bx.set_title('How good the prediction is')
    fig.tight_layout(w_pad=2)
    save(fig, 'track_path.svg')

def track_states():
    fig, ax = canvas(96, 27)
    box(ax, 2, 9, 20, 9, 'SEARCHING', 'no ball')
    box(ax, 38, 9, 20, 9, 'LOCKED', 'ball seen')
    box(ax, 74, 9, 20, 9, 'COASTING', 'ball missed, guess')
    arrow(ax, (22, 13.5), (38, 13.5), 'ball found')
    arrow(ax, (58, 15.5), (74, 15.5), 'not seen')
    arrow(ax, (74, 11.5), (58, 11.5), 'seen again', dy=-1.3)
    ax.plot([84, 84, 12], [9, 4, 4], color=BLACK, lw=1)
    arrow(ax, (12, 4), (12, 9))
    ax.text(48, 2.2, 'not seen for 15 frames', ha='center', va='center', size=8.5, color=DARK)
    ax.plot([44, 44, 52], [18, 22, 22], color=BLACK, lw=1)
    arrow(ax, (52, 22), (52, 18))
    ax.text(48, 23.6, 'far from the guess: it was hit, start the speed again', ha='center', va='center', size=8.5, color=DARK)
    save(fig, 'track_states.svg')

# ------------------------------------------------------------------ strategy
def strategy_modes():
    fig, axs = plt.subplots(1, 2, figsize=(9.0, 3.3))
    for ax, t in zip(axs, ('SHADOW: no shot yet', 'INTERCEPT: a shot is coming')):
        ax.set_xlim(0, 100); ax.set_ylim(64, 0); ax.set_aspect('equal'); ax.set_xticks([]); ax.set_yticks([])
        for s in ax.spines.values(): s.set_visible(True)
        ax.set_title(t)
        ax.plot([78, 78], [0, 64], color=MID, lw=2)
        ax.text(77, 62, 'goalie rod', ha='right', color=DARK, size=8.5)
        ax.add_patch(Rectangle((95, 20), 5, 24, fc=DARK))
        ax.text(94.3, 47.5, 'goal', ha='right', color=DARK, size=8.5)
    ball, goal = (22, 12), (95, 32)
    y = ball[1] + (78 - 22) / (95 - 22) * 20
    ax = axs[0]
    ax.add_patch(Circle(ball, 3, fc='white', ec=BLACK, lw=1.2)); ax.text(22, 20, 'ball', ha='center')
    ax.plot([ball[0] + 3, goal[0]], [ball[1] + .8, goal[1]], '--', color=BLACK, lw=1)
    ax.add_patch(Rectangle((75.5, y - 4), 5, 8, fc=BLACK))
    ax.text(73, 41, 'stands on the line from the\nball to the middle of the goal', ha='right', size=9, linespacing=1.3)
    ax = axs[1]
    ax.add_patch(Circle((22, 30), 3, fc='white', ec=BLACK, lw=1.2)); ax.text(22, 38, 'ball', ha='center')
    arrow(ax, (25, 28.4), (40, 20.5))
    ax.plot([40, 78, 78], [20.5, 0.6, 0.6], '--', color=BLACK, lw=0)
    ax.plot([25, 58, 78], [28.4, 2, 18], '--', color=BLACK, lw=1)
    ax.add_patch(Rectangle((75.5, 14), 5, 8, fc=BLACK))
    ax.text(73, 41, 'goes to where the tracker says\nthe ball will cross the rod', ha='right', size=9, linespacing=1.3)
    fig.tight_layout(w_pad=1.5)
    save(fig, 'strategy_modes.svg')

def strategy_play():
    p = load('play.csv')[172:232]
    t = (p['frame'] - p['frame'][0]) / 210.9 * 1000
    mm = lambda y: (y - 191) * 2.69
    fig, ax = plt.subplots(figsize=(8.6, 3.4))
    ax.plot(t, mm(p['ball_y']), '-', color=LIGHT, lw=3, label='ball')
    ax.step(t, mm(p['target']), where='post', color=MID, lw=1.2, label='target from the strategy')
    ax.plot(t, mm(p['goalie']), '-', color=BLACK, lw=2, label='goalie (1.5 m/s, 40 m/s² motor model)')
    c = 213.46 - p['frame'][0]
    ax.plot(c / 210.9 * 1000, mm(205.19), 'o', ms=9, mfc='white', mec=BLACK, mew=1.5)
    ax.annotate('ball reaches the rod: blocked', (c / 210.9 * 1000, mm(205.19) + 9), (c / 210.9 * 1000 + 4, 165),
                arrowprops=dict(arrowstyle='-|>', lw=1), ha='left', size=9)
    sw = t[5 + np.argmax(p['mode'][5:] == 4)]
    ax.axvline(sw, ymax=0.68, color=BLACK, lw=.8, ls=':')
    ax.text(sw - 2, -205, 'SHADOW', ha='right', size=9); ax.text(sw + 2, -205, 'INTERCEPT', size=9)
    ax.axhspan(-86, 86, color=PALE, zorder=0); ax.text(1, 77, 'as far as the goalie may go (±86 mm)', size=8.5, color=DARK, va='top')
    ax.set_ylim(-225, 420); ax.set_xlim(0, t[-1]); ax.set_xlabel('time (ms)'); ax.set_ylabel('position across the table (mm)')
    ax.legend(loc='upper left', fontsize=9, ncol=1)
    save(fig, 'strategy_play.svg')

# ------------------------------------------------------------------ motion
def motion_move():
    m = load('move.csv')
    fig, (a, b) = plt.subplots(2, 1, figsize=(8.6, 4.2), sharex=True)
    a.step(m['ms'], m['target'] / 25, where='post', color=MID, lw=1.2, label='target')
    a.plot(m['ms'], m['position'] / 25, color=BLACK, lw=2, label='pulses sent')
    a.set_ylabel('position (mm)'); a.legend(ncol=2, loc='upper right', fontsize=9)
    v = m['speed'] / 2 ** 32 * 1e8 / 25 / 1000 * np.where(m['dir'] > 0, 1, -1)
    b.plot(m['ms'], v, color=BLACK, lw=1.6); b.axhline(0, color=LIGHT, lw=.8)
    b.set_ylabel('speed (m/s)'); b.set_xlabel('time (ms)')
    for x, s in ((0, 'go to +60'), (90, 'go to −30'), (120, 'change: go to +20')):
        for ax in (a, b): ax.axvline(x, color=MID, lw=.8, ls=':')
        b.text(x + 1.5, 1.72, s, size=8.5, color=DARK)
    b.set_ylim(-1.7, 2.0); a.set_ylim(-40, 78); b.set_xlim(0, 205)
    fig.tight_layout()
    save(fig, 'motion_move.svg')

def motion_pulses():
    s = load('step.csv')
    flips = np.where(np.diff(s['dir']) != 0)[0]
    i = flips[0] + 1
    t0 = s['us'][i]
    k = (s['us'] > t0 - 2500) & (s['us'] < t0 + 2500)
    t = np.append(s['us'][k] - t0, 2500)
    st, di = np.append(s['step'][k], s['step'][k][-1]), np.append(s['dir'][k], s['dir'][k][-1])
    fig, ax = plt.subplots(figsize=(8.6, 1.9))
    ax.step(np.insert(t, 0, -2500), np.insert(st, 0, 0) * .8 + 1.4, where='post', color=BLACK, lw=1)
    ax.step(np.insert(t, 0, -2500), np.insert(di, 0, 0) * .8 + 0.1, where='post', color=BLACK, lw=1)
    ax.set_yticks([1.8, .5], ['STEP', 'DIR']); ax.tick_params(left=False); ax.spines['left'].set_visible(False)
    ax.set_xlim(-2500, 2500); ax.set_xlabel('time around the change of direction (µs)')
    save(fig, 'motion_pulses.svg')

# ------------------------------------------------------------------ PCB link
def link_frame():
    d = load('link.csv')
    lo = np.where((d['strobe'][1:] == 0) & (d['strobe'][:-1] == 1))[0] + 1
    t0, t1 = d['ns'][lo[0]], d['ns'][lo[1]]
    k = (d['ns'] >= t0 - 60) & (d['ns'] <= t1 + 60)
    t = d['ns'][k] - t0
    fig, ax = plt.subplots(figsize=(9.4, 2.7))
    for n, (s, name) in enumerate((('strobe', 'STROBE'), ('sclk', 'SCLK'), ('sdo', 'SDO  (FPGA to PCB)'), ('sdi', 'SDI  (PCB to FPGA)'))):
        ax.step(t, d[s][k] * .7 + (3 - n) * 1.15, where='post', color=BLACK, lw=1)
    ax.set_yticks([(3 - n) * 1.15 + .35 for n in range(4)], ['STROBE', 'SCLK', 'SDO (to PCB)', 'SDI (from PCB)'])
    ax.tick_params(left=False); ax.spines['left'].set_visible(False)
    for x, s in ((50, 'load'), (925, '32 bits out and 32 bits in, 20 MHz')):
        ax.text(x, 4.45, s, ha='center', size=8.5, color=DARK)
    ax.set_ylim(-.1, 4.7); ax.set_xlim(-60, t1 - t0 + 60); ax.set_xlabel(f'time (ns), one frame is {t1 - t0:.0f} ns')
    save(fig, 'link_frame.svg')

def link_words():
    fig, ax = canvas(110, 25)
    out = [(1, 'LED'), (1, 'spare'), (1, 'alarm\nclear'), (1, 'enc\non'), (3, 'encoder\naddress'), (1, 'cam'),
           (8, 'EN 7..0'), (8, 'DIR 7..0'), (8, 'STEP 7..0')]
    inn = [(1, 'spare'), (1, 'loop\nback'), (1, 'no\n48 V'), (1, 'E-stop\nok'), (4, 'not used'), (8, 'not used'),
           (8, 'drive ready 7..0'), (4, 'limit 3..0'), (4, 'home 3..0')]
    for y, name, w in ((14, 'Out', out), (2, 'In', inn)):
        ax.text(0.5, y + 3.5, name, weight='bold', va='center')
        x, b = 8.0, 31
        for n, s in w:
            u = 4.6 if n == 1 else 2.55 * n
            ax.add_patch(Rectangle((x, y), u, 7, fc=PALE if 'not used' in s or 'spare' in s or 'enc' in s else 'white', ec=BLACK, lw=1))
            ax.text(x + u / 2, y + 3.5, s, ha='center', va='center', size=7.6, linespacing=1.1)
            ax.text(x + u / 2, y + 8.2, f'{b}' if n == 1 else f'{b}..{b - n + 1}', ha='center', va='center', size=7.6, color=DARK)
            x += u; b -= n
    save(fig, 'link_words.svg')

# ------------------------------------------------------------------ goalie simulation
def block_rate():
    import json
    s = json.load(open(os.path.join(HERE, '..', '..', 'sim', 'goalie', 'sweep.json')))
    acc = [5, 10, 20, 40, 80]
    fig, ax = plt.subplots(figsize=(6.6, 3.2))
    for v, c, ls, m in ((500, LIGHT, '-', 'o'), (1000, MID, '-', 's'), (1500, BLACK, '-', 'o'), (3000, BLACK, ':', '')):
        y = [s[f'shadow + intercept|{v}|{a * 1000}'][2] for a in acc]
        ax.plot(range(5), y, ls=ls, marker=m or None, ms=5, color=c, lw=1.6)
        ax.text(4.08, y[-1] + (1.2 if v == 3000 else -1.2 if v == 1500 else 0), f'{v / 1000:g} m/s', va='center', size=9)
    ax.axhline(67.6, color=MID, lw=.8, ls='--'); ax.text(0, 69, 'instant motor: 67.6%', size=8.5, color=DARK)
    ax.set_xticks(range(5), acc); ax.set_xlim(-.1, 4.6); ax.set_ylim(0, 75)
    ax.set_xlabel('acceleration (m/s²)'); ax.set_ylabel('on-target shots blocked (%)')
    save(fig, 'block_rate.svg')

# ------------------------------------------------------------------ electrical
def power():
    fig, ax = canvas(124, 52)
    box(ax, 1, 21, 10, 11, '120 V', 'fuse in\nthe hot wire')
    box(ax, 21, 39, 12, 9, 'E-stop', 'contact 1')
    box(ax, 40, 39, 15, 9, '48 V supply', 'LRS-600-48')
    box(ax, 40, 22, 15, 9, '24 V supply')
    box(ax, 40, 7, 15, 9, '5 V supply')
    box(ax, 71, 7, 18, 24, 'Breakout PCB', 'makes its\nown 3.3 V')
    box(ax, 71, 39, 18, 9, 'Servo drive', 'DSY-400RS')
    box(ax, 109, 39, 14, 9, 'Motor', '400 W')
    box(ax, 109, 22, 14, 9, 'KV260', 'own supply')
    box(ax, 109, 7, 14, 9, 'Switches', 'home, limit,\nE-stop contact 2')
    ax.plot([16, 16], [11.5, 43.5], color=BLACK, lw=1)
    ax.plot([11, 16], [26.5, 26.5], color=BLACK, lw=1)
    arrow(ax, (16, 43.5), (21, 43.5))
    arrow(ax, (33, 43.5), (40, 43.5))
    arrow(ax, (16, 26.5), (40, 26.5))
    arrow(ax, (16, 11.5), (40, 11.5))
    arrow(ax, (55, 45), (71, 45), 'motor power')
    ax.plot([64, 64], [45, 29], color=BLACK, lw=1, ls='--')
    arrow(ax, (64, 29), (71, 29), '')
    ax.text(63.2, 35, 'sense (J627)', ha='right', va='center', size=8.5, color=DARK)
    arrow(ax, (55, 24.5), (71, 24.5), 'J202', dx=-1.5)
    arrow(ax, (55, 11.5), (71, 11.5), 'J201')
    arrow(ax, (78, 31), (78, 39), 'step, direction,\nenable, ready (J601)', dx=1, dy=0, ha='left', style='<|-|>')
    arrow(ax, (89, 43.5), (109, 43.5), 'motor and\nencoder', dy=2.2)
    arrow(ax, (109, 26.5), (89, 26.5), '3.3 V signals', style='<|-|>')
    arrow(ax, (109, 11.5), (89, 11.5), 'closed = ok')
    save(fig, 'power.svg')

ALL = [datapath, frame_time, detect_steps, detect_results, track_path, track_states, strategy_modes, strategy_play,
       motion_move, motion_pulses, link_frame, link_words, block_rate, power]

if __name__ == '__main__':
    for f in ALL:
        if len(sys.argv) < 2 or any(a in f.__name__ for a in sys.argv[1:]):
            f()
