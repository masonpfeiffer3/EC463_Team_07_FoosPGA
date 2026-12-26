#!/usr/bin/env python3
"""
video.py -- draw what the Verilog saw on top of one simulated play.

  python3 run.py drill_on_a                       run it first
  python3 video.py drill_on_a -o drill.mp4        frames 0 to 400
  python3 video.py drill_on_a --first 60 --count 120 --slow 10 -o part.gif

Green cross: where the detector found the ball.  Ring: the tracker's answer.
Magenta: the path it predicts to the goalie rod.  Needs opencv and ffmpeg.
"""
import argparse, json, os, subprocess
import cv2
import numpy as np
import gen

GREEN, WHITE, MAGENTA, GREY = (90, 230, 90), (255, 255, 255), (230, 90, 230), (170, 170, 170)
CAMERA_FPS = 210.9
S = 2                                            # drawing scale

def predicted_path(x, y, vx, vy, rod, top, bot):
    """Straight on from (x, y), bouncing off the side walls, until the goalie rod."""
    p = [(x, y)]
    while vx > 0 and x < rod and len(p) < 400:
        x, y = x + vx, y + vy
        if y < top: y, vy = 2 * top - y, -vy
        if y > bot: y, vy = 2 * bot - y, -vy
        p.append((x, y))
    return p

def text(im, s, org, col=WHITE, size=0.6):
    for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1), (1, 1)):                      # dark outline
        cv2.putText(im, s, (org[0] + dx, org[1] + dy), cv2.FONT_HERSHEY_SIMPLEX, size, (0, 0, 0), 1, cv2.LINE_AA)
    cv2.putText(im, s, org, cv2.FONT_HERSHEY_SIMPLEX, size, col, 1, cv2.LINE_AA)

def draw(pic, r, trail, crop):
    """One frame: the camera picture with the register values of that frame on top."""
    x0, x1, y0, y1 = crop
    im = cv2.cvtColor(cv2.resize(pic[y0:y1, x0:x1], None, fx=S, fy=S, interpolation=cv2.INTER_CUBIC),
                      cv2.COLOR_GRAY2BGR)
    P = lambda x, y: (int(round((x - x0) * S)), int(round((y - y0) * S)))
    cv2.line(im, P(gen.ROD_X, gen.Y_LO), P(gen.ROD_X, gen.Y_HI), GREY, 1, cv2.LINE_AA)
    if r['pred_ok']:
        q = predicted_path(r['tx'], r['ty'], r['vx'], r['vy'], gen.ROD_X, gen.Y_LO, gen.Y_HI)
        cv2.polylines(im, [np.array([P(*a) for a in q[:-1]] + [P(gen.ROD_X, r['pred_y'])])], False,
                      MAGENTA, 2, cv2.LINE_AA)
        c = P(gen.ROD_X, r['pred_y'])
        cv2.rectangle(im, (c[0] - 9, c[1] - 9), (c[0] + 9, c[1] + 9), MAGENTA, 2)
    for a in trail:
        cv2.circle(im, P(*a), 2, GREEN, -1, cv2.LINE_AA)
    if r['state'] in (1, 2):
        cv2.circle(im, P(r['tx'], r['ty']), 20, WHITE, 1, cv2.LINE_AA)
    if r['found']:
        c = P(r['mx'], r['my'])
        cv2.line(im, (c[0] - 12, c[1]), (c[0] + 12, c[1]), GREEN, 2, cv2.LINE_AA)
        cv2.line(im, (c[0], c[1] - 12), (c[0], c[1] + 12), GREEN, 2, cv2.LINE_AA)
    return im

def encode(frames, out, fps=30, width=None):
    """frames: list of BGR pictures.  .gif or .mp4, by the file name."""
    h, w = frames[0].shape[:2]
    scale = f'scale={width}:-2:flags=lanczos' if width else 'null'
    if out.endswith('.gif'):
        vf = ['-vf', f'{scale},split[a][b];[a]palettegen=max_colors=128[p];[b][p]paletteuse=dither=bayer:bayer_scale=4']
    else:
        vf = ['-vf', scale, '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '23', '-movflags', '+faststart']
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24',
                           '-s', f'{w}x{h}', '-r', str(fps), '-i', '-', *vf, out], stdin=subprocess.PIPE)
    for f in frames:
        ff.stdin.write(f.tobytes())
    ff.stdin.close()
    if ff.wait():
        raise SystemExit('ffmpeg failed')

if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('scenario')
    ap.add_argument('--rtl', default='v7', choices=['v6', 'v7'])
    ap.add_argument('--first', type=int, default=0)
    ap.add_argument('--count', type=int, default=10 ** 6)
    ap.add_argument('--slow', type=float, default=7, help='times slower than real time')
    ap.add_argument('--fps', type=int, default=30, help='of the video')
    ap.add_argument('--width', type=int, help='of the video in pixels')
    ap.add_argument('-o', '--out', default='play.mp4')
    a = ap.parse_args()
    d = gen.scen_dir(a.scenario)
    tr = json.load(open(os.path.join(d, 'truth.json')))
    pics = np.memmap(os.path.join(d, 'frames.bin'), np.uint8, 'r').reshape(-1, 400, 640)
    rows = np.genfromtxt(os.path.join(gen.WORK, 'results', f'{a.rtl}_{gen.MEN}', a.scenario + '.csv'),
                         delimiter=',', names=True)
    nl = tr['n_learn']
    first = nl + a.first
    last = min(len(rows), first + a.count)
    out = []
    t = float(first)
    while t < last:
        f = int(t)
        r = rows[f]
        trail = [(q['tx'], q['ty']) for q in rows[max(nl, f - 14):f] if q['state'] in (1, 2)]
        im = draw(pics[f], r, trail, gen.CROP)
        text(im, 'Simulation: table photo + computed ball, real Verilog', (12, 24))
        text(im, f'frame {f - nl:3d}   {a.slow:g}x slower than real time', (12, im.shape[0] - 14))
        state = ('ball held by a man' if r['held'] else 'goal' if r['goal'] else
                 ('no ball', 'tracking', 'coasting', 'new track')[int(r['state'])])
        text(im, state, (im.shape[1] - 230, im.shape[0] - 14))
        out.append(im)
        t += CAMERA_FPS / a.slow / a.fps
    encode(out, a.out, a.fps, a.width)
    print(a.out, len(out), 'frames')
