#!/usr/bin/env python3
"""
make_play_data.py -- pick one play from the vision simulator and run the goalie on it.

  python3 ../../sim/vision/run.py drill_off_a
  python3 make_play_data.py            writes data/play.csv

The ball numbers come from the real vision Verilog.  The goalie target comes
from goalie_model.py (the bit-exact copy of goalie_strategy.v) and the goalie
position from the motor model in sim_goalie.py.
"""
import csv, json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', '..', 'sim')
sys.path.insert(0, os.path.join(SIM, 'goalie'))
import goalie_model as GM
import sim_goalie as S

PLAY = 'drill_off_a'
work = os.path.join(SIM, 'vision', 'work')
frames = S.load_frames(os.path.join(work, 'results', 'v7_dark', PLAY + '.csv'))
tr = json.load(open(os.path.join(work, 'frames_dark', PLAY, 'truth.json')))
nl = tr['n_learn']
for fr in frames[:nl]:
    fr['learning'] = 1
res, log, trace = S.simulate(frames, tr, GM.Params(), 1500, 40000)
pos = {}
for t, p, _ in trace:
    pos[int(t / S.T)] = p
with open(os.path.join(HERE, 'data', 'play.csv'), 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['frame', 'ball_x', 'ball_y', 'found', 'x', 'y', 'state', 'pred_ok', 'pred_y', 'cross_y', 'cross_in', 'mode', 'target', 'goalie'])
    for (fn, mode, tgt), fr in zip(log, frames[nl:]):
        t = tr['truth'][fn]
        v = lambda k: '' if t.get(k) is None else round(t[k], 2)
        w.writerow([fn - nl, v('x'), v('y'), int(fr['state'] == 1), fr['x16'] / 16, fr['y16'] / 16, fr['state'],
                    fr['pv'], fr['py16'] / 16, v('cross'), v('cross_in'), mode, tgt, round(pos.get(fn, 191), 2)])
print('shots:', [(round(r['t_frames'] - nl, 1), round(r['y'], 1), r['on_target'], round(r['pos'], 1), r['blocked']) for r in res])
