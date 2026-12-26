"""
gen_vectors.py -- test vectors for tb_goalie_strategy.v from goalie_model.py

    python3 gen_vectors.py <res dir with tracker CSVs> vectors.txt

Line formats (decimal, one per line):
    P goal_y goal_x rod_x clamp lost_frames max_step use_pred use_shadow
        new settings + reset the strategy
    F armed state x16 y16 pred_valid pred_y16 k   expected_target expected_mode
        one camera frame
The tracker inputs are the REAL vision RTL's outputs from the test kit games,
plus a block of random frames (including out-of-range corners).
"""
import glob
import os
import random
import sys

import goalie_model as GM
import sim_goalie as S

SETS = [
    dict(),                                                    # defaults (simulated table)
    dict(max_step=40, lost_frames=5),
    dict(use_pred=False),
    dict(use_shadow=False),
    dict(goal_y=170, goal_x=600, rod_x=540, clamp=20, lost_frames=1),
    dict(goal_y=200, goal_x=585, rod_x=555, clamp=60, max_step=8),
]


def header(p):
    return (f"P {p.goal_y} {p.goal_x} {p.rod_x} {p.clamp} {p.lost_frames} {p.max_step} "
            f"{int(p.use_pred)} {int(p.use_shadow)}")


def run_frames(out, p, frames, armed_fn):
    st = GM.Strategy(p)
    out.append(header(p))
    for i, fr in enumerate(frames):
        a = armed_fn(i)
        t, m = st.step(a, fr["state"], fr["x16"], fr["y16"], fr["pv"], fr["py16"], fr["k"])
        out.append(f"F {int(a)} {fr['state']} {fr['x16']} {fr['y16']} {fr['pv']} {fr['py16']} {fr['k']} {t} {m}")


def main():
    res_dir, path = sys.argv[1], sys.argv[2]
    out = []
    games = []
    for csv in sorted(glob.glob(os.path.join(res_dir, "*.csv"))):
        try:
            frames = [f for f in S.load_frames(csv) if not f["learning"]]
        except ValueError:                          # a CSV still being written
            continue
        games.append(frames)
    for gi, frames in enumerate(games):
        for si, kw in enumerate(SETS):
            if (gi + si) % 2:                       # half the combinations is plenty
                continue
            armed = (lambda i: (i // 50) % 3 != 2) if si == 1 else (lambda i: True)
            run_frames(out, GM.Params(**kw), frames, armed)
    # random frames: every input over its full range
    rnd = random.Random(551)
    for blk in range(20):
        kw = dict(goal_y=rnd.randint(0, 1023), goal_x=rnd.randint(0, 1023), rod_x=rnd.randint(0, 1023),
                  clamp=rnd.randint(0, 1023), lost_frames=rnd.randint(0, 255),
                  max_step=rnd.choice([0, 0, rnd.randint(1, 65535)]),
                  use_pred=rnd.random() < 0.8, use_shadow=rnd.random() < 0.8)
        if blk < 10:                                # realistic geometry half the time
            kw.update(goal_y=rnd.randint(150, 230), rod_x=rnd.randint(540, 560),
                      goal_x=rnd.randint(570, 600), clamp=rnd.randint(10, 60))
        frames = [dict(state=rnd.randint(0, 2), x16=rnd.randint(0, 16383), y16=rnd.randint(0, 16383),
                       pv=rnd.randint(0, 1), py16=rnd.randint(0, 16383), k=rnd.randint(0, 15))
                  for _ in range(300)]
        run_frames(out, GM.Params(**kw), frames, lambda i: rnd.random() < 0.9)
    open(path, "w").write("\n".join(out) + "\n")
    print(f"{sum(1 for l in out if l[0] == 'F')} frames, {sum(1 for l in out if l[0] == 'P')} settings blocks -> {path}")


if __name__ == "__main__":
    main()
