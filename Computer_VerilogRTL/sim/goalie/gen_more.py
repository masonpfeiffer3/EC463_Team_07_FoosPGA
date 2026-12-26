"""
gen_more.py -- more game scenarios for the goalie simulation (same recipe as the
test kit's drill_* / slowshot_*, new seeds), run through the v6 vision RTL.

    cd <test_kit>; python3 <path>/gen_more.py vsim/obj_v6 v6 [n_each]

The frames (~400 MB each) are deleted after the run; only truth.json and the
tracker CSV are kept.
"""
import os
import sys
from concurrent.futures import ProcessPoolExecutor

sys.path.insert(0, os.getcwd())
import gen   # noqa: E402
import run   # noqa: E402

SETTINGS = {"area": 160, "min": 100, "max": 600, "coast": 15, "hit": 12, "ctrl_extra": 3072,
            "win": 24, "xwalls": [106, 578]}


def settings():
    s = run.base_settings()
    s.update(SETTINGS)
    s["masks"] = gen.mask_slanted(11, None)
    return s


def one(args):
    build, label, sc = args
    m = run.run(build, label, sc, settings=settings())
    f = os.path.join(run.RT, "scen2", sc, "frames.bin")
    if os.path.exists(f):
        os.remove(f)
    return sc, m


if __name__ == "__main__":
    build, label = sys.argv[1], sys.argv[2]
    n_each = int(sys.argv[3]) if len(sys.argv) > 3 else 6
    names = []
    for i in range(n_each):
        for bg in ("off", "on"):
            seed = 200 + 2 * i + (bg == "on")
            pl = run.DRILL if i % 3 else run.SLOW          # every 3rd one: slower shots
            name = f"gdrill_{bg}_{i:02d}"
            run.SCEN[name] = {"bg": bg, "n_run": 400, "start": (380, 150), "vel": (4.0, 1.0),
                              "seed": seed, "play": pl,
                              "events": {"slides": run.SLIDES, "kicks": run.kicks_many(400, seed=seed)}}
            run.TRACKER_SCENS.append(name)
            names.append(name)
    for sc in names:                       # generate one at a time (disk), run 2 at a time
        pass
    with ProcessPoolExecutor(2) as ex:
        for sc, m in ex.map(one, [(build, label, sc) for sc in names]):
            print(f"{sc:16s} {run.fmt_pred(m)}", flush=True)
