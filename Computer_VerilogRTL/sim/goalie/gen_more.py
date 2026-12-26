"""
gen_more.py -- more game scenarios for the goalie simulation (same recipe as the
drill_* and slowshot_* plays in sim/vision/run.py, new seeds).

    python3 gen_more.py [n_each]

Runs them through the real vision Verilog. The results land next to the others in
sim/vision/work/. The frames (~400 MB each) are deleted after each run.
"""
import os
import sys
from concurrent.futures import ProcessPoolExecutor

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "vision"))
import gen   # noqa: E402
import run   # noqa: E402


def one(args):
    exe, sc = args
    m = run.score(*run.simulate(exe, "v7", sc))
    os.remove(os.path.join(gen.scen_dir(sc), "frames.bin"))
    return sc, m


n_each = int(sys.argv[1]) if len(sys.argv) > 1 else 6
names = []
for i in range(n_each):
    for bg in ("off", "on"):
        seed = 200 + 2 * i + (bg == "on")
        pl = run.DRILL if i % 3 else run.SLOW          # every 3rd one: slower shots
        name = f"gdrill_{bg}_{i:02d}"
        run.SCEN[name] = {"bg": bg, "n_run": 400, "start": (380, 150), "vel": (4.0, 1.0),
                          "seed": seed, "play": pl,
                          "events": {"slides": run.SLIDES, "kicks": run.kicks_many(400, seed=seed)}}
        names.append(name)

if __name__ == "__main__":
    exe = run.build_rtl()
    with ProcessPoolExecutor(2) as ex:
        for sc, m in ex.map(one, [(exe, sc) for sc in names]):
            run.show(sc, m)
