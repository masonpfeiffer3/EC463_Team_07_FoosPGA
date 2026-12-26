#!/usr/bin/env python3
"""
run_tests.py -- run every test in this repo with one command.

  python3 run_tests.py                everything (about 5 minutes on 4 cores)
  python3 run_tests.py track held     only the tests with these names
  python3 run_tests.py --quick        skip the two slowest
  python3 run_tests.py --list         names, and what each one checks

Needs python3 with numpy, and Verilator 5 (sudo apt install verilator, on
Ubuntu 24.04 or in WSL). No Vivado and no board. Logs go to build/tests/.
"""
import argparse, os, re, shutil, subprocess, sys, time
from concurrent.futures import ThreadPoolExecutor, as_completed

ROOT = os.path.dirname(os.path.abspath(__file__))
HDL = os.path.join(ROOT, 'Computer_VerilogRTL')
OUT = os.path.join(ROOT, 'build', 'tests')

MOTION = ['rtl/motion/goalie_axis_core.v', 'rtl/motion/goalie_profile.v', 'rtl/motion/goalie_step_gen.v']
LINK = ['rtl/link/pcb_chain_io.v']
VISION = ['rtl/vision/' + f for f in ('vision_tracker.v', 'vision_regs.v', 'ball_detect.v',
                                      'ball_track.v', 'ball_held.v', 'track_log.v')]

# Slowest first, so they start first.
# name: (what it checks, testbench, Verilog files, extra Verilator flags, folder to run in)
TESTS = {
    'goalie':   ('current goalie design against a model of the PCB, drive and switches',
                 'tb/top/tb_foos_goalie.v',
                 ['rtl/top/foos_goalie_axi.v', 'rtl/strategy/goalie_strategy.v'] + MOTION + LINK, [], '.'),
    'pcb':      ('bench build with the PCB', 'tb/top/tb_goalie_pcb.v',
                 ['rtl/top/goalie_pcb_axi.v'] + MOTION + LINK, [], '.'),
    'direct':   ('backup build without the PCB', 'tb/top/tb_goalie_direct.v',
                 ['rtl/top/goalie_direct_axi.v'] + MOTION, [], '.'),
    'slide':    ('ball detector: slide learning and the partly hidden ball',
                 'tb/vision/tb_slide_learn.v', ['rtl/vision/ball_detect.v'], [], '.'),
    'held':     ('held ball and goal signals', 'tb/vision/tb_ball_held.v', ['rtl/vision/ball_held.v'], [], '.'),
    'vision':   ('whole vision block on a drawn table', 'tb/vision/tb_vision_tracker.v', VISION,
                 ['--language', '1364-2005'], '.'),
    'track':    ('ball tracker: speed, bounces, hits, prediction', 'tb/vision/tb_ball_track.v',
                 ['rtl/vision/ball_track.v'], [], '.'),
    'log':      ('track log memory', 'tb/vision/tb_track_log.v', ['rtl/vision/track_log.v'], [], '.'),
    'strategy': ('strategy against the Python model, 40,272 frames', 'tb/strategy/tb_goalie_strategy.v',
                 ['rtl/strategy/goalie_strategy.v'], [], 'tb/strategy'),
    'python':   ('goalie driver on the Linux side', None, None, None, None),
}
SLOW = ('goalie', 'pcb')

# Every testbench prints one of these as its last word.
PASS = re.compile(r'\bALL (TESTS |CHECKS )?PASS(ED)?\b|^PASS\b', re.M)
FAIL = re.compile(r'\bFAIL(ED|URE)?\b|\bERROR\b|%Error', re.M)


def run(cmd, cwd, log):
    r = subprocess.run(cmd, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors='replace')
    log.write(f'$ {" ".join(cmd)}\n{r.stdout}\n')
    log.flush()
    return r.returncode, r.stdout


def last_line(text):
    lines = [l.strip() for l in text.splitlines() if l.strip() and not l.startswith('- ')]
    return lines[-1] if lines else ''


def one(name):
    """Returns (name, passed, seconds, note)."""
    _, tb, src, flags, cwd = TESTS[name]
    t0 = time.time()
    with open(os.path.join(OUT, name + '.log'), 'w') as log:
        if name == 'python':
            code, text = run([sys.executable, 'test_goalie.py'],
                             os.path.join(ROOT, 'Computer_LinuxCore', 'kria'), log)
            return name, code == 0, time.time() - t0, last_line(text)
        top = os.path.basename(tb)[:-2]
        obj = os.path.join(OUT, name)
        code, text = run(['verilator', '--binary', '--timing', '-Wno-fatal', '-Wno-lint', *flags,
                          '--Mdir', obj, '--top-module', top, *src, tb], HDL, log)
        if code:
            return name, False, time.time() - t0, 'did not compile'
        code, text = run([os.path.join(obj, 'V' + top)], os.path.join(HDL, cwd), log)
        judged = re.sub(r'\b0 (failed|failures|errors)\b', '', text, flags=re.I)
        ok = code == 0 and bool(PASS.search(judged)) and not FAIL.search(judged)
        return name, ok, time.time() - t0, last_line(text)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('test', nargs='*', help='names of the tests to run (default: all)')
    ap.add_argument('--quick', action='store_true', help='skip ' + ' and '.join(SLOW))
    ap.add_argument('--list', action='store_true')
    ap.add_argument('-j', type=int, default=os.cpu_count(), help='how many at the same time')
    a = ap.parse_args()
    if a.list:
        for n, t in TESTS.items():
            print(f'{n:10s}{t[0]}')
        return 0
    bad = [n for n in a.test if n not in TESTS]
    if bad:
        ap.error(f'no test called {", ".join(bad)}; the names are {", ".join(TESTS)}')
    names = a.test or [n for n in TESTS if not (a.quick and n in SLOW)]
    if any(n != 'python' for n in names) and not shutil.which('verilator'):
        print('Verilator is not installed: sudo apt install verilator')
        return 1
    os.makedirs(OUT, exist_ok=True)
    print(f'Running {len(names)} tests, {a.j} at a time')
    failed = []
    with ThreadPoolExecutor(a.j) as ex:
        for job in as_completed([ex.submit(one, n) for n in names]):
            name, ok, sec, note = job.result()
            if not ok:
                failed.append(name)
            print(f'{"PASS" if ok else "FAIL"}  {name:10s}{sec:5.0f} s   {note}', flush=True)
    print()
    if failed:
        print(f'{len(failed)} of {len(names)} FAILED: {", ".join(failed)}.  Logs: build/tests/<name>.log')
        return 1
    print(f'All {len(names)} tests passed')
    return 0


if __name__ == '__main__':
    sys.exit(main())
