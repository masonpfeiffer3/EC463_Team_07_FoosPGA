#!/usr/bin/env python3
"""
la_decode.py -- turn a USB logic-analyser capture of the KV260 Pmod into a
step-count / timing report, by replaying what the breakout PCB's '595 chain
would do with SCLK, SDO and STROBE.

    python3 la_decode.py capture.vcd
    python3 la_decode.py capture.csv --expect-net 0 --events pins.csv

Capture (channels as wired in BENCH_TEST.md):
    D0 = SCLK (J2.1)   D1 = SDO (J2.3)   D2 = STROBE (J2.7)   D3 = OUT_EN (J2.2)
  PulseView : File -> Export -> Value Change Dump (.vcd)      <- simplest
  sigrok-cli: sigrok-cli -d fx2lafw --config samplerate=24m --time 8s \\
                  --channels D0,D1,D2,D3 -O vcd -o capture.vcd
  CSV also works if it has a time column (sigrok: -O csv:time=true), or pass
  --samplerate for a full sample-per-row CSV.

Needs the SLOW_TEST=1 bitstream (2 MHz SCLK). At the normal 20 MHz a 24 MS/s
analyser cannot follow SCLK and the report will flag "frames look wrong".

What it reconstructs (interfaces.md §5-6):
  SCLK rising  -> shift SDO into a 32-bit register (MSB first)
  STROBE rising-> that register appears on the '595 outputs ("pins")
  OUT_EN low   -> outputs off (all pins read 0, as the PCB pull-downs make them)
Then, on the pins: STEP = bit AXIS, DIR = bit 8+AXIS, EN = bit 16+AXIS,
STATUS_LED = bit 31.
"""

import argparse
import csv
import sys

DEFAULT_MAP = {"sclk": "D0", "sdo": "D1", "strobe": "D2", "oe": "D3"}


# --------------------------------------------------------------------------- input
# Captures are big (an 8 s, 24 MS/s capture is ~500 MB of VCD), so both readers
# STREAM: they yield one (t_seconds, state) record per change and never hold
# the file or the record list in memory.

def read_vcd(path, names):
    scale = {"s": 1.0, "ms": 1e-3, "us": 1e-6, "ns": 1e-9, "ps": 1e-12, "fs": 1e-15}
    want = {v: k for k, v in names.items()}
    ids, ts = {}, 1e-9
    state = {k: 0 for k in names}
    t = 0.0
    with open(path, "r", buffering=1 << 20) as f:
        # ---- header: tokens up to $enddefinitions (may span many lines) ----
        header = []
        for line in f:
            header.extend(line.split())
            if "$enddefinitions" in line:
                break
        i = 0
        while i < len(header):
            tok = header[i]
            if tok == "$timescale":
                j, spec = i + 1, ""
                while header[j] != "$end":
                    spec += header[j]; j += 1
                num = "".join(c for c in spec if c.isdigit()) or "1"
                ts = int(num) * scale["".join(c for c in spec if c.isalpha())]
                i = j
            elif tok == "$var":
                vid, name = header[i + 3], header[i + 4]
                if name in want:
                    ids[vid] = want[name]
                while header[i] != "$end":
                    i += 1
            i += 1
        missing = set(names) - set(ids.values())
        if missing:
            sys.exit(f"VCD has no channel named {[names[m] for m in missing]}; "
                     f"use --sclk/--sdo/--strobe/--oe to map names")
        # ---- value changes ----
        for line in f:
            for tok in line.split():
                c = tok[0]
                if c == "#":
                    t = int(tok[1:]) * ts
                elif c in "01xzXZ":
                    sig = ids.get(tok[1:])
                    if sig is not None:
                        state[sig] = 1 if c == "1" else 0
                        yield t, state
                # vectors / $dumpvars keywords: ignored


def read_csv(path, names, samplerate):
    with open(path, buffering=1 << 20) as f:
        header = None
        for line in f:
            if line.strip() and not line.startswith(";"):
                header = [h.strip() for h in line.split(",")]
                break
        if header is None:
            sys.exit("CSV has no header line")
        low = [h.lower() for h in header]
        tcol = next((k for k, h in enumerate(low) if "time" in h), None)
        cols = {}
        for sig, ch in names.items():
            if ch in header:
                cols[sig] = header.index(ch)
            elif ch.isdigit():
                cols[sig] = int(ch)
            else:
                sys.exit(f"CSV header {header} has no column '{ch}'")
        if tcol is None and not samplerate:
            sys.exit("CSV has no time column: re-export with time, or pass --samplerate")
        unit = 1.0
        if tcol is not None:
            h = low[tcol]
            unit = 1e-3 if "ms" in h else 1e-6 if "us" in h else 1e-9 if "ns" in h else 1.0
        n = 0
        for line in f:
            if not line.strip() or line.startswith(";"):
                continue
            r = line.split(",")
            t = float(r[tcol]) * unit if tcol is not None else n / samplerate
            n += 1
            yield t, {s: int(float(r[c])) for s, c in cols.items()}


# --------------------------------------------------------------------------- replay
def replay(records, progress=True):
    """Emulate the '595 chain while streaming. Returns (frame_times, pin_events):
    frame_times = STROBE rising times, pin_events = [(t, pins_word)] on change."""
    sr = latched = 0
    p_sclk, p_strobe = 0, 1
    frames, pin_events = [], []
    last_pins = None
    nrec = 0
    for t, s in records:
        sclk, strobe, oe = s["sclk"], s["strobe"], s["oe"]
        if sclk and not p_sclk:
            sr = ((sr << 1) | s["sdo"]) & 0xFFFFFFFF
        if strobe and not p_strobe:
            latched = sr
            frames.append(t)
        pins = latched if oe else 0
        if pins != last_pins:
            pin_events.append((t, pins))
            last_pins = pins
        p_sclk, p_strobe = sclk, strobe
        nrec += 1
        if progress and nrec % 5_000_000 == 0:
            print(f"  ... {nrec / 1e6:.0f} M changes, t = {t:.2f} s", file=sys.stderr)
    return frames, pin_events


# --------------------------------------------------------------------------- analysis
def analyse(frames, pin_events, axis, dir_invert):
    STEP, DIR, EN, LED = axis, 8 + axis, 16 + axis, 31
    bit = lambda w, b: (w >> b) & 1
    r = {"frames": len(frames)}
    if len(frames) > 2:
        per = [b - a for a, b in zip(frames, frames[1:])]
        per.sort()
        r["frame_us_median"] = per[len(per) // 2] * 1e6
        r["frame_us_min"] = per[0] * 1e6
        r["frame_us_max"] = per[-1] * 1e6

    fwd = back = 0
    steps_en_off = 0
    runs = []                      # [direction, count]
    hi_w, lo_w, setup = [], [], []
    en_edges, led_toggles, dir_flips = [], 0, 0
    prev = 0
    t_rise = t_fall = t_dir = None
    for t, w in pin_events:
        if bit(w, DIR) != bit(prev, DIR):
            t_dir = t; dir_flips += 1
        if bit(w, EN) != bit(prev, EN):
            en_edges.append((t, bit(w, EN)))
        if bit(w, LED) != bit(prev, LED):
            led_toggles += 1
        if bit(w, STEP) and not bit(prev, STEP):            # step = rising edge
            d = 1 if (bit(w, DIR) ^ dir_invert) else -1
            if d > 0: fwd += 1
            else:     back += 1
            if not bit(w, EN): steps_en_off += 1
            if runs and runs[-1][0] == d: runs[-1][1] += 1
            else: runs.append([d, 1])
            if t_fall is not None: lo_w.append(t - t_fall)
            if t_dir is not None:  setup.append(t - t_dir)
            t_rise = t
        if not bit(w, STEP) and bit(prev, STEP) and t_rise is not None:
            hi_w.append(t - t_rise); t_fall = t
        prev = w
    r.update(fwd=fwd, back=back, net=fwd - back, runs=runs, en_edges=en_edges,
             steps_en_off=steps_en_off, led_toggles=led_toggles, dir_flips=dir_flips,
             hi_min_us=min(hi_w) * 1e6 if hi_w else None,
             lo_min_us=min(lo_w) * 1e6 if lo_w else None,
             setup_min_us=min(setup) * 1e6 if setup else None,
             rate_max_hz=(1 / min(hi + lo for hi, lo in zip(hi_w, lo_w[1:]))
                          if len(lo_w) > 1 else None),
             duration_s=pin_events[-1][0] - pin_events[0][0] if pin_events else 0)
    return r


def report(r, expect_net):
    ok = True
    def line(label, value, good=None):
        nonlocal ok
        mark = "" if good is None else ("  OK" if good else "  <-- CHECK")
        if good is False: ok = False
        print(f"  {label:<34} {value}{mark}")

    print("\n=== Frames ===")
    line("frames captured", r["frames"], r["frames"] > 10)
    if "frame_us_median" in r:
        fm = r["frame_us_median"]
        line("frame period median / min / max",
             f"{fm:.2f} / {r['frame_us_min']:.2f} / {r['frame_us_max']:.2f} us",
             10 < fm < 25)
        if not 10 < fm < 25:
            print("    (expected ~16.5 us with SLOW_TEST=1; a 20 MHz build or a missed "
                  "SCLK channel gives nonsense here)")
    line("STATUS_LED toggles (heartbeat)", r["led_toggles"])

    print("\n=== Enable (servo-on) ===")
    for t, v in r["en_edges"]:
        line(f"EN -> {v}", f"at t = {t:.4f} s")
    line("steps while EN = 0", r["steps_en_off"], r["steps_en_off"] == 0)

    print("\n=== Steps ===")
    line("forward / backward", f"{r['fwd']} / {r['back']}")
    line("net (should equal final POSITION)", r["net"],
         None if expect_net is None else r["net"] == expect_net)
    line("DIR changes", r["dir_flips"])
    print("  runs (direction x count):  " +
          "  ".join(f"{'+' if d > 0 else '-'}{n}" for d, n in r["runs"]))

    print("\n=== Pulse timing at the pins ===")
    if r["hi_min_us"] is not None:
        line("STEP high min", f"{r['hi_min_us']:.1f} us", r["hi_min_us"] >= 30)
        line("STEP low  min", f"{r['lo_min_us']:.1f} us", r["lo_min_us"] >= 30)
    if r["setup_min_us"] is not None:
        line("DIR setup before STEP, min", f"{r['setup_min_us']:.1f} us", r["setup_min_us"] >= 60)
    if r["rate_max_hz"]:
        line("fastest step rate seen", f"{r['rate_max_hz']:.0f} Hz")
    print("\n" + ("ALL CHECKS OK" if ok else "SOME CHECKS NEED A LOOK") + "\n")
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("capture")
    ap.add_argument("--sclk", default=DEFAULT_MAP["sclk"])
    ap.add_argument("--sdo", default=DEFAULT_MAP["sdo"])
    ap.add_argument("--strobe", default=DEFAULT_MAP["strobe"])
    ap.add_argument("--oe", default=DEFAULT_MAP["oe"])
    ap.add_argument("--samplerate", type=float, help="Hz, only for CSV without a time column")
    ap.add_argument("--axis", type=int, default=0)
    ap.add_argument("--dir-invert", action="store_true", help="if DIR_INVERT is set on the KV260")
    ap.add_argument("--expect-net", type=int, help="final POSITION printed by la_bench.py")
    ap.add_argument("--events", help="write reconstructed pin changes to this CSV")
    a = ap.parse_args()

    names = {"sclk": a.sclk, "sdo": a.sdo, "strobe": a.strobe, "oe": a.oe}
    recs = read_vcd(a.capture, names) if a.capture.lower().endswith(".vcd") \
        else read_csv(a.capture, names, a.samplerate)
    frames, pins = replay(recs)
    if not pins:
        sys.exit("no samples read")
    if a.events:
        with open(a.events, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "word_hex", "STEP", "DIR", "EN", "LED"])
            for t, p in pins:
                w.writerow([f"{t:.7f}", f"{p:08x}", p >> a.axis & 1, p >> (8 + a.axis) & 1,
                            p >> (16 + a.axis) & 1, p >> 31 & 1])
    r = analyse(frames, pins, a.axis, int(a.dir_invert))
    sys.exit(0 if report(r, a.expect_net) else 1)


if __name__ == "__main__":
    main()
