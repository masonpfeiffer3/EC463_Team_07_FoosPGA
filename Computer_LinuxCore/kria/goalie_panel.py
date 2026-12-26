"""
goalie_panel.py -- goalie, motor and safety status on the HUD (FoosPGA)

foos_hud.py draws the ball and shot stats; this adds the goalie side:

  left panel, rows 24-29   GOALIE   what the strategy decided and why,
                                    target vs. where the motor is
  right panel, rows 24-29  MOTOR    speed now, peak speed and time of the
                                    last move, the speed / accel settings
  row 29 (under the video) STATUS   E-stop, 48 V, drive, home, limit, link,
                                    homed, faults: green = OK, red = not
  row 32                   DIAG     PCB link rate, SDI phase, loopback
                                    errors, tracker frames into the strategy
  top band, column 103     ARMED / HELD / SAFE

Everything comes from the goalie block's registers (foos_goalie_axi at
0xB010_0000), read-only, so it runs safely alongside goalie_auto.py.

Motor numbers are what the FPGA COMMANDS (its step pulses). The drive closes
its own loop on the motor encoder; nothing here measures the carriage.

A sampler thread reads the registers ~500 times a second, so the peak speed
and the move time of each move are caught even though the text only redraws
10 times a second.

Units: mm when goalie_auto.json has "usteps_per_mm" (goalie_auto.py saves
it), otherwise raw pulses.
"""
import json
import mmap
import os
import struct
import threading
import time

from foos_hud import (WHITE, GREY, RED, GREEN, YELLOW, CYAN, MAGENTA, ORANGE,
                      LGREEN, DGREY)

BASE = 0xB010_0000
ID_GOALIE = 0x60A11E03
F_CLK = 100e6

# registers (foos_goalie_axi.v)
ID, STATUS, ACCEL, VMAX = 0x00, 0x08, 0x18, 0x10
POSITION, VELOCITY, ACT_TARGET = 0x24, 0x28, 0x4C
INPUTS, SDI_PHASE, LB_ERRS, FRAME_CNT = 0x50, 0x58, 0x5C, 0x64
STRAT_CTRL, CAL_B = 0x68, 0x7C
STRAT_STATUS, STRAT_PULSES, VIS_FRAMES, TRK_IN = 0x8C, 0x90, 0x98, 0x9C

MODES = ["HOLD", "CENTER", "LOST", "SHADOW", "INTERCEPT", "?", "?", "?"]
MODE_COL = {"HOLD": GREY, "CENTER": YELLOW, "LOST": YELLOW, "SHADOW": CYAN,
            "INTERCEPT": MAGENTA}
TRUST = {2: "1/4", 3: "1/2", 4: "3/4"}          # goalie_strategy.v intercept weights


def s32(v):
    return v - (1 << 32) if v & 0x8000_0000 else v


class Regs:
    """Read-only window onto the goalie block (needs root for /dev/mem)."""

    def __init__(self, base=BASE, size=0x100):
        fd = os.open("/dev/mem", os.O_RDONLY | os.O_SYNC)
        self.m = mmap.mmap(fd, size, mmap.MAP_SHARED, mmap.PROT_READ, offset=base)
        os.close(fd)

    def rd(self, off):
        return struct.unpack_from("<I", self.m, off)[0]


def open_goalie():
    """The goalie block's registers, or None if this bitstream has none."""
    try:
        r = Regs()
        return r if r.rd(ID) == ID_GOALIE else None
    except (OSError, ValueError):
        return None


class Sampler(threading.Thread):
    """Reads speed and target fast enough to catch each move's peak and time."""

    def __init__(self, regs, rate=500.0):
        super().__init__(daemon=True)
        self.r, self.dt = regs, 1.0 / rate
        self.lock = threading.Lock()
        self.peak = 0.0          # pulses/s, highest in the current or last move
        self.last_peak = 0.0     # peak of the last finished move
        self.last_move_ms = None # target change -> at target and stopped
        self.moves = 0
        self._target = None
        self._t_start = None
        self._run = True

    def run(self):
        while self._run:
            try:
                st = self.r.rd(STATUS)
                v = (self.r.rd(VELOCITY) & 0xFF_FFFF) * F_CLK / 2**32
                tgt = s32(self.r.rd(ACT_TARGET))
            except Exception:
                time.sleep(0.1)
                continue
            now = time.monotonic()
            settled = bool(st >> 2 & 1)
            with self.lock:
                if tgt != self._target:                   # a new target: a move starts
                    if self._target is not None and self._t_start is None:
                        self.peak = 0.0
                        self._t_start = now
                    self._target = tgt
                self.peak = max(self.peak, v)
                if settled and self._t_start is not None:  # arrived
                    self.last_move_ms = (now - self._t_start) * 1000
                    self.last_peak = self.peak
                    self.moves += 1
                    self._t_start = None
            time.sleep(self.dt)

    def stop(self):
        self._run = False

    def stats(self):
        with self.lock:
            return self.peak, self.last_peak, self.last_move_ms, self.moves


class GoaliePanel:
    """Reads the goalie registers and draws its part of the HUD."""

    def __init__(self, regs, cfg_file=None):
        self.r = regs
        self.k = None                                    # pulses per mm
        cfg_file = cfg_file or os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                            "goalie_auto.json")
        try:
            self.k = float(json.load(open(cfg_file)).get("usteps_per_mm")) or None
        except (OSError, ValueError, TypeError):
            pass
        self.samp = Sampler(regs)
        self.samp.start()
        self._t = time.monotonic()
        self._frames = regs.rd(FRAME_CNT)
        self._vis = regs.rd(VIS_FRAMES)
        self.link_fps = 0.0
        self.vis_fps = 0.0

    def close(self):
        self.samp.stop()

    # ---- units -------------------------------------------------------------
    def dist(self, pulses):
        """Pulses -> text: mm if K is known."""
        if self.k:
            return f"{pulses / self.k:+6.1f} mm"
        return f"{pulses:+7d} p"

    def speed(self, pulses_s):
        if self.k:
            return f"{pulses_s / self.k / 1000:4.2f} m/s"
        return f"{pulses_s / 1000:5.1f} kp/s"

    def accel(self, reg):
        """ACCEL register -> m/s^2 (goalie.py: reg = a * 1024 / F^2 * 2^32)."""
        a = reg * F_CLK ** 2 / (1024 * 2 ** 32)          # pulses/s^2
        if self.k:
            return f"{a / self.k / 1000:4.0f} m/s2"
        return f"{a / 1e6:4.2f} Mp/s2"

    # ---- read everything once per redraw -------------------------------------
    def read(self):
        r = self.r
        now = time.monotonic()
        f, v = r.rd(FRAME_CNT), r.rd(VIS_FRAMES)
        dt = now - self._t
        if dt >= 1.0:
            self.link_fps = ((f - self._frames) & 0xFFFFFFFF) / dt
            self.vis_fps = ((v - self._vis) & 0xFFFFFFFF) / dt
            self._t, self._frames, self._vis = now, f, v
        st, ss, trk = r.rd(STATUS), r.rd(STRAT_STATUS), r.rd(TRK_IN)
        cal_b = s32(r.rd(CAL_B))
        return dict(
            # STATUS [15:0] axis (goalie_axis_core.v) + global bits
            enabled=st & 1, moving=st >> 1 & 1, settled=st >> 2 & 1,
            drive_ready=st >> 5 & 1, home_sw=st >> 6 & 1, lim_sw=st >> 7 & 1,
            f_ready=st >> 9 & 1, f_timeout=st >> 10 & 1, f_wdog=st >> 11 & 1,
            f_overrun=st >> 12 & 1, f_limit=st >> 13 & 1, homed=st >> 14 & 1,
            homing=st >> 15 & 1, estop_ok=st >> 16 & 1, f_estop=st >> 17 & 1,
            motor_pwr=st >> 18 & 1, in_valid=st >> 19 & 1, lb_ok=st >> 20 & 1,
            out_en=st >> 21 & 1, halt=st >> 22 & 1,
            # strategy
            mode=MODES[ss >> 16 & 7], armed=ss >> 19 & 1, auto=ss >> 20 & 1,
            tgt=s32(r.rd(STRAT_PULSES)) - cal_b,
            pos=s32(r.rd(POSITION)) - cal_b,
            pred=trk >> 16 & 1, k=trk >> 17 & 0xF,
            v=(r.rd(VELOCITY) & 0xFF_FFFF) * F_CLK / 2**32,
            vmax=(r.rd(VMAX) & 0xFF_FFFF) * F_CLK / 2**32,
            accel=r.rd(ACCEL), sdi=r.rd(SDI_PHASE) & 31, lb_errs=r.rd(LB_ERRS),
        )

    # ---- draw ----------------------------------------------------------------
    def draw(self, scr):
        try:
            g = self.read()
        except Exception:
            scr.text(29, 20, "goalie registers not readable", RED)
            return
        peak, last_peak, move_ms, moves = self.samp.stats()

        # top band: are we playing?
        if not g["auto"]:
            scr.text(1, 103, "MANUAL", YELLOW)
        elif g["armed"] and g["enabled"]:
            scr.text(1, 103, "ARMED", GREEN)
        elif g["enabled"]:
            scr.text(1, 103, "HELD", YELLOW)
        else:
            scr.text(1, 103, "SAFE", GREY)

        # ---- left: the decision ----
        L = 1
        scr.text(24, L, "GOALIE", CYAN)
        mode = g["mode"]
        why = ""
        if mode == "INTERCEPT":
            why = f" {TRUST.get(g['k'], 'full')}"
        elif mode == "SHADOW":
            why = " ball line"
        scr.text(25, L, (mode + why)[:19], MODE_COL.get(mode, GREY))
        scr.text(26, L, "target " + self.dist(g["tgt"]), MAGENTA)
        scr.text(27, L, "now    " + self.dist(g["pos"]), WHITE)
        off = g["tgt"] - g["pos"]
        if g["settled"]:
            scr.text(28, L, "at target", LGREEN)
        else:
            scr.text(28, L, "to go  " + self.dist(off), YELLOW)

        # ---- right: the motor (commanded) ----
        R = 101
        scr.text(24, R, "MOTOR", CYAN)
        scr.text(24, R + 6, "(commanded)", DGREY)
        scr.text(25, R, "speed  " + self.speed(g["v"]),
                 ORANGE if g["moving"] else GREY)
        scr.text(26, R, "peak   " + self.speed(last_peak), ORANGE)
        scr.text(27, R, "move   " + (f"{move_ms:4.0f} ms" if move_ms is not None else "  -"),
                 WHITE)
        scr.text(28, R, "max v  " + self.speed(g["vmax"]), GREY)
        scr.text(29, R, "accel  " + self.accel(g["accel"]), GREY)

        # ---- row 29: safety / status bar, green OK, red not ----
        items = [
            ("E-STOP OK" if g["estop_ok"] else "E-STOP PRESSED", g["estop_ok"] and not g["f_estop"]),
            ("48V ON" if g["motor_pwr"] else "48V OFF", g["motor_pwr"]),
            ("DRIVE RDY" if g["drive_ready"] else "DRIVE NOT RDY", g["drive_ready"]),
            ("HOME ok" if g["home_sw"] else "HOME SW", g["home_sw"]),
            ("LIMIT ok" if g["lim_sw"] else "LIMIT SW", g["lim_sw"]),
            ("LINK OK" if g["lb_ok"] and g["in_valid"] else "LINK ERR", g["lb_ok"] and g["in_valid"]),
            ("HOMED" if g["homed"] else ("HOMING" if g["homing"] else "NOT HOMED"), g["homed"]),
        ]
        col = 20
        for text, ok in items:
            scr.text(29, col, text, GREEN if ok else RED)
            col += len(text) + 2
        faults = [n for n, b in (("WDOG", "f_wdog"), ("LIMIT", "f_limit"), ("E-STOP", "f_estop"),
                                 ("DRIVE", "f_ready"), ("TIMEOUT", "f_timeout"),
                                 ("OVERRUN", "f_overrun")) if g[b]]
        if faults and col < 99:
            scr.text(29, col, ("FAULT " + ",".join(faults))[:99 - col], RED)

        # ---- row 32: diagnostics ----
        scr.text(32, 20,
                 f"PCB link {self.link_fps / 1000:4.0f}k frames/s  SDI phase {g['sdi']:2d}  "
                 f"loopback errs {g['lb_errs']}  tracker->strategy {self.vis_fps:3.0f}/s  "
                 f"moves {moves}", DGREY)
