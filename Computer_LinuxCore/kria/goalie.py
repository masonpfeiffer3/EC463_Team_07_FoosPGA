"""
goalie.py

Goalie linear axis: a target in mm -> register writes to the goalie_pcb_axi
block in the FPGA. This is the last Python step before the hardware:

    y = strategy.update(ball)        # strategy.py
    goalie.set_target_mm(y)          # here: mm -> drive pulses -> TARGET register

Register map: goalie_pcb_axi.v (in Computer_VerilogRTL/rtl/top, ID 0x60A11E02).
Every constant below is copied from that file; if the RTL changes, change it
here too. check() refuses to touch anything unless the ID register matches.

`regs` is anything with read(offset) and write(offset, value) on 32-bit words:
    DevMem(base)       /dev/mem + numpy (needs sudo); base from the .hwh / Address Editor
    SimRegs()          no hardware: a laptop, or the Kria without the bitstream
    pynq.MMIO(base, 0x1000) has the same two methods and works as well.

What the FPGA does on its own (so this file doesn't have to):
  * ramps speed up/down (trapezoid) toward the LATEST target, re-planned every
    10 us; a new target mid-move is fine, including one behind the goalie
  * clamps every target to SOFT_MIN/SOFT_MAX
  * refuses targets until HOMED (REQUIRE_HOMED), and HOMED is cleared whenever
    the servo turns off, because a disabled servo freewheels
  * watchdog: no TARGET write for WDOG_TIMEOUT -> ramps to a stop, latches F_WDOG
    (this driver keeps it off until the first set_target_mm(), so startup and
    homing can take as long as they like)
  * E-stop, drive alarm and limit switches stop the axis and latch a fault
Every TARGET write also feeds the watchdog, so set_target_mm() once per frame
is all the loop has to do.

Units in the registers (conversion is done here, never in the RTL):
    position  drive command pulses (signed)            = mm * pulses_per_mm
    speed     pulses per 100 MHz clock, x 2^32 (Q0.32) = pulses_s / 1e8 * 2^32
    accel     speed change per 1024-clock tick         = pulses_s2 * 1024 / 1e16 * 2^32
    watchdog  100 MHz clocks
"""

import collections
import math
import mmap
import os
import time
from dataclasses import dataclass
from typing import Optional

# ---- register map (goalie_pcb_axi.v) ------------------------------------------
ID, CONTROL, STATUS, TARGET = 0x00, 0x04, 0x08, 0x0C
VMAX, VMIN, ACCEL = 0x10, 0x14, 0x18
SOFT_MIN, SOFT_MAX = 0x1C, 0x20
POSITION, VELOCITY, SET_POS = 0x24, 0x28, 0x2C
WDOG_TIMEOUT, WDOG_KICK, FAULT_CLEAR, STOP = 0x30, 0x34, 0x38, 0x3C
HOME, HOME_VEL, HOME_POS, ACT_TARGET = 0x40, 0x44, 0x48, 0x4C
INPUTS, OUTPUTS, SDI_PHASE, LOOPBACK_ERRS = 0x50, 0x54, 0x58, 0x5C
IO_SPARE, FRAME_COUNT = 0x60, 0x64
ID_VALUE = 0x60A11E02
ID_VALUES = (0x60A11E02, 0x60A11E03)   # goalie_pcb_axi, foos_goalie_axi (+ strategy)

# CONTROL bits
C_SERVO_ON, C_DIR_INVERT, C_EN_INVERT, C_DO1_INVERT = 1 << 0, 1 << 1, 1 << 2, 1 << 3
C_IGNORE_READY, C_ALM_CLR, C_LIMITS_EN = 1 << 4, 1 << 5, 1 << 6
C_LOOPBACK_TEST, C_REQUIRE_HOMED = 1 << 7, 1 << 8

# STATUS bits: [15:0] axis, [23:16] global
STATUS_BITS = ["enabled", "moving", "at_target", "dir", "en_out", "drive_ready",
               "home_sw", "lim_sw", "stopping", "F_READY", "F_TIMEOUT", "F_WDOG",
               "F_OVERRUN", "F_LIMIT", "homed", "homing",
               "estop_ok", "F_ESTOP", "motor_power", "inputs_valid", "loopback_ok",
               "out_en", "global_halt", "slow_test", "direct"]   # 24: goalie_direct_axi (no PCB)
S = {name: 1 << i for i, name in enumerate(STATUS_BITS)}
FAULTS = ("F_READY", "F_TIMEOUT", "F_WDOG", "F_OVERRUN", "F_LIMIT", "F_ESTOP")

F_CLK = 100e6                 # pl_clk0: the motion core's clock
TICK_CLKS = 1024              # motion-profile update period, clocks
# Fastest step rate the build can emit (STEP high + low + 1 clock):
MAX_PULSE_HZ = {False: F_CLK / 801, True: F_CLK / 8001}   # normal ~125 kHz, SLOW_TEST ~12.5 kHz
# ------------------------------------------------------------------------------


def _signed(v):
    return v - (1 << 32) if v & 0x80000000 else v


def _u32(v):
    return int(v) & 0xFFFFFFFF


FPGA_STATE = "/sys/class/fpga_manager/fpga0/state"


def pl_state():
    """'operating' once a bitstream is loaded, or None if it can't be read."""
    try:
        with open(FPGA_STATE) as f:
            return f.read().strip()
    except OSError:
        return None


class WordMap:
    """
    32-bit register access on a mapped buffer. Each read or write is ONE
    aligned 32-bit access, through a uint32 view (the method PYNQ's MMIO
    uses). struct.pack_into() is not used on purpose: it can reach the bus as
    several partial writes, which would fire a write-to-pulse register (HOME,
    STOP, FAULT_CLEAR) more than once or show the FPGA a half-written target.
    """

    def __init__(self, mem):
        import numpy as np
        self.mem = mem
        self.words = np.frombuffer(mem, np.uint32)
        self._u32 = np.uint32

    def read(self, off):
        if off & 3:
            raise ValueError(f"register offset 0x{off:X} is not 32-bit aligned")
        return int(self.words[off >> 2])

    def write(self, off, value):
        if off & 3:
            raise ValueError(f"register offset 0x{off:X} is not 32-bit aligned")
        self.words[off >> 2] = self._u32(value & 0xFFFFFFFF)


class DevMem(WordMap):
    """
    The goalie block's registers mapped through /dev/mem (needs sudo).

    `base` is what the Vivado Address Editor assigned (0xB010_0000 in the
    current build; PYNQ: Overlay(...).ip_dict["goalie_pcb_axi_0"]["phys_addr"]).
    The bitstream must be loaded first, and the PL clocks running: touching a
    PL address with no clocked slave behind it can hang the whole board.
    """

    def __init__(self, base, size=0x1000):
        if base % mmap.PAGESIZE:
            raise ValueError(f"base 0x{base:X} is not page-aligned ({mmap.PAGESIZE} bytes)")
        state = pl_state()
        if state is not None and state != "operating":
            raise RuntimeError(f"FPGA state is '{state}': load the bitstream first "
                               f"(python3 -c \"from pynq import Overlay; Overlay('<file>.bit')\")")
        fd = os.open("/dev/mem", os.O_RDWR | os.O_SYNC)
        try:
            mem = mmap.mmap(fd, size, mmap.MAP_SHARED,
                            mmap.PROT_READ | mmap.PROT_WRITE, offset=base)
        finally:
            os.close(fd)
        super().__init__(mem)


class SimRegs:
    """
    No hardware. A small model of goalie_pcb_axi: servo-on enables at once,
    SET_POS / HOME set HOMED, a TARGET write (when allowed) jumps POSITION
    straight to the clamped target. E-stop OK, inputs valid, no faults unless
    a test sets `extra_status` / clears `estop_ok`.
    """

    def __init__(self):
        self.mem = {ID: ID_VALUE, CONTROL: C_REQUIRE_HOMED,
                    SOFT_MIN: 0x80000000, SOFT_MAX: 0x7FFFFFFF,
                    WDOG_TIMEOUT: 10_000_000, SDI_PHASE: 9}
        self.writes = collections.deque(maxlen=1000)      # (offset, value), newest last
        self.homed = False
        self.position = 0
        self.frames = 0
        self.estop_ok = True
        self.extra_status = 0                               # e.g. S["F_LIMIT"] in a test

    def _enabled(self):
        return bool(self.mem.get(CONTROL, 0) & C_SERVO_ON) and self.estop_ok

    def read(self, off):
        if off == STATUS:
            v = S["estop_ok"] * self.estop_ok | S["inputs_valid"] | S["out_en"] | S["loopback_ok"]
            v |= S["motor_power"] | S["drive_ready"] | S["at_target"]
            if self._enabled():
                v |= S["enabled"] | S["en_out"]
            if self.homed:
                v |= S["homed"]
            if not self.estop_ok:
                v |= S["global_halt"] | S["F_ESTOP"]
            return v | self.extra_status
        if off == POSITION:
            return _u32(self.position)
        if off == ACT_TARGET:
            return _u32(self.position)
        if off == FRAME_COUNT:
            self.frames += 7
            return self.frames
        if off == INPUTS:
            return 0x10000011 if self.estop_ok else 0x00000011
        return self.mem.get(off, 0)

    def write(self, off, value):
        value &= 0xFFFFFFFF
        self.writes.append((off, value))
        if off == CONTROL:
            self.mem[off] = value
            if not self._enabled():
                self.homed = False          # servo off: freewheels, position unknown
        elif off == TARGET:
            self.mem[off] = value
            ctrl = self.mem.get(CONTROL, 0)
            if self._enabled() and (self.homed or not ctrl & C_REQUIRE_HOMED):
                lo, hi = _signed(self.mem[SOFT_MIN]), _signed(self.mem[SOFT_MAX])
                self.position = min(max(_signed(value), lo), hi)
        elif off == SET_POS:
            if self._enabled():
                self.position, self.homed = _signed(value), True
        elif off == HOME:
            if self._enabled():
                self.position, self.homed = _signed(self.mem.get(HOME_POS, 0)), True
        elif off in (WDOG_KICK, FAULT_CLEAR, STOP, LOOPBACK_ERRS):
            pass
        else:
            self.mem[off] = value


@dataclass
class GoalieConfig:
    usteps_per_mm: float          # drive command pulses per mm of figure travel. Negative flips +y.
    max_speed_mm_s: float
    accel_mm_s2: float
    center_usteps: int = 0        # position counter value with the figure at the goal center
    travel_mm: float = 65.0       # targets and soft limits are held to +/- this
    axis: int = 0                 # informational: the drive channel is fixed in the bitstream (AXIS=0)
    wdog_ms: float = 100.0        # no target for this long -> the FPGA ramps the axis to a stop
    require_homed: bool = True    # FPGA refuses targets until HOMED
    # ---- motor side (added with the real register map) ----
    vmin_mm_s: float = 5.0        # start/stop speed: final steps of a move don't crawl
    home_speed_mm_s: float = 10.0 # home-switch search speed
    home_mm: Optional[float] = None   # figure y (mm) when the carriage sits on the home switch
    limits: bool = False          # home + far-limit switches fitted (NC to GND) and enforced
    dir_invert: bool = False      # flip the DIR bit in hardware (alternative to a negative scale)
    do1_invert: bool = False      # drive DO1 set to "alarm" instead of "servo ready"
    ignore_ready: bool = False    # don't wait for DO1; fixed 200 ms after servo-on
    servo_timeout_s: float = 2.0  # servo-on -> enabled must happen within this


class Goalie:
    def __init__(self, regs, cfg):
        c = cfg
        if not (math.isfinite(c.usteps_per_mm) and c.usteps_per_mm != 0):
            raise ValueError("usteps_per_mm must be a non-zero number")
        if not (c.max_speed_mm_s > 0 and c.accel_mm_s2 > 0 and c.travel_mm >= 0):
            raise ValueError("max_speed_mm_s and accel_mm_s2 must be > 0, travel_mm >= 0")
        if c.axis != 0:
            raise ValueError("this bitstream drives one axis (channel set by the AXIS build parameter)")
        self.r, self.cfg = regs, cfg
        self.slow_build = False
        self.direct_build = False     # goalie_direct_axi: Pmod pins straight to the breadboard
        self.has_strategy = False     # foos_goalie_axi: strategy registers at 0x68..0x9C
        self._wdog_clocks = _u32(round(cfg.wdog_ms * 1e-3 * F_CLK))
        self._wdog_armed = False      # watchdog starts counting at the first target

    # -- units -------------------------------------------------------------------

    def to_usteps(self, mm):
        return self.cfg.center_usteps + int(round(mm * self.cfg.usteps_per_mm))

    def to_mm(self, usteps):
        return (usteps - self.cfg.center_usteps) / self.cfg.usteps_per_mm

    def _speed_reg(self, mm_s):
        pulses_s = abs(mm_s * self.cfg.usteps_per_mm)
        return max(1, int(round(pulses_s / F_CLK * 2**32)))

    def _accel_reg(self, mm_s2):
        pulses_s2 = abs(mm_s2 * self.cfg.usteps_per_mm)
        return max(1, int(round(pulses_s2 * TICK_CLKS / F_CLK**2 * 2**32)))

    # -- status ------------------------------------------------------------------

    def status(self):
        v = self.r.read(STATUS)
        return {n: bool(v & b) for n, b in S.items()}

    def faults(self):
        st = self.status()
        return [f for f in FAULTS if st[f]]

    def inputs(self):
        """The raw input word (PCB '165 chain, or the direct pins in the same layout)."""
        v = self.r.read(INPUTS)
        return {"home0_closed": bool(v & 1), "lim0_closed": bool(v >> 4 & 1),
                "drive0_DO1": bool(v >> 8 & 1), "estop_ok": bool(v >> 28 & 1),
                "motor_power": not (v >> 29 & 1), "raw": f"{v:08x}"}

    def _wait(self, cond, timeout_s, poll_s=0.01):
        t0 = time.monotonic()
        while True:
            st = self.status()
            if cond(st):
                return True, st
            if time.monotonic() - t0 > timeout_s:
                return False, st
            time.sleep(poll_s)

    @staticmethod
    def _active(st):
        return ", ".join(k for k, v in st.items() if v) or "none"

    # -- setup -------------------------------------------------------------------

    def check(self):
        """
        Is this the goalie block, and is its serial link running? Returns
        (ok, message). Reads only: nothing is written unless ID matches.
        """
        v = self.r.read(ID)
        if v not in ID_VALUES:
            return False, (f"ID = 0x{v:08X}, expected 0x{ID_VALUE:08X}: wrong base address, "
                           f"or this bitstream has no goalie_pcb_axi block")
        f0 = self.r.read(FRAME_COUNT)
        time.sleep(0.002)
        if self.r.read(FRAME_COUNT) == f0:
            return False, "serial link not running (no frames): is ser_clk on pl_clk1, 200 MHz?"
        st = self.status()
        self.slow_build = st["slow_test"]
        self.direct_build = st["direct"]
        self.has_strategy = (v == 0x60A11E03)
        msg = ("goalie_direct_axi [direct Pmod pins, no PCB]" if self.direct_build
               else "foos_goalie_axi [with the FPGA strategy]" if self.has_strategy else "goalie_pcb_axi") \
            + (" [SLOW_TEST bench build]" if self.slow_build else "")
        if not st["estop_ok"]:
            msg += "; E-stop input reads OPEN"
        return True, msg

    def enable(self):
        """
        Write limits, speeds and the watchdog, clear old latched faults, then
        servo on and wait for the drive. Raises RuntimeError if the axis does
        not come up (message says why). Does not home: call home() or
        home_here() next.
        """
        c = self.cfg
        ctrl = ((C_REQUIRE_HOMED if c.require_homed else 0) | (C_LIMITS_EN if c.limits else 0)
                | (C_DIR_INVERT if c.dir_invert else 0) | (C_DO1_INVERT if c.do1_invert else 0)
                | (C_IGNORE_READY if c.ignore_ready else 0))
        self._ctrl = ctrl
        self.r.write(CONTROL, ctrl)                          # servo off while configuring
        lo, hi = sorted((self.to_usteps(-c.travel_mm), self.to_usteps(c.travel_mm)))
        self.r.write(SOFT_MIN, _u32(lo))
        self.r.write(SOFT_MAX, _u32(hi))
        pulses = abs(c.max_speed_mm_s * c.usteps_per_mm)
        limit = MAX_PULSE_HZ[self.slow_build]
        if pulses > limit:
            print(f"goalie: {c.max_speed_mm_s} mm/s = {pulses:.0f} pulses/s, above this "
                  f"build's {limit:.0f}; the FPGA will cap it")
        self.r.write(VMAX, self._speed_reg(c.max_speed_mm_s))
        self.r.write(VMIN, self._speed_reg(min(c.vmin_mm_s, c.max_speed_mm_s)))
        self.r.write(ACCEL, self._accel_reg(c.accel_mm_s2))
        self.r.write(HOME_VEL, self._speed_reg(c.home_speed_mm_s))
        # Watchdog OFF until the first set_target_mm(): homing, prints or a slow
        # camera start must not trip it. set_target_mm() arms it once the loop runs.
        self._wdog_clocks = _u32(round(c.wdog_ms * 1e-3 * F_CLK))
        self._wdog_armed = False
        self.r.write(WDOG_TIMEOUT, 0)
        self.clear_faults()
        self.r.write(CONTROL, ctrl | C_SERVO_ON)
        ok, st = self._wait(lambda s: s["enabled"] or s["F_TIMEOUT"] or s["F_READY"],
                            c.servo_timeout_s)
        if not st["enabled"]:
            self.r.write(CONTROL, ctrl)
            why = "E-stop open" if not st["estop_ok"] else \
                  "inputs not valid (PCB / SDI?)" if not st["inputs_valid"] else \
                  "drive never reported ready (DO1)" if st["F_TIMEOUT"] or not ok else \
                  "drive dropped ready / alarm"
            raise RuntimeError(f"goalie: servo did not enable: {why}. Status: {self._active(st)}")
        return "servo on"

    def _seek_home(self, home_pos_raw, timeout_s):
        """HOME search toward the home switch at home_speed; on the switch the
        position counter becomes home_pos_raw. Stops + servo off on failure."""
        self._disarm_wdog()                      # homing may take seconds
        self.r.write(HOME_POS, _u32(home_pos_raw))
        self.r.write(HOME, 1)
        try:
            ok, st = self._wait(lambda s: (s["homed"] and not s["homing"]) or s["F_LIMIT"]
                                or not s["enabled"], timeout_s, poll_s=0.02)
        except BaseException:                    # Ctrl+C during the search
            self.disable()
            raise
        if not (ok and st["homed"]):
            self.disable()                       # STOP the search, then servo off
            hint = (" (home switch reads open before the search: unplugged, or already on it?)"
                    if st["F_LIMIT"] else "")
            if not ok:
                hint = (f" (no switch within {timeout_s:.0f} s: carriage not moving with the "
                        f"pulses, or the switch was missed)")
            raise RuntimeError(f"goalie: homing failed{hint}. Status: {self._active(st)}")

    def home(self, timeout_s=None):
        """Seek the home switch (negative direction) at home_speed; it becomes home_mm.
        Gives up (STOP + servo off) after the time to travel |home_mm| + travel_mm + 20 mm,
        so a missed switch or a motor that is not following can't seek forever."""
        c = self.cfg
        if c.home_mm is None:
            raise ValueError("home(): set GoalieConfig.home_mm (figure y on the home switch)")
        if timeout_s is None:
            timeout_s = (abs(c.home_mm) + c.travel_mm + 20.0) / c.home_speed_mm_s + 2.0
        self._seek_home(self.to_usteps(c.home_mm), timeout_s)
        return f"homed: switch = {c.home_mm} mm"

    def home_span(self, center_offset_mm=0.0, max_span_mm=400.0, return_speed_mm_s=100.0):
        """
        Find both ends, then centre on the middle:
          1. creep to the home switch (negative end); call that 0 pulses
          2. creep to the far limit switch at home_speed; the FPGA stops dead
             on it (F_LIMIT) and the pulse count there is the stroke
          3. clear the fault, move to half the stroke, and call that point
             y = -center_offset_mm (default 0: the middle IS the goal centre)
        Needs limits=True: the far switch is what stops step 2. Any failure or
        Ctrl+C stops the axis and turns the servo off. Returns a summary line.
        """
        c = self.cfg
        if not c.limits:
            raise ValueError("home_span(): needs limits=True (the far switch stops the creep)")
        k = abs(c.usteps_per_mm)
        far = int(round(max_span_mm * k))
        creep_s = max_span_mm / c.home_speed_mm_s + 2.0
        # 1. home switch = 0 pulses (raw)
        self._seek_home(0, creep_s)
        try:
            # 2. creep toward the far switch. Soft limits opened up for this
            #    move only; the far switch (limits on) is what stops it.
            self.r.write(SOFT_MIN, _u32(-far))
            self.r.write(SOFT_MAX, _u32(far))
            self.r.write(VMAX, self._speed_reg(c.home_speed_mm_s))
            self.r.write(VMIN, self._speed_reg(min(c.vmin_mm_s, c.home_speed_mm_s)))
            self.r.write(TARGET, _u32(far))
            ok, st = self._wait(lambda s: s["F_LIMIT"] or not s["enabled"]
                                or (s["at_target"] and not s["moving"]), creep_s, poll_s=0.02)
            lim_raw = _signed(self.r.read(POSITION))
            if not (ok and st["F_LIMIT"] and st["lim_sw"]):
                why = ("servo dropped out" if not st["enabled"] else
                       f"no limit switch within {max_span_mm:.0f} mm" if ok else
                       f"limit switch not reached in {creep_s:.0f} s (carriage not moving?)")
                raise RuntimeError(f"goalie: span homing failed: {why}. Status: {self._active(st)}")
            span_mm = lim_raw / k
            if span_mm < 2 * c.travel_mm:
                raise RuntimeError(f"goalie: switches only {span_mm:.1f} mm apart, less than the "
                                   f"+/-{c.travel_mm} mm play travel (switch bouncing or mis-wired?)")
            # 3. off the switch and back to the middle
            self.r.write(FAULT_CLEAR, 1)
            ok, st = self._wait(lambda s: not s["F_LIMIT"], 0.2)
            if not ok:
                raise RuntimeError(f"goalie: F_LIMIT did not clear. Status: {self._active(st)}")
            mid_raw = lim_raw // 2
            ret = min(return_speed_mm_s, c.max_speed_mm_s)
            self.r.write(VMAX, self._speed_reg(ret))
            self.r.write(VMIN, self._speed_reg(min(c.vmin_mm_s, ret)))
            self.r.write(TARGET, _u32(mid_raw))
            ok, st = self._wait(lambda s: (s["at_target"] and not s["moving"]) or not s["enabled"]
                                or any(s[f] for f in FAULTS), span_mm / 2 / ret + 3.0)
            if not (ok and st["enabled"] and st["at_target"]):
                raise RuntimeError(f"goalie: move to the middle failed. Status: {self._active(st)}")
            # the middle is y = -center_offset_mm; restore normal limits and speeds
            self.r.write(SET_POS, _u32(self.to_usteps(-center_offset_mm)))
            ok, st = self._wait(lambda s: _signed(self.r.read(POSITION)) ==
                                self.to_usteps(-center_offset_mm), 0.1, poll_s=0.002)
            if not ok:
                raise RuntimeError(f"goalie: SET_POS at the middle not accepted. "
                                   f"Status: {self._active(st)}")
            lo, hi = sorted((self.to_usteps(-c.travel_mm), self.to_usteps(c.travel_mm)))
            self.r.write(SOFT_MIN, _u32(lo))
            self.r.write(SOFT_MAX, _u32(hi))
            self.r.write(VMAX, self._speed_reg(c.max_speed_mm_s))
            self.r.write(VMIN, self._speed_reg(min(c.vmin_mm_s, c.max_speed_mm_s)))
        except BaseException:
            self.disable()
            raise
        half = span_mm / 2
        return (f"homed (span): switches {span_mm:.1f} mm apart ({lim_raw} pulses); "
                f"home switch at y = {-half - center_offset_mm:.1f} mm, limit at "
                f"y = {half - center_offset_mm:.1f} mm; now at y = {0.0 - center_offset_mm + 0.0:.1f} mm")

    def home_here(self, mm=0.0):
        """Manual homing: 'the figure is at y = mm right now'. Servo on and stopped."""
        self._disarm_wdog()
        self.r.write(SET_POS, _u32(self.to_usteps(mm)))
        _, st = self._wait(lambda s: s["homed"], 0.05, poll_s=0.001)
        if not st["homed"]:
            raise RuntimeError(f"goalie: SET_POS not accepted (servo on and stopped?). "
                               f"Status: {self._active(st)}")
        return f"homed here: {mm} mm"

    def _disarm_wdog(self):
        """Watchdog off until the next set_target_mm() (which re-arms it)."""
        self.r.write(WDOG_TIMEOUT, 0)
        self._wdog_armed = False

    def pause(self):
        """
        Before something slow in the tracking thread (learning the background):
        stop and HOLD position with the servo on, watchdog off. Turning the
        servo off instead would lose homing (the carriage freewheels).
        """
        self._disarm_wdog()
        self.r.write(STOP, 1)

    def resume(self):
        """The next set_target_mm() releases the stop and re-arms the watchdog."""
        self.r.write(WDOG_KICK, 1)

    def disable(self, settle_s=1.0):
        """Shutdown: ramp to a stop, then servo off. Homing is lost (servo freewheels).
        The watchdog is switched off first: a shutdown is not a crashed loop."""
        self._disarm_wdog()
        self.r.write(STOP, 1)
        self._wait(lambda s: not s["moving"], settle_s)
        self.r.write(CONTROL, self.r.read(CONTROL) & ~C_SERVO_ON)
        self._wait(lambda s: not s["enabled"] and not s["homed"], 0.05, poll_s=0.001)

    def clear_faults(self):
        """Pulse the drive's alarm-clear input (DI2, edge), then clear the FPGA's latches.
        Call on purpose (startup, operator), never in the loop."""
        c = self.r.read(CONTROL)
        self.r.write(CONTROL, c | C_ALM_CLR)
        time.sleep(0.02)
        self.r.write(CONTROL, c & ~C_ALM_CLR)
        self.r.write(FAULT_CLEAR, 1)

    # -- every frame ---------------------------------------------------------------

    def set_target_mm(self, y):
        """Absolute target for the goalie figure's center, mm from the goal center.
        One register write; also feeds the FPGA watchdog."""
        if isinstance(y, bool) or not (isinstance(y, (int, float)) and math.isfinite(y)):
            raise ValueError(f"goalie target must be a finite number, got {y!r}")
        c = self.cfg
        y = min(max(float(y), -c.travel_mm), c.travel_mm)
        self.r.write(TARGET, _u32(self.to_usteps(y)))
        if not self._wdog_armed:                 # first target after enable()/pause()
            self.r.write(WDOG_TIMEOUT, self._wdog_clocks)
            self._wdog_armed = True

    def position_mm(self):
        """Where the goalie has been COMMANDED to (pulse count), not a measurement."""
        return self.to_mm(_signed(self.r.read(POSITION)))

    def ready(self):
        """True when enabled, homed, E-stop OK and no latched fault."""
        st = self.status()
        return (st["enabled"] and st["homed"] and not st["global_halt"]
                and not any(st[f] for f in FAULTS))

    # -- bring-up with the PCB -----------------------------------------------------

    def sweep_sdi_phase(self, frames=2000, verbose=True):
        """
        Find the SDI sampling phases that read the PCB correctly and set the
        middle one (interfaces.md §5.3). A phase is good when the loopback bit
        follows the toggled STATUS_LED every frame and the fixed bits read
        right (unused 16-27 = 0, SPARE_IN = 0, E-stop closed = 1).
        """
        if self.r.read(STATUS) & S["direct"]:
            if verbose:
                print("direct-pin build: no serial link, no SDI phase to sweep")
            return None
        ctrl = self.r.read(CONTROL)
        self.r.write(CONTROL, ctrl | C_LOOPBACK_TEST)
        good = []
        try:
            for ph in range(32):
                self.r.write(SDI_PHASE, ph)
                time.sleep(0.001)
                self.r.write(LOOPBACK_ERRS, 0)
                f0 = self.r.read(FRAME_COUNT)
                time.sleep(frames * 1.8e-6 * (10 if self.slow_build else 1))
                errs = self.r.read(LOOPBACK_ERRS)
                nfr = self.r.read(FRAME_COUNT) - f0
                raw = self.r.read(INPUTS)
                ok = errs == 0 and nfr > frames // 2 and (raw & 0x8FFF0000) == 0 and raw >> 28 & 1
                if ok:
                    good.append(ph)
                if verbose:
                    print(f"phase {ph:2d} ({ph * 5:3d} ns): {errs:5d} errs / {nfr:5d} frames, "
                          f"inputs {raw:08x} {'OK' if ok else ''}")
        finally:
            self.r.write(CONTROL, ctrl)
        if not good:
            raise RuntimeError("no working SDI phase: check cable, 5 V, E-stop loop")
        best = good[len(good) // 2]
        self.r.write(SDI_PHASE, best)
        print(f"good phases {good[0]}..{good[-1]} -> using {best}")
        return best
