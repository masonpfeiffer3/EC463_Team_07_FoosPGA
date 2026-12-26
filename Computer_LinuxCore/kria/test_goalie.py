"""
test_goalie.py: laptop tests for goalie.py (SimRegs, no hardware).

    python3 test_goalie.py        # or: pytest test_goalie.py

Register offsets and units are checked against goalie_pcb_axi.v by the
co-simulation (cosim/), which runs this same goalie.py against the RTL.
"""

import time
import types

import goalie as G
from goalie import Goalie, GoalieConfig, SimRegs


def make(**kw):
    regs = SimRegs()
    g = Goalie(regs, GoalieConfig(usteps_per_mm=80.0, max_speed_mm_s=500.0,
                                  accel_mm_s2=5000.0, **kw))
    return regs, g


def up(regs, g, home=0.0):
    assert g.check()[0]
    g.enable()
    g.home_here(home)
    regs.writes.clear()


def test_check_passes_on_sim_and_fails_on_dead_bus():
    _, g = make()
    assert g.check()[0]
    dead = types.SimpleNamespace(read=lambda off: 0, write=lambda off, v: None)
    assert not Goalie(dead, g.cfg).check()[0]


def test_check_writes_nothing_to_an_unknown_design():
    seen = []
    other = types.SimpleNamespace(read=lambda off: 0x12345678, write=lambda off, v: seen.append(off))
    _, g = make()
    assert not Goalie(other, g.cfg).check()[0] and seen == []


def test_check_notices_a_stopped_serial_link():
    regs, g = make()
    regs.read = lambda off, _r=regs.read: 5 if off == G.FRAME_COUNT else _r(off)
    ok, msg = g.check()
    assert not ok and "serial link" in msg


def test_wordmap_is_whole_32_bit_words():
    import mmap
    m = G.WordMap(mmap.mmap(-1, 4096))           # anonymous memory stands in for /dev/mem
    m.write(0x40, -800)                          # negative -> two's complement
    assert m.read(0x40) == 0xFFFFFCE0 and G._signed(m.read(0x40)) == -800
    assert m.mem[0x40:0x44] == bytes([0xE0, 0xFC, 0xFF, 0xFF])      # little-endian on the bus
    for bad in (0x41, 0x42):
        try:
            m.write(bad, 1)
        except ValueError:
            continue
        raise AssertionError("unaligned offset accepted")


def test_devmem_refuses_an_unaligned_base():
    try:
        G.DevMem(0xA0000004)
    except ValueError:
        return
    raise AssertionError("unaligned base accepted")


def test_enable_writes_limits_speeds_watchdog_then_servo_on():
    regs, g = make(center_usteps=1000)
    g.enable()
    assert G._signed(regs.mem[G.SOFT_MIN]) == 1000 - 65 * 80
    assert regs.mem[G.SOFT_MAX] == 1000 + 65 * 80
    # 500 mm/s * 80 = 40,000 pulses/s -> 40e3 / 1e8 * 2^32
    assert regs.mem[G.VMAX] == round(40_000 / 1e8 * 2**32)
    # 5000 mm/s^2 * 80 = 400,000 pulses/s^2 -> * 1024 / 1e16 * 2^32
    assert regs.mem[G.ACCEL] == round(400_000 * 1024 / 1e16 * 2**32)
    assert regs.mem[G.WDOG_TIMEOUT] == 0                       # off until the first target
    ctrl = regs.mem[G.CONTROL]
    assert ctrl & G.C_SERVO_ON and ctrl & G.C_REQUIRE_HOMED and not ctrl & G.C_LIMITS_EN
    assert (G.FAULT_CLEAR, 1) in regs.writes                   # old latches cleared on startup
    assert g.status()["enabled"] and not g.ready()             # enabled but not homed yet


def test_enable_reports_an_open_estop():
    regs, g = make()
    regs.estop_ok = False
    try:
        g.enable()
    except RuntimeError as e:
        assert "E-stop" in str(e)
        assert not regs.mem[G.CONTROL] & G.C_SERVO_ON          # servo left off
        return
    raise AssertionError("enabled with the E-stop open")


def test_home_here_then_ready():
    regs, g = make()
    g.enable()
    g.home_here(0.0)
    assert g.ready() and g.position_mm() == 0.0


def test_home_switch_assigns_home_mm():
    regs, g = make(home_mm=-70.0)
    g.enable()
    g.home()
    assert regs.mem[G.HOME_POS] == G._u32(-70 * 80)
    assert g.position_mm() == -70.0 and g.ready()


def test_first_target_arms_the_watchdog_then_one_write_per_target():
    regs, g = make()
    up(regs, g)
    g.set_target_mm(10.0)
    assert list(regs.writes) == [(G.TARGET, 800), (G.WDOG_TIMEOUT, 10_000_000)]  # 100 ms
    regs.writes.clear()
    g.set_target_mm(5.0)
    assert list(regs.writes) == [(G.TARGET, 400)]              # no GO, no separate kick
    assert g.position_mm() == 5.0


def test_negative_target_is_a_32_bit_twos_complement_write():
    regs, g = make()
    up(regs, g)
    g.set_target_mm(-10.0)
    assert regs.mem[G.TARGET] == 0xFFFFFFFF - 800 + 1
    assert g.position_mm() == -10.0


def test_target_is_clamped_to_travel():
    regs, g = make()
    up(regs, g)
    g.set_target_mm(500.0)
    assert g.position_mm() == 65.0


def test_negative_scale_flips_direction():
    regs = SimRegs()
    g = Goalie(regs, GoalieConfig(usteps_per_mm=-80.0, max_speed_mm_s=500.0, accel_mm_s2=5000.0))
    up(regs, g)
    g.set_target_mm(10.0)
    assert G._signed(regs.mem[G.TARGET]) == -800
    assert g.position_mm() == 10.0
    assert G._signed(regs.mem[G.SOFT_MIN]) < G._signed(regs.mem[G.SOFT_MAX])
    assert regs.mem[G.VMAX] > 0                                # speeds use |scale|


def test_non_finite_target_is_refused():
    regs, g = make()
    up(regs, g)
    for bad in (float("nan"), float("inf"), None, True):
        try:
            g.set_target_mm(bad)
        except ValueError:
            continue
        raise AssertionError(f"accepted {bad!r}")
    assert not regs.writes


def test_not_homed_target_is_written_but_refused_by_the_fpga():
    regs, g = make()
    g.enable()                                   # servo on, NOT homed
    g.set_target_mm(10.0)
    assert (G.TARGET, 800) in regs.writes        # the write still feeds the watchdog...
    assert g.position_mm() == 0.0                # ...but the FPGA (here: SimRegs) does not move


def test_homing_disarms_the_watchdog_until_the_next_target():
    regs, g = make()
    g.enable()
    g.set_target_mm(1.0)                         # refused (not homed) but arms the watchdog
    assert regs.mem[G.WDOG_TIMEOUT] == 10_000_000
    g.home_here(0.0)
    assert regs.mem[G.WDOG_TIMEOUT] == 0         # homing can take its time
    g.set_target_mm(2.0)
    assert regs.mem[G.WDOG_TIMEOUT] == 10_000_000


def test_pause_holds_position_and_keeps_homing():
    regs, g = make()
    up(regs, g)
    g.set_target_mm(1.0)
    g.pause()
    assert regs.mem[G.WDOG_TIMEOUT] == 0 and (G.STOP, 1) in regs.writes
    assert regs.mem[G.CONTROL] & G.C_SERVO_ON and g.ready()   # still on, still homed
    g.resume()
    g.set_target_mm(2.0)                                       # loop running again
    assert regs.mem[G.WDOG_TIMEOUT] == 10_000_000


def test_disable_turns_the_servo_off_and_loses_homing():
    regs, g = make()
    up(regs, g)
    g.set_target_mm(1.0)                         # watchdog armed
    g.disable(settle_s=0.0)
    assert regs.mem[G.WDOG_TIMEOUT] == 0         # shutdown must not trip it
    assert not regs.mem[G.CONTROL] & G.C_SERVO_ON and not g.status()["homed"]


def test_faults_are_reported():
    regs, g = make()
    up(regs, g)
    regs.extra_status = G.S["F_LIMIT"]
    assert g.faults() == ["F_LIMIT"] and not g.ready()


if __name__ == "__main__":
    tests = [(k, v) for k, v in sorted(globals().items()) if k.startswith("test_")]
    for name, fn in tests:
        fn()
        print("ok  ", name)
    print(f"{len(tests)} tests passed")
