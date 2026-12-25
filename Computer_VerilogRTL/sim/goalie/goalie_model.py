"""
goalie_model.py -- reference model of goalie_strategy.v (integer, bit-exact)
==========================================================================

What the FPGA strategy does once per camera frame (on trk_valid), written so
that Python and Verilog give the SAME numbers: everything is an integer in
the tracker's own units, divisions truncate toward zero like the Verilog
divider, shifts floor like Verilog >>>.

Units
  positions        camera px x 16   (tracker trk_x / trk_y / pred_y)
  velocities       px/frame x 256   (trk_vx / trk_vy)   -- not used yet
  rod_x, goal_x    camera px x 16   (registers hold whole px; x16 inside)

Modes (what the centre man should do), highest priority first
  HOLD       not armed: stand at the goal centre. The strategy still runs, so
             the display can show what it WOULD do.
  CENTER     no ball (SEARCHING) for lost_frames frames: go to the goal centre
  LOST       no ball, but only for a few frames: keep the last target
  INTERCEPT  a shot is coming (pred_valid, k >= 2): move from the shadow
             point toward the predicted crossing, by a weight that grows with
             the tracker's confidence k:  k=2 -> 1/4, 3 -> 1/2, 4 -> 3/4, >=5 -> 1
  SHADOW     ball on the table, no shot: stand on the line from the ball to
             the goal centre, where it crosses the goalie rod. That already
             covers most of the goal before a shot is even taken.

Then: clamp to goal centre +/- clamp, and (optional) limit how far the target
may move in one frame.
"""

HOLD, CENTER, LOST, SHADOW, INTERCEPT = 0, 1, 2, 3, 4
MODE_NAMES = {HOLD: "HOLD", CENTER: "CENTER", LOST: "LOST", SHADOW: "SHADOW", INTERCEPT: "INTERCEPT"}


def tdiv(a, b):
    """Signed division truncating toward zero (what the Verilog divider does)."""
    q = abs(a) // abs(b)
    return q if (a >= 0) == (b > 0) else -q


def k_weight(k):
    """Confidence weight in quarters: k = 2, 3, 4, >= 5 -> 1, 2, 3, 4."""
    if k <= 1:
        return 0
    return min(k - 1, 4)


class Params:
    """The strategy registers (defaults = the simulated table, right goalie)."""
    def __init__(self, **kw):
        self.goal_y = 191          # px: goal centre (measure from a snapshot)
        self.goal_x = 585          # px: goal line x (ball-centre end wall 578 + ball radius)
        self.rod_x = 555           # px: defended rod (TRK_ROD)
        self.clamp = 32            # px: centre man allowed goal_y +/- clamp (86 mm ~ 32 px)
        self.lost_frames = 30      # frames of SEARCHING before going to the centre
        self.max_step = 0          # px x 16 per frame, 0 = no limit
        self.use_pred = True       # False: SHADOW only (for comparison)
        self.use_shadow = True     # False: centre when no shot (for comparison)
        for k, v in kw.items():
            if not hasattr(self, k):
                raise KeyError(k)
            setattr(self, k, v)


class Strategy:
    """One instance = one goalie_strategy.v. Call step() once per trk_valid."""
    def __init__(self, p):
        self.p = p
        self.target = p.goal_y * 16          # reset: goal centre
        self.lost = 0
        self.mode = HOLD
        self.shadow = self.target

    def shadow_point(self, x16, y16):
        p = self.p
        gx, gy, rx = p.goal_x * 16, p.goal_y * 16, p.rod_x * 16
        if x16 >= rx or gx - rx <= 0:        # ball level with / behind the rod: stand at its y
            return y16
        num = (y16 - gy) * (gx - rx)         # line ball -> goal centre, evaluated at the rod
        den = gx - x16
        return gy + tdiv(num, den)

    def step(self, armed, state, x16, y16, pred_valid, pred_y16, k):
        p = self.p
        gy = p.goal_y * 16
        if state == 0:
            self.lost = min(self.lost + 1, 255)
        else:
            self.lost = 0

        if state == 0:
            if self.lost >= p.lost_frames:
                mode, want = CENTER, gy
            else:
                mode, want = LOST, self.target
        else:
            sh = self.shadow_point(x16, y16) if p.use_shadow else gy
            self.shadow = sh
            w = k_weight(k)
            if p.use_pred and pred_valid and w > 0:
                mode = INTERCEPT
                want = sh + (((pred_y16 - sh) * w) >> 2)
            else:
                mode, want = SHADOW, sh
        if not armed:
            mode, want = HOLD, gy

        lo, hi = gy - p.clamp * 16, gy + p.clamp * 16
        want = max(lo, min(hi, want))
        if p.max_step:
            d = want - self.target
            d = max(-p.max_step, min(p.max_step, d))
            want = self.target + d
        want = 0 if want < 0 else want & 0x3FFF      # 14-bit output, as in the Verilog
        self.target = want
        self.mode = mode
        return want, mode
