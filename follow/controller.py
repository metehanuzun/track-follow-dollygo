"""Pan controller: turns the Dolly GO in place so the speaker stays centred.

Geometry is computed from positions, not from the picture: the camera's
position and yaw and the speaker's position, all in the Track frame (metres,
degrees counter-clockwise from +x).

Behaviour, like a camera operator:
  * hold still while the speaker is inside the hold zone (a share of the
    frame, never smaller than the tag's position jitter seen from there),
  * once the speaker leaves it, turn until they are centred again,
  * feed-forward the speaker's own angular speed while catching up (never
    past them: that is what overshoots when they stop),
  * optionally keep the aim inside the scene (pan limits),
  * limit rate and acceleration.

Same algorithm and tuning as the Track daemon's Dolly GO module
(sonixpace_dolly/service.py).
"""

from __future__ import annotations

import math
from dataclasses import dataclass


def wrap_deg(a: float) -> float:
    """Wrap an angle to (-180, 180]."""
    a = math.fmod(a + 180.0, 360.0)
    if a <= 0:
        a += 360.0
    return a - 180.0


def bearing_deg(fx: float, fy: float, tx: float, ty: float) -> float:
    return math.degrees(math.atan2(ty - fy, tx - fx))


@dataclass
class PanParams:
    # tuned 2026-12-29 after the first live runs (close-range crossings
    # overshot): RMS 15.2 -> 6.6 deg in simulation
    hfov_deg: float = 40.0          # camera horizontal field of view
    hold_pct: float = 6.0           # hold zone, % of the frame width
    jitter_m: float = 0.08          # tag position jitter the hold zone must ride out
    stop_deg: float = 1.0           # stop turning when |err| < stop_deg ...
    settle_dps: float = 3.0         # ... and the speaker moves slower than this (deg/s)
    kp: float = 1.8                 # deg/s of turn per deg of error
    use_feedforward: bool = True    # add the speaker's own angular speed while catching up
    lead_s: float = 0.0             # aim this far ahead
    max_rate_dps: float = 80.0      # rate limit of the commanded turn
    max_accel_dps2: float = 200.0   # acceleration limit
    vel_tau_s: float = 0.25         # smoothing of the speaker velocity estimate
    lost_after_s: float = 1.0       # no position for this long: stop


@dataclass
class PanOutput:
    rate_dps: float      # commanded turn rate, + = counter-clockwise
    err_deg: float       # error used
    tracking: bool       # outside the hold zone and turning


class PanController:
    def __init__(self, p: PanParams) -> None:
        self.p = p
        self._tracking = False
        self._rate = 0.0
        self._last_pos: tuple[float, float, float] | None = None  # t, x, y
        self._vel_ref: tuple[float, float, float] | None = None
        self._vx = 0.0
        self._vy = 0.0
        self.hold_used: float | None = None

    def observe(self, t: float, x: float, y: float) -> None:
        """A new speaker position (Track frame) taken at time t."""
        if self._last_pos is None:
            self._vel_ref = (t, x, y)
        else:
            t0, x0, y0 = self._vel_ref
            dt = t - t0
            if dt >= 0.1:  # difference over >= 100 ms keeps UWB noise down
                a = min(1.0, dt / self.p.vel_tau_s)
                self._vx += a * ((x - x0) / dt - self._vx)
                self._vy += a * ((y - y0) / dt - self._vy)
                self._vel_ref = (t, x, y)
        self._last_pos = (t, x, y)

    def step(self, now: float, dt: float, cam_x: float, cam_y: float, cam_yaw_deg: float,
             pan: "tuple[float, float, float] | None" = None) -> PanOutput:
        """`pan` = (ref, lo, hi): aim only between ref+lo and ref+hi degrees."""
        p = self.p
        if self._last_pos is None or now - self._last_pos[0] > p.lost_after_s:
            self._tracking = False
            self._rate = self._ramp(0.0, dt)
            return PanOutput(self._rate, 0.0, False)

        t0, x, y = self._last_pos
        ahead = (now - t0) + p.lead_s
        px, py = x + self._vx * ahead, y + self._vy * ahead
        err = wrap_deg(bearing_deg(cam_x, cam_y, px, py) - cam_yaw_deg)

        rx, ry = px - cam_x, py - cam_y
        r2 = rx * rx + ry * ry
        dist = math.sqrt(r2)
        ff = math.degrees((rx * self._vy - ry * self._vx) / r2) if r2 > 0.25 else 0.0
        if ff * err < 0:
            ff = 0.0  # only help catch up; past the speaker it would overshoot
        if pan is not None:
            ref, lo, hi = pan
            cam = wrap_deg(cam_yaw_deg - ref)
            want = cam + err
            aim = max(lo, min(hi, want)) if lo <= hi else (lo + hi) / 2
            if aim != want:
                err, ff = aim - cam, 0.0

        self.hold_used = max(p.hold_pct / 100.0 * p.hfov_deg,
                             math.degrees(math.atan2(p.jitter_m, max(dist, 0.3))))
        if not self._tracking and abs(err) > self.hold_used:
            self._tracking = True
        elif self._tracking and abs(err) < p.stop_deg and abs(ff) < p.settle_dps:
            # let go only once centred AND the speaker has (nearly) stopped:
            # a steady walk is followed in one move, not in stop-and-go steps
            self._tracking = False

        target = 0.0
        if self._tracking:
            target = p.kp * err + (ff if p.use_feedforward else 0.0)
            target = max(-p.max_rate_dps, min(p.max_rate_dps, target))
        self._rate = self._ramp(target, dt)
        return PanOutput(self._rate, err, self._tracking)

    def _ramp(self, target: float, dt: float) -> float:
        dv = self.p.max_accel_dps2 * dt
        return self._rate + max(-dv, min(dv, target - self._rate))
