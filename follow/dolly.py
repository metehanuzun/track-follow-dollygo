"""Dolly back ends: the real Dolly GO through the edelkrone SDK, and a simulated one.

Both take a turn rate in deg/s and report the dolly heading in degrees as the
dolly's odometry gives it. Conversion to the joystick's -1..1 uses the
calibration (calib.json from calibrate.py).
"""

from __future__ import annotations

import json
import math
import random
from collections import deque
from dataclasses import asdict, dataclass
from pathlib import Path


@dataclass
class DollyCalib:
    max_rate_dps: float = 90.0   # turn rate at angular = 1.0 (MEASURE)
    sign: int = 1                # +1 if angular > 0 turns counter-clockwise (MEASURE)
    min_cmd: float = 0.04        # smallest |angular| that still moves (MEASURE)
    camera_side: int = 1         # camera looks at heading + side*90 deg (CHECK)

    @staticmethod
    def load(path: Path) -> "DollyCalib":
        if path.exists():
            return DollyCalib(**json.loads(path.read_text()))
        return DollyCalib()

    def save(self, path: Path) -> None:
        path.write_text(json.dumps(asdict(self), indent=2))

    def to_cmd(self, rate_dps: float) -> float:
        u = self.sign * rate_dps / self.max_rate_dps
        if abs(u) < 1e-4:
            return 0.0
        if abs(u) < self.min_cmd:
            # below the start threshold the dolly does not move: send the
            # threshold only when it is more than half of it, else nothing
            return math.copysign(self.min_cmd, u) if abs(u) > self.min_cmd / 2 else 0.0
        return max(-1.0, min(1.0, u))


class SimDolly:
    """Turns in place with a command delay, a motor lag, a start threshold and
    heading reports at ~4.5 Hz, as the SDK describes for joystick control."""

    def __init__(self, calib: DollyCalib, heading_deg: float = 0.0,
                 cmd_delay_s: float = 0.12, motor_tau_s: float = 0.15,
                 report_hz: float = 4.5, seed: int = 1) -> None:
        self.calib = calib
        self.true_heading = heading_deg
        self._rate = 0.0
        self._u = 0.0
        self._queue: deque[tuple[float, float]] = deque()
        self.cmd_delay_s = cmd_delay_s
        self.motor_tau_s = motor_tau_s
        self._report_dt = 1.0 / report_hz
        self._next_report = 0.0
        self._reported = heading_deg
        self._rng = random.Random(seed)
        self.t = 0.0

    def command(self, rate_dps: float) -> float:
        u = self.calib.to_cmd(rate_dps)
        self._queue.append((self.t + self.cmd_delay_s, u))
        return u

    def advance(self, dt: float) -> None:
        self.t += dt
        while self._queue and self._queue[0][0] <= self.t:
            self._u = self._queue.popleft()[1]
        u = self._u
        moving = abs(u) >= self.calib.min_cmd
        want = (u * self.calib.max_rate_dps * self.calib.sign) if moving else 0.0
        self._rate += (want - self._rate) * min(1.0, dt / self.motor_tau_s)
        self.true_heading += self._rate * dt
        if self.t >= self._next_report:
            self._next_report = self.t + self._report_dt
            self._reported = self.true_heading + self._rng.gauss(0, 0.1)

    @property
    def heading_deg(self) -> float:
        return self._reported

    def stop(self) -> None:
        self._queue.clear()
        self._u = 0.0


class RealDolly:
    """A Dolly GO on its own, on an INSTANT path, driven with angular only."""

    def __init__(self, calib: DollyCalib, name: str = "Dolly GO", mac: str | None = None,
                 replace_path: bool = False) -> None:
        import edelkrone

        self.calib = calib
        self._ek = edelkrone
        self.device = edelkrone.connect(name=name, mac=mac)
        st = self.device.status
        if st.dolly_heading_deg is None:
            self.device.disconnect()
            raise RuntimeError("dolly_heading_deg is null: update the Dolly GO firmware "
                               "to 0.8 or later with the edelkrone app")
        if self.device.path.kind is not edelkrone.PathKind.INSTANT:
            # a new path deletes the dolly's stored poses: only with consent
            self.device.path.make_instant(replace=replace_path)

    def command(self, rate_dps: float) -> float:
        u = self.calib.to_cmd(rate_dps)
        self.device.move.joystick(angular=u)  # returns with a fresh reading
        return u

    @property
    def heading_deg(self) -> float:
        return float(self.device.status.dolly_heading_deg)

    def stop(self) -> None:
        self.device.move.stop()

    def close(self) -> None:
        try:
            self.device.move.stop()
        finally:
            self.device.disconnect()
