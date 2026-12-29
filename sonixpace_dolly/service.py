"""edelkrone Dolly GO as a Track device: a camera that keeps a tag in frame.

Optional: needs the ``edelkrone`` package (Python SDK, Bluetooth LE). Without
it the daemon runs as before and the GUI shows the dolly as unavailable.

Placement, after the anchors are surveyed: the dolly stands on the line
between two anchors A and B, ``dist_m`` from A, with its driving axis along
A->B and the camera looking across that line into the room (towards the other
anchors). "Placed" stores the dolly heading at that moment; from then on the
camera yaw in the Track frame is

    yaw = dir0 + trim + hand * (heading - heading_ref)

``hand`` is +1 when the dolly's heading turns the same way as the Track map
(counter-clockwise seen from above); the jog buttons show it: "left" must turn
the camera left.

Following turns the dolly in place (INSTANT path, ``angular`` only): a hold
zone in the middle of the frame, then P + feed-forward of the tag's angular
speed, rate and acceleration limited. All Bluetooth calls run on one thread.
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from collections import deque
from dataclasses import asdict, dataclass

TICK_S = 0.1
JITTER_M = 0.08             # tag position jitter the hold zone must ride out (metres)
# No automatic "runaway" stop: the yaw comes from the dolly's own heading, so a
# wrong `hand` makes the estimate converge while the camera turns away; nothing
# here can see it. The jog check ("left" must turn left) is the guard.
TRACE_PATH = "~/.sonixpace_dolly_trace.csv"   # every follow tick of the last run

# measured on the unit 2026-12-29 (firmware 0.8): ~170 deg/s per unit of
# angular up to 0.4, saturating near 100 deg/s; positive angular lowers the
# heading; even 0.01 turns it
RATE_PER_UNIT = 170.0
ANGULAR_SIGN = -1
MIN_CMD = 0.01


def wrap(a: float) -> float:
    a = math.fmod(a + 180.0, 360.0)
    if a <= 0:
        a += 360.0
    return a - 180.0


def bearing(fx: float, fy: float, tx: float, ty: float) -> float:
    return math.degrees(math.atan2(ty - fy, tx - fx))


class PanController:
    """Hold zone (hold_pct of the frame, at least the tag's jitter angle), then P + feed-forward; lets go only when centred and
    the tag has (nearly) stopped, so a steady walk is one move, not stop-and-go."""

    # tuned 2026-12-29 on a close-range (1.5 m) crossing in simulation, after the
    # first live run overshot: RMS 15.2 -> 6.6 deg, error after a stop 21.7 -> 12.4 deg
    def __init__(self, hfov: float, hold_pct: float = 6.0) -> None:
        self.hfov = hfov
        self.hold_pct, self.stop_deg, self.settle_dps = hold_pct, 1.0, 3.0
        self.hold_used = self.dist = None
        self.kp, self.lead_s = 1.8, 0.0
        self.max_rate, self.max_accel, self.vel_tau = 80.0, 200.0, 0.25
        self.lost_after = 1.0
        self.tracking = False
        self.rate = 0.0
        self.last: tuple[float, float, float] | None = None
        self.ref: tuple[float, float, float] | None = None
        self.vx = self.vy = 0.0

    def observe(self, t: float, x: float, y: float) -> None:
        if self.last is None:
            self.ref = (t, x, y)
        else:
            t0, x0, y0 = self.ref
            dt = t - t0
            if dt >= 0.1:
                a = min(1.0, dt / self.vel_tau)
                self.vx += a * ((x - x0) / dt - self.vx)
                self.vy += a * ((y - y0) / dt - self.vy)
                self.ref = (t, x, y)
        self.last = (t, x, y)

    def step(self, now: float, dt: float, cx: float, cy: float, yaw: float,
             pan: "tuple[float, float, float] | None" = None) -> tuple[float, float | None]:
        """`pan` = (dir0, lo, hi): the camera may only aim between dir0+lo and
        dir0+hi (the scene, less half the field of view on each side)."""
        if self.last is None or now - self.last[0] > self.lost_after:
            self.tracking = False
            return self._ramp(0.0, dt), None
        t0, x, y = self.last
        ahead = (now - t0) + self.lead_s
        px, py = x + self.vx * ahead, y + self.vy * ahead
        err = wrap(bearing(cx, cy, px, py) - yaw)
        rx, ry = px - cx, py - cy
        r2 = rx * rx + ry * ry
        self.dist = math.sqrt(r2)
        ff = math.degrees((rx * self.vy - ry * self.vx) / r2) if r2 > 0.25 else 0.0
        if ff * err < 0:
            ff = 0.0   # feed-forward only helps catch up; past the tag it would overshoot
        if pan is not None:
            dir0, lo, hi = pan
            cam = wrap(yaw - dir0)
            want = cam + err
            aim = max(lo, min(hi, want)) if lo <= hi else (lo + hi) / 2
            if aim != want:                 # the tag is past the edge of the scene
                err, ff = aim - cam, 0.0
        # hold zone: a share of the frame, but never inside the tag's own
        # position jitter seen from this distance (closer = larger angle)
        self.hold_used = max(self.hold_pct / 100.0 * self.hfov,
                             math.degrees(math.atan2(JITTER_M, max(self.dist, 0.3))))
        if not self.tracking and abs(err) > self.hold_used:
            self.tracking = True
        elif self.tracking and abs(err) < self.stop_deg and abs(ff) < self.settle_dps:
            self.tracking = False
        target = 0.0
        if self.tracking:
            target = max(-self.max_rate, min(self.max_rate, self.kp * err + ff))
        return self._ramp(target, dt), err

    def _ramp(self, target: float, dt: float) -> float:
        dv = self.max_accel * dt
        self.rate += max(-dv, min(dv, target - self.rate))
        return self.rate


@dataclass
class DollyConfig:
    mac: str = ""               # empty: the first "DollyGO" found
    anchor_a: str = ""
    anchor_b: str = ""
    dist_m: float | None = None  # from A along A->B; None = midpoint
    trim_deg: float = 0.0
    hfov: float = 40.0
    hold_pct: float = 6.0       # no turn while the tag is within this % of the frame width of the centre
    hand: int = 1
    target: str = ""


class DollyService:
    def __init__(self, config_path: str | None = None) -> None:
        try:
            import edelkrone  # noqa: F401
            self.available, self.unavailable_reason = True, ""
        except Exception as e:  # SDK not installed
            self.available, self.unavailable_reason = False, f"edelkrone SDK yok ({e.__class__.__name__})"
        self.path = os.path.expanduser(config_path) if config_path else None
        self.cfg = self._load()
        self.lock = threading.Lock()
        self.want_active = False
        self.device = None
        self.info: dict = {}
        self.err = ""
        self.connecting = False
        self.heading: float | None = None   # unwrapped
        self.battery = None
        self.heading_ref: float | None = None
        self.mode = "idle"                 # idle | jog | follow
        self.jog_rate, self.jog_until = 0.0, 0.0
        self.stop_req = False
        self.ctl = PanController(self.cfg.hfov, self.cfg.hold_pct)
        self.last = {"err": None, "rate": 0.0, "cmd": 0.0, "tracking": False}
        self.note = ""
        self.positions: dict[str, dict] = {}
        self._target_xy = None
        self.log: deque[str] = deque(maxlen=30)
        self._trace_f = None
        self._trace_t0 = self._trace_show = 0.0
        self._log_key, self._log_t = None, 0.0
        self._thread = threading.Thread(target=self._run, name="dolly", daemon=True)
        self._thread.start()

    # ---------------------------------------------------------- persistence
    def _load(self) -> DollyConfig:
        try:
            with open(self.path) as f:
                return DollyConfig(**{k: v for k, v in json.load(f).items() if k in DollyConfig.__annotations__})
        except Exception:
            return DollyConfig()

    def _save(self) -> None:
        if not self.path:
            return
        try:
            with open(self.path, "w") as f:
                json.dump(asdict(self.cfg), f, indent=1)
        except OSError:
            pass

    # ---------------------------------------------------------- geometry
    def geometry(self) -> dict | None:
        """Camera position and its yaw at heading_ref, from the two anchors."""
        a, b = self.positions.get(self.cfg.anchor_a), self.positions.get(self.cfg.anchor_b)
        if not a or not b or a is b:
            return None
        dx, dy = b["x"] - a["x"], b["y"] - a["y"]
        length = math.hypot(dx, dy)
        if length < 0.2:
            return None
        ux, uy = dx / length, dy / length
        d = length / 2 if self.cfg.dist_m is None else max(0.0, min(length, self.cfg.dist_m))
        cx, cy = a["x"] + ux * d, a["y"] + uy * d
        # into the room: towards the centroid of the other anchors
        others = [p for k, p in self.positions.items()
                  if p.get("role") == "anchor" and k not in (self.cfg.anchor_a, self.cfg.anchor_b)]
        nx, ny = -uy, ux                                   # left of A->B
        if others:
            mx = sum(p["x"] for p in others) / len(others)
            my = sum(p["y"] for p in others) / len(others)
            if (mx - cx) * nx + (my - cy) * ny < 0:
                nx, ny = -nx, -ny
        dir0 = math.degrees(math.atan2(ny, nx))
        # the scene as seen from the camera: bearings to every anchor (the room's
        # corners) relative to dir0; the camera aims at most half a field of view
        # inside them, so the frame never leaves the scene
        rel = [wrap(bearing(cx, cy, p["x"], p["y"]) - dir0)
               for p in self.positions.values() if p.get("role") == "anchor"
               and math.hypot(p["x"] - cx, p["y"] - cy) > 0.3]
        lo_s, hi_s = (min(rel), max(rel)) if rel else (-90.0, 90.0)
        half = self.cfg.hfov / 2
        return {"x": cx, "y": cy, "ab_m": length, "d_m": d, "dir0": dir0,
                "scene_lo": lo_s, "scene_hi": hi_s, "pan_lo": lo_s + half, "pan_hi": hi_s - half}

    def _frame(self, g: dict | None) -> dict | None:
        """Distance to the tag, frame width there, hold zone in use."""
        t = self.positions.get(self.cfg.target)
        if g is None or t is None:
            return None
        dist = math.hypot(t["x"] - g["x"], t["y"] - g["y"])
        width = 2 * dist * math.tan(math.radians(self.cfg.hfov / 2))
        hold = max(self.cfg.hold_pct / 100 * self.cfg.hfov,
                   math.degrees(math.atan2(JITTER_M, max(dist, 0.3))))
        return {"dist_m": dist, "width_m": width, "hold_deg": hold}

    def yaw(self, g: dict | None) -> float | None:
        if g is None or self.heading_ref is None or self.heading is None:
            return None
        return wrap(g["dir0"] + self.cfg.trim_deg + self.cfg.hand * (self.heading - self.heading_ref))

    # ---------------------------------------------------------- daemon hooks
    def on_snapshot(self, snap: dict) -> dict:
        """Called with every daemon snapshot (10 Hz): take positions, return status."""
        now = time.monotonic()
        pos = {p["uuid"]: p for p in (snap.get("layout") or {}).get("positions") or []}
        with self.lock:
            self.positions = pos
            t = pos.get(self.cfg.target)
            if t is not None:
                xy = (t["x"], t["y"])
                if xy != self._target_xy:
                    self._target_xy = xy
                    self.ctl.observe(now, *xy)
            return self.status()

    def status(self) -> dict:
        g = self.geometry()
        return {
            "available": self.available, "reason": self.unavailable_reason,
            "active": self.want_active, "connected": self.device is not None,
            "connecting": self.connecting, "err": self.err, "info": self.info,
            "battery": self.battery, "heading": self.heading,
            "config": asdict(self.cfg), "geometry": g,
            "placed": self.heading_ref is not None, "yaw": self.yaw(g),
            "mode": self.mode, "last": dict(self.last), "note": self.note,
            "frame": self._frame(g),
            "log": list(self.log),
        }

    def command(self, action: str, body: dict) -> dict:
        with self.lock:
            c = self.cfg
            if action == "activate":
                if not self.available:
                    raise ValueError(self.unavailable_reason)
                self.want_active, self.err = True, ""
            elif action == "deactivate":
                self.want_active = False
                self.mode = "idle"
            elif action == "config":
                for k in ("anchor_a", "anchor_b", "target", "mac"):
                    if k in body:
                        setattr(c, k, str(body[k] or ""))
                if "dist_m" in body:
                    c.dist_m = None if body["dist_m"] in (None, "") else float(body["dist_m"])
                for k in ("trim_deg", "hfov", "hold_pct"):
                    if k in body:
                        setattr(c, k, float(body[k]))
                if "hand" in body:
                    c.hand = -1 if int(body["hand"]) < 0 else 1
                if any(k in body for k in ("anchor_a", "anchor_b", "dist_m")):
                    self.heading_ref = None          # placement changed: place again
                    self.mode = "idle" if self.mode == "follow" else self.mode
                if "target" in body or "hfov" in body or "hold_pct" in body:
                    self.ctl = PanController(c.hfov, c.hold_pct)
                    self._target_xy = None
                self._save()
            elif action == "place":
                if self.heading is None:
                    raise ValueError("dolly bağlı değil")
                if self.geometry() is None:
                    raise ValueError("iki anchor seçin (anchor'lar ölçülmüş olmalı)")
                self.heading_ref = self.heading
                self.note = "yerleştirildi"
            elif action == "aim_target":
                g = self.geometry()
                t = self.positions.get(c.target)
                yaw = self.yaw(g)
                if yaw is None or t is None:
                    raise ValueError("önce yerleştirin ve hedef tag seçin")
                delta = wrap(bearing(g["x"], g["y"], t["x"], t["y"]) - yaw)
                c.trim_deg = round(wrap(c.trim_deg + delta), 2)
                self.note = f"tag'e hizalandı ({delta:+.1f}°)"
                self._save()
            elif action == "jog":
                if self.mode == "follow":
                    raise ValueError("takip açıkken elle döndürülemez")
                r = float(body.get("rate", 0))
                self.jog_rate, self.jog_until = r, time.monotonic() + 0.4
                self.mode = "jog" if r else "idle"
            elif action == "follow":
                if not body.get("on"):
                    self.mode, self.stop_req = "idle", True
                else:
                    if self.heading_ref is None or not c.target or self.device is None:
                        raise ValueError("bağlanın, yerleştirin ve hedef tag seçin")
                    self.ctl = PanController(c.hfov, c.hold_pct)
                    t = self.positions.get(c.target)
                    if t is not None:
                        self.ctl.observe(time.monotonic(), t["x"], t["y"])
                    self.mode, self.note = "follow", ""
                    self._trace_start()
            elif action == "stop":
                self.mode, self.stop_req = "idle", True
            else:
                raise KeyError(action)
            return self.status()

    # ---------------------------------------------------------- Bluetooth thread
    def _run(self) -> None:
        while True:
            t0 = time.monotonic()
            try:
                if self.want_active and self.device is None:
                    self._connect()
                elif not self.want_active and self.device is not None:
                    self._disconnect()
                elif self.device is not None:
                    self._tick(t0)
            except Exception as e:
                self.err = repr(e)
                self._log(f"hata: {e!r}")
                with self.lock:
                    self.mode = "idle"
                self._disconnect()
                time.sleep(2.0)
            time.sleep(max(0.0, TICK_S - (time.monotonic() - t0)))

    def _connect(self) -> None:
        import edelkrone

        self.connecting = True
        try:
            mac = self.cfg.mac or None
            self._log(f"connect({'mac=' + mac if mac else 'name=DollyGO'})")
            dev = edelkrone.connect(name=None if mac else "DollyGO", mac=mac)
            if dev.status.dolly_heading_deg is None:
                dev.disconnect()
                raise RuntimeError("dolly_heading_deg yok: firmware 0.8+ gerekli")
            if dev.path.kind is not edelkrone.PathKind.INSTANT:
                raise RuntimeError(f"dolly yolu {dev.path.kind}: edelkrone uygulamasında FREE yapın")
            info = json.loads(dev.info.to_json())
            with self.lock:
                self.device, self.info, self.err = dev, info, ""
                if not self.cfg.mac:
                    self.cfg.mac = info.get("mac", "")
                    self._save()
                self.heading = None
            self._log("bağlandı")
        finally:
            self.connecting = False

    def _disconnect(self) -> None:
        dev, self.device = self.device, None
        self.heading = None
        self.heading_ref = None
        if dev is not None:
            try:
                dev.move.stop(settle=0)
                self._log("move.stop()")
            except Exception:
                pass
            try:
                dev.disconnect()
            except Exception:
                pass
            self._log("bağlantı kapatıldı")

    def _send(self, rate_dps: float) -> float:
        u = ANGULAR_SIGN * rate_dps / RATE_PER_UNIT
        if abs(u) < MIN_CMD / 2:
            u = 0.0
        elif abs(u) < MIN_CMD:
            u = math.copysign(MIN_CMD, u)
        u = max(-1.0, min(1.0, u))
        self.device.move.joystick(angular=u)
        self._log(f"move.joystick(angular={u:+.3f})", key=round(u, 2))
        return u

    def _tick(self, now: float) -> None:
        st = self.device.status
        raw = st.dolly_heading_deg
        if raw is not None:
            self.heading = raw if self.heading is None else self.heading + wrap(raw - self.heading)
        self.battery = st.battery_percent
        with self.lock:
            if self.stop_req:
                self.stop_req, self.mode = False, "idle"
                self.device.move.stop()
                self._log("move.stop()")
                self.last.update(rate=0.0, cmd=0.0, tracking=False, err=None)
                return
            mode = self.mode
            if mode == "jog" and now > self.jog_until:
                mode = self.mode = "idle"
            err = None
            if mode == "follow":
                g = self.geometry()
                yaw = self.yaw(g)
                if yaw is None:
                    mode = self.mode = "idle"
                    rate = 0.0
                else:
                    rate, err = self.ctl.step(now, TICK_S, g["x"], g["y"], yaw,
                                              (g["dir0"], g["pan_lo"], g["pan_hi"]))   # scene limits: Track angles, like yaw
                    rate *= self.cfg.hand          # Track-frame turn -> heading turn
                    self._trace(now, g, yaw, err, rate)
            elif mode == "jog":
                rate = self.jog_rate * self.cfg.hand
            else:
                rate = 0.0
            tracking = self.ctl.tracking if mode == "follow" else False
        if mode == "idle" and self.last["cmd"] == 0.0:
            return  # nothing to send; the SDK keeps polling the heading
        u = self._send(rate)
        self.last.update(err=err, rate=rate, cmd=u, tracking=tracking)

    def _trace_start(self) -> None:
        try:
            if self._trace_f:
                self._trace_f.close()
            self._trace_f = open(os.path.expanduser(TRACE_PATH), "w", buffering=1)
            self._trace_f.write("t,target_x,target_y,cam_x,cam_y,yaw_deg,bearing_deg,err_deg,"
                                "heading_deg,rate_dps,hand,trim_deg\n")
        except OSError:
            self._trace_f = None
        self._trace_t0 = time.monotonic()
        self._trace_show = 0.0

    def _trace(self, now: float, g: dict, yaw: float, err, rate: float) -> None:
        t = self.positions.get(self.cfg.target) or {}
        tx, ty = t.get("x"), t.get("y")
        b = bearing(g["x"], g["y"], tx, ty) if tx is not None else None
        if self._trace_f:
            self._trace_f.write(f"{now - self._trace_t0:.2f},{tx},{ty},{g['x']:.3f},{g['y']:.3f},{yaw:.2f},"
                                f"{'' if b is None else f'{b:.2f}'},{'' if err is None else f'{err:.2f}'},"
                                f"{self.heading:.2f},{rate:.2f},{self.cfg.hand},{self.cfg.trim_deg}\n")
        if now >= self._trace_show:
            self._trace_show = now + 0.5
            self.log.appendleft(f"{time.strftime('%H:%M:%S')}  sapma {'–' if err is None else f'{err:+.1f}'}° · "
                                f"kamera {yaw:.0f}° · tag {'–' if b is None else f'{b:.0f}'}° · dolly {self.heading:.0f}°")

    def _log(self, text: str, key=None) -> None:
        now = time.monotonic()
        if key is not None and key == self._log_key and now - self._log_t < 1.0:
            return
        self._log_key, self._log_t = key, now
        self.log.appendleft(f"{time.strftime('%H:%M:%S')}  {text}")

    def close(self) -> None:
        self.want_active = False
        self._disconnect()
