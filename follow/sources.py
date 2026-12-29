"""Speaker positions: live from the Track daemon (/ws/live), or a scripted walk."""

from __future__ import annotations

import asyncio
import json
import math
import random
import threading
import time
from collections import deque


class TrackLive:
    """Reads {"type":"pos",...} text messages from ws://host:port/ws/live in a
    background thread. Select the speaker by tag ip and/or channel."""

    def __init__(self, url: str, ip: str | None = None, ch: int | None = None) -> None:
        self.url, self.ip, self.ch = url, ip, ch
        self._q: deque[tuple[float, float, float]] = deque(maxlen=200)
        self.seen: set[tuple[str, int]] = set()
        self._stop = False
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self) -> None:
        asyncio.run(self._loop())

    async def _loop(self) -> None:
        import websockets

        while not self._stop:
            try:
                async with websockets.connect(self.url, max_size=None) as ws:
                    async for msg in ws:
                        if isinstance(msg, bytes):
                            continue  # audio frames
                        m = json.loads(msg)
                        if m.get("type") != "pos":
                            continue
                        self.seen.add((m["ip"], m["ch"]))
                        if self.ip and m["ip"] != self.ip:
                            continue
                        if self.ch is not None and m["ch"] != self.ch:
                            continue
                        self._q.append((time.monotonic(), m["x"], m["y"]))
            except Exception as e:  # reconnect
                print(f"[track] {e!r}; reconnecting")
                await asyncio.sleep(1.0)

    def poll(self, now: float) -> list[tuple[float, float, float]]:
        out = []
        while self._q:
            out.append(self._q.popleft())
        return out

    def close(self) -> None:
        self._stop = True


class RealtimeWalk:
    """A ScriptedWalk played in wall-clock time, for driving the real dolly
    with a virtual speaker."""

    def __init__(self, walk: "ScriptedWalk") -> None:
        self.walk = walk
        self.t0 = time.monotonic()
        self.seen = {("virtual", 0)}

    def sim_t(self, now: float) -> float:
        return now - self.t0

    def done(self, now: float) -> bool:
        return self.sim_t(now) >= self.walk.duration

    def truth(self, now: float) -> tuple[float, float]:
        return self.walk.truth(self.sim_t(now))

    def poll(self, now: float) -> list[tuple[float, float, float]]:
        return [(now, x, y) for (_, x, y) in self.walk.poll(self.sim_t(now))]

    def close(self) -> None:
        pass


class ScriptedWalk:
    """A speaker on a stage in front of the camera. Positions arrive at `rate_hz`
    with UWB noise and a delivery latency, as from Track.

    Waypoints: (x, y, speed m/s, pause s after arriving)."""

    STAGE = [
        (0.0, 5.0, 0.0, 3.0),
        (2.0, 5.0, 0.6, 2.0),    # slow step to the right
        (2.3, 4.6, 0.3, 4.0),    # small shuffle
        (-2.5, 5.2, 1.2, 2.0),   # brisk walk across
        (-3.0, 3.5, 0.8, 3.0),   # towards the audience, left
        (3.0, 3.5, 1.4, 2.0),    # fast cross, close
        (0.0, 5.0, 0.8, 3.0),
    ]

    def __init__(self, waypoints=None, rate_hz: float = 20.0, noise_m: float = 0.05,
                 latency_s: float = 0.10, seed: int = 2) -> None:
        self.wp = list(waypoints or self.STAGE)
        self.dt = 1.0 / rate_hz
        self.noise, self.latency = noise_m, latency_s
        self._rng = random.Random(seed)
        self._next = 0.0
        self.track = self._build()
        self.duration = self.track[-1][0]

    def _build(self, step: float = 0.01):
        x, y = self.wp[0][0], self.wp[0][1]
        t, out = 0.0, [(0.0, x, y)]
        pause = self.wp[0][3]
        for tx, ty, v, p in [(None, None, None, pause)] + self.wp[1:]:
            if tx is not None:
                d = math.hypot(tx - x, ty - y)
                n = max(1, int(d / v / step))
                for i in range(1, n + 1):
                    t += step
                    out.append((t, x + (tx - x) * i / n, y + (ty - y) * i / n))
                x, y = tx, ty
            for _ in range(int(p / step)):
                t += step
                out.append((t, x, y))
        return out

    def truth(self, t: float) -> tuple[float, float]:
        i = min(len(self.track) - 1, max(0, int(t / 0.01)))
        return self.track[i][1], self.track[i][2]

    def poll(self, now: float) -> list[tuple[float, float, float]]:
        """Measurements taken at now - latency, delivered at now."""
        out = []
        while self._next <= now - self.latency:
            x, y = self.truth(self._next)
            out.append((now, x + self._rng.gauss(0, self.noise), y + self._rng.gauss(0, self.noise)))
            self._next += self.dt
        return out
