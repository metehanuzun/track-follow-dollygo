"""First-day measurements on the real Dolly GO; writes calib.json.

    python -m follow.calibrate [--name "Dolly GO"] [--mac ..] [--replace-path]

Place the dolly on the floor it will run on, with ~30 cm free around it.
It turns in place only (angular), each turn followed by the same turn back.
Ctrl+C stops it.

Measures:
  1. turn rate at angular = 0.1 .. 1.0  -> max_rate_dps, sign, linearity
  2. smallest angular that still turns -> min_cmd
  3. delay from the first command to a heading change (resolution limited by
     the ~4.5 Hz position reports during joystick control)
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

from .dolly import DollyCalib

HERE = Path(__file__).resolve().parent.parent
CALIB = HERE / "calib.json"
RAW = HERE / "calib_raw.json"


def unwrap(prev: float, cur: float) -> float:
    d = (cur - prev + 180.0) % 360.0 - 180.0
    return prev + d


class Rec:
    def __init__(self, dev) -> None:
        self.dev = dev
        self.h = dev.status.dolly_heading_deg

    def heading(self) -> float:
        self.h = unwrap(self.h, self.dev.status.dolly_heading_deg)
        return self.h


SHOW = False


def drive(dev, rec: Rec, u: float, seconds: float) -> list[tuple[float, float]]:
    """angular = u for `seconds`; returns (t, heading) samples."""
    h_start = rec.heading()
    out, t0 = [], time.monotonic()
    while (t := time.monotonic() - t0) < seconds:
        dev.move.joystick(angular=u)
        out.append((t, rec.heading()))
        time.sleep(max(0.0, 0.1 - (time.monotonic() - t0 - t)))
    dev.move.stop()
    if SHOW:
        print(f"    sent: move.joystick(angular={u:+.2f}) x{len(out)} over {seconds:.1f} s, then move.stop()"
              f"   heading {h_start:7.1f} -> {rec.heading():7.1f} deg")
    return out


def slope(samples, t_from: float) -> float:
    pts = [(t, h) for t, h in samples if t >= t_from]
    if len(pts) < 3:
        return float("nan")
    n = len(pts)
    mt = sum(t for t, _ in pts) / n
    mh = sum(h for _, h in pts) / n
    num = sum((t - mt) * (h - mh) for t, h in pts)
    den = sum((t - mt) ** 2 for t, _ in pts)
    return num / den


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="follow.calibrate")
    ap.add_argument("--name", default="Dolly GO")
    ap.add_argument("--mac")
    ap.add_argument("--replace-path", action="store_true",
                    help="allow replacing the dolly's path (deletes its stored poses)")
    ap.add_argument("--show", action="store_true", help="print every command sent to the dolly")
    a = ap.parse_args(argv)
    global SHOW
    SHOW = a.show

    import edelkrone

    raw: dict = {"sdk": edelkrone.__version__}
    with edelkrone.connect(name=a.name, mac=a.mac) as dev:
        print(dev.info.to_json())
        raw["info"] = json.loads(dev.info.to_json())
        if dev.status.dolly_heading_deg is None:
            print("dolly_heading_deg is null: update the firmware to 0.8+ in the edelkrone app")
            return 2
        if dev.path.kind is not edelkrone.PathKind.INSTANT:
            if not a.replace_path:
                print(f"path is {dev.path.kind}; rerun with --replace-path to make an INSTANT "
                      "path (this deletes the dolly's stored poses)")
                return 2
            dev.path.make_instant(replace=True)
        rec = Rec(dev)
        try:
            # 1. rate vs command
            rates = {}
            for u in (0.1, 0.2, 0.4, 0.7, 1.0):
                secs = 2.0 if u < 0.5 else 1.2
                fwd = drive(dev, rec, +u, secs)
                time.sleep(0.8)
                back = drive(dev, rec, -u, secs)
                time.sleep(0.8)
                r = (slope(fwd, 0.5) - slope(back, 0.5)) / 2
                rates[u] = r
                print(f"angular {u:.1f}: {r:+7.1f} deg/s  (fwd {slope(fwd, 0.5):+.1f}, back {slope(back, 0.5):+.1f})")
                raw.setdefault("rate", []).append({"u": u, "fwd": fwd, "back": back})
            sign = 1 if rates[1.0] > 0 else -1
            # least squares through the origin, linear region only: the turn
            # saturates near 100 deg/s above ~0.5 (measured 2026-12-29)
            lin = {u: r for u, r in rates.items() if u <= 0.4}
            k = sum(u * abs(r) for u, r in lin.items()) / sum(u * u for u in lin)
            print(f"-> max_rate_dps ~ {k:.1f}, sign {sign:+d}")

            # 2. start threshold
            min_cmd = None
            for i in range(1, 21):
                u = i * 0.01
                h0 = rec.heading()
                s = drive(dev, rec, u, 1.0)
                moved = abs(s[-1][1] - h0)
                if moved > 0.5:
                    min_cmd = u
                    drive(dev, rec, -u, 1.0)
                    break
            print(f"-> min_cmd = {min_cmd}")

            # 3. delay to first heading change
            time.sleep(1.0)
            h0 = rec.heading()
            s = drive(dev, rec, 0.4, 1.5)
            delay = next((t for t, h in s if abs(h - h0) > 0.3), None)
            drive(dev, rec, -0.4, 1.5)
            print(f"-> first heading change after {delay} s (report period ~0.22 s)")
            raw["delay_s"] = delay
        finally:
            dev.move.stop()

    # camera_side needs no measurement: the start-up alignment in follow.run
    # (aim at the speaker, press Enter) absorbs any mounting angle
    calib = DollyCalib(max_rate_dps=round(k, 1), sign=sign, min_cmd=min_cmd or 0.05)
    calib.save(CALIB)
    RAW.write_text(json.dumps(raw, indent=1))
    print(f"saved {CALIB} and {RAW}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
