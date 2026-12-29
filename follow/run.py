"""Keep a Track-tagged speaker centred with a Dolly GO turning in place.

Simulation (no hardware), with a metrics report and a plot:
    python -m follow.run sim [--no-ff] [--lead 0.25] [--plot out.png]

Live (Track daemon + Dolly GO):
    python -m follow.run live --track ws://127.0.0.1:8088/ws/live --ip <tag-ip> \
        --camera 0,0 [--hfov 44]

Live, Track only (no dolly; prints the error the camera would see):
    python -m follow.run live --track ... --ip ... --no-dolly

Ctrl+C stops the dolly at once (and the SDK stops a joystick by itself 1.6 s
after the last command if the program dies).
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
import time
from pathlib import Path

from .controller import PanController, PanParams, bearing_deg, wrap_deg
from .dolly import DollyCalib, RealDolly, SimDolly
from .sources import RealtimeWalk, ScriptedWalk, TrackLive

HERE = Path(__file__).resolve().parent.parent
CALIB = HERE / "calib.json"


def params_from(a) -> PanParams:
    return PanParams(hfov_deg=a.hfov, hold_pct=a.hold_pct, kp=a.kp,
                     use_feedforward=not a.no_ff, lead_s=a.lead,
                     max_rate_dps=a.max_rate, max_accel_dps2=a.max_accel)


def metrics(rows, hfov: float) -> dict:
    errs = [abs(r["true_err"]) for r in rows]
    n = len(errs)
    half = hfov / 2
    starts = sum(1 for a, b in zip(rows, rows[1:]) if b["cmd"] != 0 and a["cmd"] == 0)
    reversals = sum(1 for a, b in zip(rows, rows[1:]) if a["cmd"] * b["cmd"] < 0)
    return {
        "in_frame_%": 100 * sum(e < half for e in errs) / n,
        "in_safe_zone_%": 100 * sum(e < 0.8 * half for e in errs) / n,   # head not cut
        "rms_err_deg": math.sqrt(sum(e * e for e in errs) / n),
        "max_err_deg": max(errs),
        "move_starts": starts,
        "reversals": reversals,
    }


def run_sim(a) -> int:
    calib = DollyCalib.load(CALIB)
    walk = ScriptedWalk(noise_m=a.noise, latency_s=a.track_latency)
    cam_x, cam_y = 0.0, 0.0
    dolly = SimDolly(calib, heading_deg=0.0)
    # alignment as on the set: the camera starts aimed at the speaker
    x0, y0 = walk.truth(0.0)
    offset = bearing_deg(cam_x, cam_y, x0, y0) - (dolly.heading_deg + calib.camera_side * 90)
    ctl = PanController(params_from(a))
    rows, t, ctrl_dt, phys_dt = [], 0.0, 0.1, 0.01
    while t < walk.duration:
        for (tm, x, y) in walk.poll(t):
            ctl.observe(tm, x, y)
        yaw = dolly.heading_deg + calib.camera_side * 90 + offset
        out = ctl.step(t, ctrl_dt, cam_x, cam_y, yaw)
        cmd = dolly.command(out.rate_dps)
        for _ in range(int(ctrl_dt / phys_dt)):
            dolly.advance(phys_dt)
        t += ctrl_dt
        tx, ty = walk.truth(t)
        true_yaw = dolly.true_heading + calib.camera_side * 90 + offset
        rows.append({"t": round(t, 3), "true_err": wrap_deg(bearing_deg(cam_x, cam_y, tx, ty) - true_yaw),
                     "ctl_err": out.err_deg, "rate": out.rate_dps, "cmd": cmd,
                     "tracking": int(out.tracking), "tx": tx, "ty": ty})
    m = metrics(rows, a.hfov)
    print(f"sim  hfov={a.hfov} ff={'off' if a.no_ff else 'on'} lead={a.lead}s "
          f"noise={a.noise}m track_latency={a.track_latency}s")
    for k, v in m.items():
        print(f"  {k:16s} {v:8.2f}")
    if a.csv:
        write_csv(a.csv, rows)
    if a.plot:
        plot(a.plot, rows, a.hfov, a.hold_pct / 100 * a.hfov)
    return 0


def run_live(a) -> int:
    calib = DollyCalib.load(CALIB)
    if not CALIB.exists():
        print("warning: no calib.json; run `python -m follow.calibrate` first", file=sys.stderr)
    virtual = a.source == "sim"
    if virtual:
        # real dolly, virtual speaker: start aligned, measure the true error
        src = RealtimeWalk(ScriptedWalk(noise_m=a.noise, latency_s=a.track_latency))
    else:
        src = TrackLive(a.track, ip=a.ip, ch=a.ch)
    cam_x, cam_y = (float(v) for v in a.camera.split(","))
    ctl = PanController(params_from(a))
    dolly = None if a.no_dolly else RealDolly(calib, name=a.dolly_name, mac=a.mac,
                                              replace_path=a.replace_path)
    log = open(a.csv, "w", newline="", buffering=1) if a.csv else None  # line-buffered: survives a kill
    w = csv.writer(log) if log else None
    try:
        if virtual:
            src.t0 = time.monotonic()  # start the walk once the dolly is connected
            return _run_virtual(a, src, ctl, dolly, calib, cam_x, cam_y)
        print("waiting for the speaker's position...")
        while True:
            got = src.poll(time.monotonic())
            for p in got:
                ctl.observe(*p)
            if got:
                break
            if src.seen and not (a.ip or a.ch is not None):
                break
            time.sleep(0.05)
        if src.seen:
            print("streams seen:", sorted(src.seen))
        heading = dolly.heading_deg if dolly else 0.0
        input("Aim the camera at the speaker, then press Enter to start following... ")
        for p in src.poll(time.monotonic()):
            ctl.observe(*p)
        _, x, y = ctl._last_pos
        offset = bearing_deg(cam_x, cam_y, x, y) - (heading + calib.camera_side * 90)
        sim_yaw = bearing_deg(cam_x, cam_y, x, y)
        last = time.monotonic()
        while True:
            now = time.monotonic()
            dt, last = now - last, now
            for p in src.poll(now):
                ctl.observe(*p)
            if dolly:
                yaw = dolly.heading_deg + calib.camera_side * 90 + offset
            else:
                yaw = sim_yaw  # camera stays still: shows raw error
            out = ctl.step(now, dt, cam_x, cam_y, yaw)
            cmd = dolly.command(out.rate_dps) if dolly else calib.to_cmd(out.rate_dps)
            if w:
                w.writerow([f"{now:.3f}", f"{out.err_deg:.2f}", f"{out.rate_dps:.2f}", f"{cmd:.3f}",
                            int(out.tracking), f"{yaw:.2f}"])
            print(f"\rerr {out.err_deg:+6.1f} deg  rate {out.rate_dps:+6.1f} deg/s  "
                  f"cmd {cmd:+.3f}  {'TRACK' if out.tracking else 'hold '}", end="")
            # joystick() already waits for the device's answer; keep ~10 Hz
            time.sleep(max(0.0, 0.1 - (time.monotonic() - now)))
    except KeyboardInterrupt:
        print("\nstopping")
    finally:
        if dolly:
            dolly.close()
        src.close()
        if log:
            log.close()
    return 0


def _run_virtual(a, src, ctl, dolly, calib, cam_x, cam_y) -> int:
    """Real dolly follows a virtual speaker; the camera is taken to be aimed at
    the speaker's start position when the run begins."""
    now = time.monotonic()
    for p in src.poll(now):
        ctl.observe(*p)
    x0, y0 = src.truth(now)
    heading0 = dolly.heading_deg if dolly else 0.0
    offset = bearing_deg(cam_x, cam_y, x0, y0) - (heading0 + calib.camera_side * 90)
    print(f"virtual speaker walk: {src.walk.duration:.0f} s; dolly heading at start {heading0:.1f} deg")
    rows, last, next_show = [], now, now
    while not src.done(now := time.monotonic()):
        dt, last = now - last, now
        for p in src.poll(now):
            ctl.observe(*p)
        yaw = (dolly.heading_deg + calib.camera_side * 90 + offset) if dolly else bearing_deg(cam_x, cam_y, x0, y0)
        out = ctl.step(now, dt, cam_x, cam_y, yaw)
        cmd = dolly.command(out.rate_dps) if dolly else calib.to_cmd(out.rate_dps)
        tx, ty = src.truth(now)
        rows.append({"t": round(src.sim_t(now), 3),
                     "true_err": wrap_deg(bearing_deg(cam_x, cam_y, tx, ty) - yaw),
                     "ctl_err": out.err_deg, "rate": out.rate_dps, "cmd": cmd,
                     "tracking": int(out.tracking), "heading": dolly.heading_deg if dolly else 0.0})
        if a.show and now >= next_show:
            next_show = now + 0.5
            r = rows[-1]
            print(f"  t={r['t']:5.1f}s  sent move.joystick(angular={cmd:+.3f})  "
                  f"heading {r['heading']:7.1f}  off-centre {r['true_err']:+6.1f} deg  "
                  f"{'TRACK' if out.tracking else 'hold'}")
        time.sleep(max(0.0, 0.1 - (time.monotonic() - now)))
    if dolly:
        dolly.stop()
        print("  sent move.stop()")
    m = metrics(rows, a.hfov)
    print(f"real dolly + virtual speaker, hfov={a.hfov}  ({len(rows) / rows[-1]['t']:.1f} commands/s)")
    for k, v in m.items():
        print(f"  {k:16s} {v:8.2f}")
    if a.csv:
        write_csv(a.csv, rows)
    if a.plot:
        plot(a.plot, rows, a.hfov, a.hold_pct / 100 * a.hfov)
    return 0


def write_csv(path: str, rows) -> None:
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def plot(path: str, rows, hfov: float, hold: float) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = [r["t"] for r in rows]
    fig, ax = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
    ax[0].plot(t, [r["true_err"] for r in rows], lw=1.2, label="speaker off-centre (true)")
    for s in (1, -1):
        ax[0].axhline(s * hfov / 2, color="r", lw=0.8, ls="--")
        ax[0].axhline(s * hold, color="0.6", lw=0.8, ls=":")
    ax[0].set_ylabel("deg")
    ax[0].legend(loc="upper right")
    ax[0].set_title("red: frame edge, grey: hold zone")
    ax[1].plot(t, [r["rate"] for r in rows], lw=1.2, label="turn rate (deg/s)")
    ax[1].plot(t, [r["cmd"] * 100 for r in rows], lw=0.8, label="joystick x100")
    ax[1].set_xlabel("s")
    ax[1].legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    print(f"  plot -> {path}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="follow.run")
    ap.add_argument("mode", choices=["sim", "live"])
    ap.add_argument("--hfov", type=float, default=44.0, help="camera horizontal field of view (deg)")
    ap.add_argument("--hold-pct", type=float, default=6.0, help="hold zone, %% of the frame width")
    ap.add_argument("--kp", type=float, default=1.8)
    ap.add_argument("--no-ff", action="store_true", help="no feed-forward of the speaker's motion")
    ap.add_argument("--lead", type=float, default=0.0)
    ap.add_argument("--max-rate", type=float, default=80.0)
    ap.add_argument("--max-accel", type=float, default=200.0)
    ap.add_argument("--csv")
    # sim
    ap.add_argument("--noise", type=float, default=0.05, help="UWB position noise (m, sigma)")
    ap.add_argument("--track-latency", type=float, default=0.10)
    ap.add_argument("--plot")
    # live
    ap.add_argument("--source", choices=["track", "sim"], default="track",
                    help="live: speaker from Track, or a virtual walk (real dolly, measured error)")
    ap.add_argument("--show", action="store_true", help="print the commands sent (2 lines/s)")
    ap.add_argument("--track", default="ws://127.0.0.1:8088/ws/live")
    ap.add_argument("--ip")
    ap.add_argument("--ch", type=int)
    ap.add_argument("--camera", default="0,0", help="camera x,y in the Track frame (m)")
    ap.add_argument("--no-dolly", action="store_true")
    ap.add_argument("--dolly-name", default="Dolly GO")
    ap.add_argument("--mac")
    ap.add_argument("--replace-path", action="store_true",
                    help="allow replacing the dolly's path (deletes its stored poses)")
    a = ap.parse_args(argv)
    return run_sim(a) if a.mode == "sim" else run_live(a)


if __name__ == "__main__":
    sys.exit(main())
