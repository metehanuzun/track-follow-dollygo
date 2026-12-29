# Track Follow for Dolly GO

An edelkrone **Dolly GO** that keeps a speaker in frame by turning in place, steered by the
speaker's position from **Sonixpace Track**, a UWB (ultra-wideband) positioning system. The
speaker wears a small Track tag; the dolly follows that tag. Nobody is tracked unless they
wear one, and no camera image is analysed.

Entry for the edelkrone MCP Challenge, category **Studio Automation**. Free, MIT licence.

## How it works

```
UWB anchors (room corners) ──ranges──> Track daemon ──tag x,y──> pan controller ──BLE──> Dolly GO
                                         (positions)              (this repo)      edelkrone SDK
```

* **Placement.** The anchors survey the room themselves. The dolly is put on the line between
  two anchors, a known distance from one of them, with its driving axis along that line. From
  then on the camera position is known in the Track frame and its yaw comes from the dolly's own
  heading (`device.status.dolly_heading_deg`).
* **Following.** The camera stands far from the speaker, so turning needs only v/D deg/s, while
  trucking would need the full walking speed. The dolly therefore uses the INSTANT path and only
  `device.move.joystick(angular=…)`, sent at 10 Hz.
* **Controller** (`follow/controller.py`). Like a camera operator:
  * A hold zone in the middle of the frame: 6 % of the frame width, and never smaller than the
    tag's position jitter as seen from the camera.
  * Outside it, P control plus feed-forward of the speaker's angular speed. Feed-forward is only
    added while catching up, which removes the overshoot when the speaker stops.
  * The controller lets go only once the speaker is centred and standing still, so a walk is
    followed in one move.
  * Pan limits are computed from the anchors and the camera's horizontal FOV, so the camera
    never pans past the scene.
* **Safety.** Every turn is rate-limited (80 °/s) and acceleration-limited (200 °/s²).
  * In the Track GUI, **■ STOP** stops the dolly at once.
  * Losing the tag for 1 s stops it.
  * The SDK stops a joystick move by itself 1.6 s after the last command if the program dies.

## Measured on our Dolly GO (firmware 0.8)

| Quantity | Value |
|---|---|
| Turn rate per unit of `angular` | ~170 °/s (linear up to 0.4, saturates near 100 °/s) |
| Sign | positive `angular` lowers `dolly_heading_deg` |
| First heading change after a command | ≤ 0.28 s (heading reported every ~0.22 s) |
| Real dolly, virtual speaker walk, HFOV 40° | 100 % in frame, RMS error 4.1°, max 10.9° |
| Simulation, HFOV 44°, 5 cm UWB noise | 100 % in frame, RMS error 2.9°, max 10.0° |

## Repository

| Path | What |
|---|---|
| `follow/` | Standalone follower: controller, simulator, SDK wrapper, calibration, CLI |
| `sonixpace_dolly/service.py` | The same controller as a device module of the Track daemon (placement, pan limits, BLE thread, command log) |
| `sonixpace_dolly/web/dolly.js` | The Dolly GO card in the Track GUI: connect, place, jog, follow, stop, and the list of SDK commands sent |

The Track daemon itself (UWB positioning, audio) is closed source. The judges can get access to a
live system or a call on request (see *Verification*).

## Install

Requirements:
* Python ≥ 3.11 with Bluetooth LE. Tested on Windows 11 with the laptop's built-in Bluetooth; no pairing needed.
* A Dolly GO with firmware ≥ 0.8 (needed for `dolly_heading_deg`). Update it in the edelkrone app.
* **Close the edelkrone app** afterwards: the dolly accepts one BLE connection at a time.

```sh
python -m venv venv
venv/Scripts/python -m pip install -r requirements.txt      # Linux/macOS: venv/bin/python
```

## Run without Track (Dolly GO only)

1. Read the device (checks the connection, the heading and the battery):
   ```sh
   venv/Scripts/python -m edelkrone.examples.read_device
   ```
2. Calibrate turning. The dolly turns in place and the result is written to `calib.json`:
   ```sh
   venv/Scripts/python -m follow.calibrate --replace-path --show
   ```
3. Real dolly, virtual speaker. A scripted walk stands in for the tag. The dolly follows it,
   and the error is measured from the dolly's own heading:
   ```sh
   venv/Scripts/python -m follow.run live --source sim --show --hfov 44 --csv run.csv --plot run.png
   ```
4. Simulation only (no hardware):
   ```sh
   venv/Scripts/python -m follow.run sim --hfov 44 --plot sim.png
   ```

`--show` prints every `move.joystick(angular=…)` command sent. Ctrl+C stops the dolly.

## Run with Track

The positions come from the daemon's WebSocket `ws://<daemon>:8088/ws/live`, which sends
messages like `{"type":"pos","ip":…,"ch":0,"x":1.2,"y":3.4}` in metres:

```sh
venv/Scripts/python -m follow.run live --track ws://<daemon>:8088/ws/live --ip <tag-ip> --camera 0,0 --hfov 44
```

In the product, the same controller runs inside the daemon (`sonixpace_dolly/`):

1. **Activate** connects the dolly.
2. Pick anchors A and B and the distance from A, then press **Placed**.
3. Check the turn direction with the jog buttons.
4. Pick the target tag and the camera (HFOV), then press **Start following**.

The map draws the camera's field of view and the pan limits.

## Verification

The judges can contact us for:
* a live video call with the system running,
* remote access to a running Track daemon with the Dolly GO card,
* the trace files (CSV) of the runs shown in the video.

## Support

Questions, bug reports and verification requests: **metehan@sonixpace.com**, or open an issue
in this repository.
