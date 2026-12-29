# sonixpace_dolly — Dolly GO module of the Track daemon

Copied from the Sonixpace Track daemon, where it is `track_daemon/dolly.py` and
`track_daemon/web/dolly.js`. It only needs the standard library and the `edelkrone` package. It
runs inside the daemon, which is not part of this repository.

The daemon has three hooks:

* `DollyService.on_snapshot(snapshot)` is called with every state snapshot (10 Hz). It reads the
  anchor and tag positions from `snapshot["layout"]["positions"]` and returns the card's status.
* `POST /api/dolly/{action}` calls `DollyService.command(action, body)`. The actions are
  `activate`, `deactivate`, `config`, `place`, `aim_target`, `jog`, `follow` and `stop`.
* On shutdown, `DollyService.close()` stops the dolly and disconnects it.

All Bluetooth calls run on one thread. Each run's trace goes to `~/.sonixpace_dolly_trace.csv`.
The GUI labels are in Turkish.
