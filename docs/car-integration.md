# Car-side integration

This page lists what the car computer
([cyberpank-prius-gen2-computer](https://github.com/PiotrTopa/cyberpank-prius-gen2-computer))
needs before it can show and control the heater. Nothing here has been changed in that repo
yet. The references are to its `docs/SATELLITES.md` and its code as of commit `f1c6e98`.

## Works today, without changes

- **Enrolment, link and auth.** `prius-satkey new airmate --transport ble --caps …`, the
  pairing window, the bond, the certificate, and online/offline in `satellites.nodes[<id>]`.
  The satellite follows the reference satellite's protocol byte for byte (SATELLITES.md §3, §4).
- **`fw_version`.** The registry takes it from the `ver` key of any authenticated payload
  (`airmate-sat-0.3`; since 0.3 only in the first status of a session, and the registry keeps
  the last value).
- **Commands.** `satellite_send` accepts ids 300–499 and passes any payload through:
  ```sh
  # REST command (api/commands.py)
  satellite_send {"device_id": 301, "payload": {"a": "set", "sp": 21.5, "th": true}}
  satellite_send {"device_id": 301, "payload": {"a": "set", "usb": false}}
  satellite_send {"device_id": 301, "payload": {"a": "auto", "sp": 21.5}}
  satellite_send {"device_id": 301, "payload": {"a": "manual", "heat": 40, "fan": true}}
  satellite_send {"device_id": 301, "payload": {"a": "display", "text": "HI", "bright": 3}}
  satellite_send {"device_id": 301, "payload": {"a": "status"}}
  ```
  BLE jobs wait for an authenticated link (`requires_online`, 20 s ready timeout).

## Missing: telemetry is dropped

`backend/service.py` passes every authenticated BLE/Wi-Fi payload to
`twin.ingress._satellite_handlers.get(sat_id)`. No handler is registered for 3xx ids, so the
heater's `status` and `ack` messages end at a `logger.debug(...)`. Nothing reaches
`/api/v1/state`, the dashboard or the MFD.

### Change 1: store satellite telemetry (backend, generic)

Add a generic, transport-agnostic telemetry slot rather than an airmate-specific slice:

1. `state/app_state.py`, `SatelliteNode`: add `telemetry: Mapping = field(default_factory=dict)`
   and `telemetry_ts: float = 0.0`.
2. `state/actions.py`, `UpdateSatelliteNodeAction`: add `telemetry: Optional[dict] = None`.
3. `state/store.py`, `UPDATE_SATELLITE_NODE` reducer: when `action.telemetry is not None`, set
   `telemetry = dict(action.telemetry)` and `telemetry_ts = now`. When the node goes offline,
   keep the last values; the UI greys them out using `online` and `telemetry_ts`.
4. Register a handler in `backend/service.py`, next to the DRL one, for every keychain entry
   whose `caps` contain `"airmate"` (or for a configured id, see Change 4):
   ```python
   def _airmate_handler(sat_id):
       def on_payload(d: dict):
           if d.get("a") == "status":
               keep = {k: d[k] for k in ("board", "t", "sp", "th", "h", "fan", "usb",
                                         "mode", "op", "err", "age", "man", "btn", "bfw",
                                         "vin", "llp", "lls", "rst") if k in d}
               return [UpdateSatelliteNodeAction(sat_id, telemetry=keep,
                                                 source=ActionSource.GATEWAY)]
           if d.get("a") == "ack" and not d.get("ok", True):
               logger.warning("airmate %d: %s failed: %s", sat_id, d.get("cmd"), d.get("err"))
           return []
       return on_payload
   twin.ingress.register_satellite_handler(sat_id, _airmate_handler(sat_id))
   ```
   `register_satellite_handler` accepts ids ≥ 100, so 3xx ids work. Ids enrolled later (the
   keychain reload) also need the handler. The simplest way is to register it when the
   registry adds a node with the cap, or to use one handler that looks up `caps` on each call.
5. `dashboard/src/types.ts`, `SatelliteNode`: add `telemetry?: Record<string, unknown>` and
   `telemetry_ts?: number`.

Keep `reported_config` for its documented meaning (the config the satellite acknowledged).
Telemetry should not be overloaded into it.

### Change 2: typed commands (optional, nicer than raw `satellite_send`)

Commands in `api/commands.py`, for example
`airmate_set {"sat_id"?: int, "sp"?: number, "th"?: bool, "usb"?: bool}`, plus thin
wrappers for `auto`, `local`, `manual` and `display` (payloads in the README). They validate
the same ranges as the firmware (sp −5.0..40.0 °C, heat 0..100, bright 1..8, at least one
field) and build
`EnqueueSatelliteCommandAction(sat_id, {"a":"set", ...}, priority=30, name="airmate")`.
The firmware validates again and nacks bad requests.

Notes for the backend:
- `btn` is a per-status event mask (1 power, 2 purifier, 4 up, 8 down), not a state. A
  status with `btn != 0` should be turned into events, not just stored.
- `ver`, `rst`, `llp` and `bfw` are session-once keys (since 0.3), `ui` too (since 0.4):
  they come in the first status after auth (`bfw` also when the board banner changes; any
  that do not fit one write follow in the next status). The backend replaces `telemetry`
  whole on each status, so all of them must be latched, e.g. in
  `backend/satellite_telemetry.py` `LATCHED_KEYS = ("rst", "ver", "llp", "bfw", "ui")`.
- `rst` is a free-form string: since 0.4.1 a watchdog or panic reset carries the BLE step the
  satellite was in, e.g. `wdt@secure` (README "Troubleshooting: BLE reconnect"). Show it as
  text; do not match on the exact value.
- BLE bonds: the car repo's prius-bled removes a stale bond of an enrolled satellite and
  accepts its re-pairing for a short window (car docs/SATELLITES.md "Bond self-heal"); the
  satellite deletes its own copy after two failed encryptions in a row. Both sides need it
  only when the keys diverged; normal reconnects use the bond.
- `ui` (`airmate@1`) names the UI manifest in `manifest/` ([manifest.md](manifest.md)); the
  car renders the heater card and records its history from it.
- `err`, `man` and `btn` are left out at their default (0, false, 0); read an absent key as
  that value. Do not latch them.
- Manual mode (`op == "manual"`, `man == true`) ends by itself when the link drops (the
  satellite starts its cooldown), so the car has to re-send `manual` after a reconnect if it
  still wants it.
- Every status fits one BLE write (≤ 240 bytes including the envelope and newline; 244 fit at
  MTU 247). Other payloads that do not fit are split, and the car reassembles lines at `\n`.
- Since 0.3 the scanner satellite sends to the car's RX characteristic with Write Commands
  (write-without-response, which prius-bled's RX characteristic allows; the link is
  encrypted by then). Build with `-DSAT_WRITE_NO_RSP=0` for Write Requests.
- The satellite queues up to 4 car commands behind the one it is executing and runs them in
  order; `busy` comes only beyond that. The car need not wait for an ack before sending the
  next command.

### Change 3: UI

- **Dashboard** (the offline / away-from-car view): a heater card on the Satellites or
  Controls tab for nodes with the `airmate` cap. Show `t`, `sp`, thermostat, heater duty,
  fan, USB, `vin`, and `err` decoded with the bit list from openairmate. Mark it stale when
  the node is offline or `board == false`. Controls: set-point stepper (0.5 °C), thermostat
  toggle, USB toggle, each calling Change 2 or `satellite_send`. Note that the board
  enforces its range and limits regardless of what the UI sends.
- **MFD** (optional): a small heater temperature / thermostat indicator. Real-time drive data
  belongs there, and heater state is borderline, so this is the owner's call.

### Change 4: config knobs (optional)

`BackendConfig`: `airmate_sat_ids` (env `BACKEND_AIRMATE_SAT_IDS`, comma list, default empty)
as an alternative to finding the nodes by `caps`.

## Things to decide on the car side

- **Do not use `desired_config` for the heater set-point or thermostat.** The supervisor
  re-pushes `desired_config` on every offline→online edge, which for BLE means every
  reconnect. That would silently overwrite set-point or power changes made with the board's
  own buttons. If the car should restore a state after a satellite reboot, make it an
  explicit, visible rule.
- **The board's ESP health check.** If the satellite stops talking for 30 s (crash or power
  loss), the board turns the thermostat, heater and USB off, and keeps the thermostat
  blocked until the ESP is back. When the ESP returns, the thermostat stays **off** (error
  bit 0x40 while it is lost). The car sees this as `th:false`, and a user or rule has to
  switch it on again. The satellite deliberately does not restore it by itself.
- **Link-loss policy.** It is set in the firmware at compile time (`SAT_LINK_LOSS_ACTION`,
  reported as `llp`, outcome as `lls`). The default is 3: 10 s after the link drops the
  heating stops and the PTC fan runs for 60 s, and the thermostat stays **off** afterwards.
  After a reconnect the car (or a user) has to switch it on again (`auto`).
- **Shared TX notifications** (SATELLITES.md §9, open gap). With esp1 (300) and this satellite
  connected at the same time, each can read the other's car→satellite lines. That is
  harmless for heater commands, but it is the first real case of two BLE satellites on the
  link. A per-link session key would close the gap.
- **Caps.** The suggested caps for enrolment are `airmate,temp,heater,usb,vin`. They are
  signed into the certificate, so pick them before running `prius-satkey new`.
