# UI manifest

The car computer shows, charts and controls a satellite from a declarative manifest instead of
satellite-specific UI code. This repo owns the heater's manifest:

- [`manifest/airmate.v1.json`](../manifest/airmate.v1.json): the airmate heater, id `airmate`, version 1
- [`manifest/schema.json`](../manifest/schema.json): JSON Schema (draft 2020-12) for manifests of any
  satellite (format 1)

```
satellite repo                       car repo
manifest/airmate.v1.json  ──sync──►  satellites/manifests/airmate.v1.json ──► backend ──► dashboard
                                      (tools/sync_satellite_manifests.py,     /api/v1/satellites/manifests
                                       validated against manifest/schema.json)
```

## How a node gets its manifest

The firmware announces the manifest it matches in the session-once status key `ui`
(`"ui":"airmate@1"`, `<id>@<version>`, since `airmate-sat-0.4`). The car latches it like `ver`
and `rst`. A node that has not sent `ui` (older firmware) gets the first manifest whose
`match_caps` contains one of its certificate caps (`airmate` → `airmate@1`).

## Versioning

Bump `version` (and write a new file `airmate.v<n>.json`, keeping the old one) when a telemetry
key or a command changes meaning or disappears, then change `SAT_UI_MANIFEST` in
`config.h`. Additions that older car software can ignore (a new metric, a new label) keep the
version. The car vendors every version it knows, so a satellite on older firmware keeps working.

## Format

Top level:

| Key | Meaning |
|---|---|
| `format` | `1` (this schema) |
| `id`, `version` | manifest id (slug) and its version; announced as `id@version` |
| `title`, `icon`, `description` | card title, icon hint (generic word: `heater`, `fan`, `light`, …) |
| `match_caps` | fallback when no `ui` key arrived: caps that select this manifest |
| `stale_after_s` | telemetry older than this is greyed (the heater reports every 30 s at the latest) |
| `health` | `{key, missing}`: a bool metric that must be true for the readings to be live |
| `overview` | `hero` (big readout), `state` (enum metric shown as the chip), `charts` (history metrics charted on the card), `controls` (control ids on the Overview card) |
| `advanced_warning` | shown above the controls marked `advanced` |
| `metrics[]`, `notes[]`, `controls[]` | below |

**Metrics** describe telemetry keys of the `status` payload:

| Key | Meaning |
|---|---|
| `key`, `label`, `unit` | telemetry key, label, unit |
| `kind` | `number`, `bool`, `enum` (`options` [{value, label, tone}]), `bitmask` (`bits` [{bit, label}]), `text` |
| `decimals`, `scale` | display rounding; shown and recorded value = raw × `scale` |
| `default` | value of an absent key (the heater leaves `err`, `man`, `btn` out at 0 / false) |
| `history` | record into the car's metrics history: numbers as they are, bools as 0/1, enums as the option index, bitmasks as the integer; never for `text` |
| `chart` | `{min, max}` y range for history charts |
| `warn` | `{below, above}`: amber outside the range (numbers) |
| `primary` | shown on the Overview card |
| `display` | `value` (default), `meter` (0..100 bar), `duration` (seconds as d/h/m) |
| `group` | `main` (default), `details`, `info` (small print) |
| `labels`, `tone` | bool words `{true, false}`; tone of a true bool / set bitmask |

**Notes** are short texts shown when a condition holds: `when` is `{key, eq | ne | mask | truthy}` or
`{all: [...]}` / `{any: [...]}` of those.

**Controls** map UI elements onto car REST commands (`POST /api/v1/commands/<name>`):

| Key | Meaning |
|---|---|
| `id`, `label` | control id (slug), label |
| `type` | `switch`, `enum` (`options`), `number` (`min`, `max`, `step`, `decimals`; a stepper with Set), `button` |
| `options[]` | enum only: `{value, label}`; an option may carry its own `command` and `confirm`, used instead of the control's when that option is picked |
| `value` | metric that holds the current value (switch, enum, number) |
| `fields[]` | button only: inputs collected before sending (`switch`, `enum`, `number`, `text` with `max_length`/`pattern`), each with a `default` |
| `command` | `{name, params}`; param values may be `"$sat_id"`, `"$value"` (the control's new value), `"$field.<id>"`, `"$metric.<key>"` (the metric's current telemetry value) or `{"$metric": "<key>", "default": <value>}` (the same, with a fallback while the value is unknown). A placeholder that resolves to null or `""` drops the param |
| `visible_when` | show the control only while a metric has given values: `{"metric": "op", "in": ["auto"]}` or `{"metric": …, "not_in": […]}`, or a list of such clauses that must all hold. The values must be valid for the metric (enum options, bools, numbers). While the metric's value is unknown (no telemetry, wrong type) the control is hidden. Without it the control is always shown |
| `advanced` | hidden behind the Advanced toggle with `advanced_warning` |
| `confirm` | the UI asks before sending |
| `hint`, `tone`, `icon`, `placement` | small print, button tone, icon hint, `header` (card header) or `body` |

`visible_when`, per-option commands and `$metric` placeholders are additive (format 1): car software
that predates them would show every control and send the control's own command, so the car vendors the
manifest together with the dashboard that understands it.

The car's command still validates every parameter and the firmware validates again, so the manifest
only shapes the UI. The heater's controls use `airmate_set`, `airmate_display` and `airmate_status`.

The heater's mode control is a three-way switch from `op`:

| Mode | Command | Controls shown |
|---|---|---|
| Auto | `airmate_set mode=auto` (set-point kept) | Set-point, USB output |
| Off | `airmate_set mode=off` | USB output |
| Manual | `airmate_set mode=manual heat=0 fan=<current fan, else on>` after a confirm | Heater duty (0–100 %, step 5; `mode=manual heat=<v>`), PTC fan (`mode=manual fan=<v>`; the board keeps the fan on while the heater runs), USB output |

The Advanced section keeps only the board display text and brightness.
