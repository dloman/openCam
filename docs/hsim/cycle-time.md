<!-- SPDX-License-Identifier: AGPL-3.0-or-later -->
<!-- Copyright (C) 2026 The cam contributors -->
# hsim cycle-time estimate (V8)

Code: `engine/sim/cycle_time/` (`cycle_time.h`, `program_events.h`, `calibration.h`); the web
app's glue is `app/core_api/web/hsim_cycle_time.{h,cc}` (JSON member `cycleTime` of `hsim_run`,
and `hsim_retime` for operator overrides, `app/core_api/web/hsim_api.h`).
Task card: `tasks/V8.md`. Decision: `docs/decisions/0009-haas-web-simulator.md`.

This is an **estimate**. It does not decide whether a program is safe to run. Until the shop
measures the values marked as stubs below, it is a rough guide, and the result says which
placeholders it used.

## Inputs

- **Motions** from the V6 interpreter (`sim::Motion`): rapids, G28 returns, lines and arcs.
  Canned cycles are already expanded into motions, subprograms inlined, and cutter compensation
  applied (`from`/`to` are the tool-centre path).
- **Events** the motions do not show. Two kinds come from the motions themselves:
  - a **tool change** is counted when the tool number changes between two motions.
    `CycleTimeInputs::initialTool` is the tool in the spindle at cycle start. An M06 that asks
    for the tool already in the spindle (spindle tool known, as the machine model V4 decides it)
    does not change the tool number; `eventsFromInterpreter` passes it as a `kSameToolChange`
    event, and `CycleTimeModel::skipSameToolChange` (the machine file's `skip_same_tool_change`,
    the same setting V4 follows) decides its time: `on` takes no time (the control skips it),
    `off` is a full tool change (tool change time, plus a spindle start when the spindle runs
    after it), and `unset` is timed as `off`, the longer estimate, and listed in `stubsUsed`
    as `skip_same_tool_change`.
  - **spindle start, stop and speed change** come from the `spindleOn` and `spindleRpm`
    changes. After a tool change, a running spindle counts as a new start, because M06 stops
    the spindle.

  The others come from the interpreter's own event stream (`InterpResult::events`), converted
  by `eventsFromInterpreter` (`program_events.h`). The interpreter reports each event in
  execution order with the number of motions before it, subprograms (M97/M98) and loops
  included, so every event sits exactly between the right two motions:
  - G04 P, and the hole-bottom dwell of G82, G89, G73, G76 and G83 -> dwell (P as written, with
    or without a decimal point)
  - M00 -> program stop; M01 -> optional stop
  - M08 -> coolant on (other coolant codes take no time)
  - spindle reversal: M03 <-> M04 while the spindle runs, and the reversals of G84 / G74 at the
    hole bottom and back at R
  - M06 of the tool already in the spindle -> same-tool change (see above); every other M06,
    M19 orient, G43/G49 and notes take no time here (tool changes are derived from the motions).

  A dwell without a readable P is left out and a note says so. `estimateProgram` runs
  `interpret` + `eventsFromInterpreter` + `estimateCycleTime` in one call.
- **Machine frame** (optional): work offsets and tool lengths (H = T, from the job file).
  With it, moves from or to a position the program does not know get their real length: the
  first move of the program, and G28. The machine starts at machine zero, and G28 returns
  there. Without it, those axes use the stub `axes.<a>.unknown_distance`.
- **Model** (`CycleTimeModel`): per-axis rates and accelerations, control timing, overrides,
  and settings. `modelFromMachine(machine file)` builds it (next section).

## Model from the machine file (`modelFromMachine`)

| Model field | Machine file source |
| --- | --- |
| `axes[a].rapidRate`, `axes[a].maxFeed` | `rapid_rate` and `max_feed` of the linear joints addressed X, Y, Z |
| `axes[a].unknownDistance` | half of that joint's travel (`max - min`) |
| `axes[a].accel` | `timing.axis_acceleration` `[x, y, z]` |
| `toolChangeSeconds` | `timing.tool_change_seconds` |
| `spindleStartSeconds` | `timing.spindle_start_seconds` |
| `spindleStopSeconds` | `timing.spindle_stop_seconds` |
| `dwellPWithoutDecimal` | `controller_profile.dwell_p_without_decimal` |
| `skipSameToolChange` | `controller_profile.skip_same_tool_change` (a placeholder there counts as `unset`) |
| `optionalStop` | `controller_profile.optional_stop` (a placeholder there counts as `unset`) |

A value that is 0 ("not given") or listed in the machine file's `placeholders` stays unset, so
the estimate uses the stub default and lists it in `stubsUsed`. Placeholder paths:
`links[i].joint.rapid_rate` / `max_feed` / `min` / `max`, `timing.<key>`, and
`timing.axis_acceleration` (all three axes) or `timing.axis_acceleration[i]` (one). The shop's
machine file (`fixtures/hsim/machines/shop_haas_vmc.machine.json`) lists every `timing` value as
a placeholder, so they are all stubs today. Spindle speed change and reverse, coolant delay and
operator stop time have no key and are always stubs. Settings 10, 44, 57 and 85 have no key
either: they keep the shop values below, `settingsAreStubs` is set, and each one the estimate
consults is listed in `stubsUsed`. `modelFromMachine` fails (kInvalidArgument) when X, Y or Z is
missing or not linear; the web app then uses every default and says so in a note.

The web app (`prepareCycleTime`) also passes `machineFrameFromJob(job)` (work offsets, H
register n as tool n's length) and `initialTool = 0` (spindle tool at cycle start not known).
If the estimate refuses the machine frame (the program selects a work offset the job does not
set), it runs again without it and a note says so.

## Model

All of it is deterministic: plain double arithmetic in a fixed order, with no clocks and no
unordered containers.

**Rapids (G00, G28).** Each axis moves on its own at its rapid rate (a dog-leg path). Each axis
has a symmetric trapezoidal speed profile from rest to rest:
`t = d/v + v/a` when `d >= v^2/a`, otherwise `t = 2 sqrt(d/a)`. The move takes as long as its
slowest axis. The rate is the rapid rate times the rapid override, and Setting 10 (when ON)
caps the override at 50 %. Rapids always end at rest, so Setting 57 (exact stop on canned-cycle
X-Y moves) makes no difference in this model. The field exists for when rapid blending is
modelled.

**Feed moves (G01, G02, G03).** The tool moves along the path at the cruise speed
`v = min(F x feed override, per-axis limits)`:
- a line in direction `u` is limited to `maxFeed_a / |u_a|` and accelerates at
  `min_a accel_a / |u_a|`
- an arc is limited by the max feed of both in-plane axes (taken as the worst case over the
  sweep), by the helical axis scaled by `L/|dw|`, and by centripetal acceleration
  `v <= sqrt(a_lat r)`, where `a_lat` is the lower of the two in-plane accelerations. Its
  tangential acceleration is `a_lat`. Arc length is `hypot(r x sweep, dw)`, and equal start and
  end points mean a full circle.
- **Setting 44** (minimum feed in radius comp, 50 % in the shop): when cutter compensation is on
  and the tool centre is on an inside arc (`r_centre < r_programmed`), the centre feed is
  `F x max(r_centre / r_programmed, Setting 44)`. That keeps the programmed feed on the contour.
  The programmed radius is measured from `Motion::programmedTo` to the shared centre.

  Each segment has a trapezoidal speed profile between its entry and exit speeds.

**Junction speeds.** Consecutive feed moves with nothing between them form a chain. Any rapid,
any event, or the start or end of the program breaks a chain, and the tool stops there.
Zero-length moves are skipped. At each corner inside a chain the speed is the
**junction-deviation** rule used by grbl, with Setting 85 (max corner rounding, 0.254 mm) as
the allowed deviation `delta`:

    s   = sqrt((1 + cos(phi)) / 2)        phi = angle between the exit and entry directions
    v_j = sqrt(a delta s / (1 - s))       a = the lower path acceleration of the two segments

Tangent joins (phi about 0) keep their speed. A reversal (phi = pi), or Setting 85 = 0, stops.
`v_j` is capped by both segments' cruise speeds. A backward pass and then a forward pass make
sure every segment can reach the speed it must leave at. This is a simple look-ahead over the
whole chain. It is not the control's real algorithm.

**Events.** Dwells take exactly their time, the hole-bottom dwells of canned cycles included. G04 P with a decimal point is seconds. Without
one, P is read per `dwell_p_without_decimal` (machine file profile). Unset means it is read as
milliseconds and reported as a stub. Tool change, spindle and coolant events take their model
times. M00 and M01 count as zero by default, and the result reports how many there were.
`StopHandling::kFixedSeconds` gives each stop `stop_seconds` instead. M01 follows
`CycleTimeModel::optionalStop` (the machine file's `optional_stop`): `on` times it as a stop,
`off` as zero, and `unset` as a stop (the longer estimate), listed in `stubsUsed` as
`optional_stop` when the program has an M01 and stops are not counted as zero. A spindle reversal (M03 <-> M04, or the two reversals of each G84 /
G74 hole) takes `spindle_reverse_seconds`.

**Tool change time.** `tool_change_seconds` is the M06 itself: it includes the spindle stop
and orient, and excludes the program's own moves (G28 Z is a motion) and the spindle start
afterwards (a separate event). Stopwatch **chip-to-chip** time is therefore about
`tool_change_seconds + Z return to the change position + spindle_start_seconds`. Subtract those
when converting a measured chip-to-chip time into this field.

## Outputs (`CycleTimeEstimate`)

- `totalSeconds`, and `breakdown` split into cutting, rapid, toolChange, dwell, and other
  (spindle, coolant, stops)
- `perTool`: a breakdown per tool, in order of first use. Events count toward the tool of the
  motion that follows them, so a tool change counts toward the incoming tool.
- `motions[i].start` and `.duration`, parallel to the input motions. Events before motion `i`
  end at `motions[i].start`. `timeAt(e, i, f)` gives the program clock partway through a
  motion, for browser playback and for "accelerated time" (playback speed = clock rate).
- `events`, with start times
- `stubsUsed`: each stub that affected this program, sorted by field
- `notes`: anything counted as zero or approximated

The web app writes these as `cycleTime` (`totalSeconds`, `breakdown`, `perTool`, `toolChanges`,
`programStops`, `optionalStops`, `stubsUsed`, `notes`, with `events: "interpreter"`), and the
per-motion start and duration as the blob arrays `motion/t0` and `motion/t1` for the playback
clock. `hsim_retime(rapid %, feed %)` runs the estimate again with operator overrides without
simulating again. Nothing here changes an issue or the status.

## Stubs to fill (shop has not measured these)

| Field | Default used | Where the value will come from |
| --- | --- | --- |
| `axes.{x,y,z}.rapid_rate` | 25400 mm/min | Machine parameters page, or a timed long G00. A placeholder in `shop_haas_vmc.machine.json` |
| `axes.{x,y,z}.max_feed` | 12700 mm/min | Machine parameters page. Placeholder in the machine file |
| `axes.{x,y,z}.accel` | 2500 mm/s^2 | Machine file `timing.axis_acceleration` (placeholder in the shop file): parameters (accel/decel), or fit from stopwatch times (H5) |
| `axes.{x,y,z}.unknown_distance` | 250 mm (half the travel when the travel is known and not a placeholder) | Use a machine frame instead (the web app does) |
| `tool_change_seconds` | 4.2 s | Machine file `timing.tool_change_seconds` (placeholder): stopwatch, M06 alone, from block start to next block |
| `spindle_start_seconds` | 2.0 s | Machine file `timing.spindle_start_seconds` (placeholder): stopwatch, M03 S<typical> from stop to the next block |
| `spindle_stop_seconds` | 1.5 s | Machine file `timing.spindle_stop_seconds` (placeholder): stopwatch, M05 |
| `spindle_speed_change_seconds` | 1.0 s | Stopwatch: S change while running. No machine-file key |
| `spindle_reverse_seconds` | 3.0 s | Stopwatch: M03 to M04 while running (also each G84 reversal). No machine-file key |
| `coolant_on_seconds` | 0 s | Does the control wait after M08? No machine-file key |
| `stop_seconds` | 0 s | Operator time at M00/M01, if the shop wants it counted. No machine-file key |
| `dwell_p_without_decimal` | milliseconds | Machine file `controller_profile` (listed only when it is unset) |
| `skip_same_tool_change` | off (a full tool change) | Machine file `controller_profile.skip_same_tool_change` (listed only when it is unset and the program has an M06 of the tool already in the spindle) |
| `optional_stop` | on (M01 stops) | Machine file `controller_profile.optional_stop` (listed only when it is unset, the program has an M01 and stops are timed, `kFixedSeconds`) |
| `setting_10_limit_rapid_50` | OFF | No machine-file key: the shop value below is assumed |
| `setting_44_min_feed_radius_comp` | 50 % | No machine-file key: the shop value below is assumed |
| `setting_85_max_corner_rounding` | 0.254 mm | No machine-file key: the shop value below is assumed |

## Settings used (shop values)

Read off the shop's control (`docs/hsim/shop-haas-settings.md`). The machine file has no keys for
them, so `modelFromMachine` uses these values and lists the ones a program consults as stubs.

| Setting | Shop value | Effect |
| --- | --- | --- |
| 10 Limit rapid at 50 % | OFF | Caps the rapid override at 50 % when ON |
| 44 Min F in radius CC | 50 % | Floor on the inside-arc feed reduction in cutter comp |
| 57 Exact stop canned X-Y | OFF | No effect (rapids always end at rest) |
| 85 Max corner rounding | 0.254 mm | Junction deviation for corner speeds |

## Limits (known, for later)

- The web app uses the default stop handling (M00 and M01 count as zero seconds, and the result
  says how many there were). `modelFromMachine` passes the machine file's `optional_stop`, so
  with `kFixedSeconds` an M01 is timed per the switch.
- The spindle tool at cycle start is not known to the web app (`initialTool = 0`), so the first
  tool the program loads always counts as a tool change.
- S-curve (jerk-limited) profiles are not modelled: all profiles are trapezoidal.
- No limit on block-processing rate. Very short segments at high feed may be optimistic.
- Rotary axes are not modelled (the shop machine is three-axis).
- Per operation (comment block) times are not reported yet. Per tool times are.

## Calibration (task H5)

`compareToStopwatch(samples, tolerance = 0.10)` takes `{program, estimatedSeconds,
measuredSeconds}` and reports for each program the ratio estimate/measured and the error in
percent. It also gives the mean ratio, the worst error, and `meetsTarget`: at least five
programs, all within tolerance (the V8 done-when). It fits nothing. When stopwatch times
arrive, compare first and then set the stubs from direct measurements.
