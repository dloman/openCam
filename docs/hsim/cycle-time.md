<!-- SPDX-License-Identifier: AGPL-3.0-or-later -->
<!-- Copyright (C) 2026 The cam contributors -->
# hsim cycle-time estimate (V8)

Code: `engine/sim/cycle_time/` (`cycle_time.h`, `program_events.h`, `calibration.h`).
Task card: `tasks/V8.md`. Decision: `docs/decisions/0009-haas-web-simulator.md`.

This is an **estimate**. It does not decide whether a program is safe to run. Until the shop
measures the values marked as stubs below, it is a rough guide, and the result says which
placeholders it used.

## Inputs

- **Motions** from the V6 interpreter (`sim::Motion`): rapids, G28 returns, lines and arcs.
  Canned cycles are already expanded into motions, subprograms inlined, and cutter compensation
  applied (`from`/`to` are the tool-centre path).
- **Events** the motions do not show. Two come from the motions themselves:
  - a **tool change** is counted when the tool number changes between two motions. So an M06
    with the same tool in the spindle costs nothing (Setting 49, skip same tool change, is ON
    in the shop). `CycleTimeInputs::initialTool` is the tool in the spindle at cycle start.
  - **spindle start, stop and speed change** come from the `spindleOn` and `spindleRpm`
    changes. After a tool change, a running spindle counts as a new start, because M06 stops
    the spindle.

  Dwells (G04), M00, M01, M08 and M03/M04 reversal are read from the main program text by
  `scanProgramEvents` (interim, see "Limits").
- **Machine frame** (optional): work offsets and tool lengths (H = T, from the job file).
  With it, moves from or to a position the program does not know get their real length: the
  first move of the program, and G28. The machine starts at machine zero, and G28 returns
  there. Without it, those axes use the stub `axes.<a>.unknown_distance`.
- **Model** (`CycleTimeModel`): per-axis rates and accelerations, control timing, overrides,
  and settings.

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

**Events.** Dwells take exactly their time. G04 P with a decimal point is seconds. Without
one, P is read per `dwell_p_without_decimal` (machine file profile). Unset means it is read as
milliseconds and reported as a stub. Tool change, spindle and coolant events take their model
times. M00 and M01 count as zero by default, and the result reports how many there were.
`StopHandling::kFixedSeconds` gives each stop `stop_seconds` instead. M01 counts only when
`optionalStopSwitch` is on.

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

## Stubs to fill (shop has not measured these)

| Field | Default used | Where the value will come from |
| --- | --- | --- |
| `axes.{x,y,z}.rapid_rate` | 25400 mm/min | Machine parameters page, or a timed long G00. A placeholder in `shop_haas_vmc.machine.json` |
| `axes.{x,y,z}.max_feed` | 12700 mm/min | Machine parameters page. Placeholder in the machine file |
| `axes.{x,y,z}.accel` | 2500 mm/s^2 | Parameters (accel/decel), or fit from stopwatch times (H5). No machine-file field yet |
| `axes.{x,y,z}.unknown_distance` | 250 mm (half the travel when travels are known) | Use a machine frame instead |
| `tool_change_seconds` | 4.2 s | Stopwatch: M06 alone, from block start to next block |
| `spindle_start_seconds` | 2.0 s | Stopwatch: M03 S<typical> from stop to the next block |
| `spindle_stop_seconds` | 1.5 s | Stopwatch: M05 |
| `spindle_speed_change_seconds` | 1.0 s | Stopwatch: S change while running |
| `spindle_reverse_seconds` | 3.0 s | Stopwatch: M03 to M04 while running |
| `coolant_on_seconds` | 0 s | Does the control wait after M08? |
| `stop_seconds` | 0 s | Operator time at M00/M01, if the shop wants it counted |
| `dwell_p_without_decimal` | milliseconds | Machine file `controller_profile` (unset for the shop) |

## Settings used (shop values, not stubs)

| Setting | Shop value | Effect |
| --- | --- | --- |
| 10 Limit rapid at 50 % | OFF | Caps the rapid override at 50 % when ON |
| 44 Min F in radius CC | 50 % | Floor on the inside-arc feed reduction in cutter comp |
| 57 Exact stop canned X-Y | OFF | No effect (rapids always end at rest) |
| 85 Max corner rounding | 0.254 mm | Junction deviation for corner speeds |

## Limits (known, for later)

- **Events scanned from text (interim).** The interpreter does not report G04, M00, M01, M08,
  or M03/M04 yet. `scanProgramEvents` reads the main program and puts each event before the
  first main-program motion at or after its line. That is exact for programs that run top to
  bottom. With M97/M98/M99, each event counts once at the first motion past its line, which
  may be early, and a note says so. Events inside M98 subprograms are not seen. **G82/G89
  hole-bottom dwells are not timed**, and a note says so. Fix: the interpreter emits these
  events (request in `tasks/V8.md`).
- Rigid-tap (G84) spindle reversal at the hole bottom is not timed. The feed moves are.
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
