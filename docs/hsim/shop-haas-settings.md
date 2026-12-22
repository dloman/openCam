# Shop Haas: control settings

Status: read from photos of the control's settings pages, 2026-12-21 (task H5, first part).
Applies to: `fixtures/hsim/machines/shop_haas_vmc.machine.json`.

The control is a classic Haas control (CRT, settings numbered up to 118). **It is set to inch
(Setting 9).** Everything in the hsim setup files is in mm, so the inch values on the screen
are converted here (1 in = 25.4 mm). The machine's serial number (Setting 26) is not recorded
in the repository.

Not yet seen: the software version (diagnostics page), and settings 89–102, 105–107 and 113.
These may not exist on this software version, or may be on a page that wasn't photographed.
The parameter pages (travel limits, rapid and feed rates) and the offset pages are still to come.

## Settings the simulator uses

| Setting | Screen value | In the machine file | Effect in hsim |
| --- | --- | --- | --- |
| 9 Dimensioning | INCH | `power_up_units: inch` | Programs start in inch. G20 is accepted, and G21 is "cannot verify" at its line, because the control would read its offsets in different units than the program |
| 15 H & T code agreement | ON | `shop_rules.h_must_match_t: true` | The control alarms when H differs from T, so hsim reports an H that is not the tool number as an error |
| 22 Can cycle delta Z | 0.0100 in | `g73_retract: 0.254`, `g83_clearance: 0.254` | G73 retracts 0.254 mm after each peck. G83 rapids back down to 0.254 mm above the last peck. The G83 use is an assumption for the machinist to confirm, so it stays in the placeholder list |
| 28 Can cycle act w/o X/Y | ON | (interpreter behaviour) | A G81–G89 block without X/Y drills at the current position. The interpreter already does this |
| 29 G91 non-modal | OFF | (interpreter behaviour) | G91 stays active until G90, which is what the interpreter does |
| 40 Tool offset measure | DIAMETER | `d_offset_measure: diameter` | D values are diameters; comp uses half |
| 43 Cutter comp type | A | `comp_startup: type_a` | The tool enters and leaves comp perpendicular to the first and last contour element |
| 52 G83 retract above R | 0.0051 in | `g83_retract_above_r: 0.12954` | Each G83 chip-clearing retract goes 0.130 mm above R |
| 58 Cutter compensation | FANUC | `comp_style: fanuc` | Matches the comp the interpreter models |
| 30, 78 4th / 5th axis enable | OFF | three-axis machine | No rotary axis words are accepted |
| 45–48, 80 Mirror image | all OFF | (none) | Mirror image is not modelled; all off matches |
| 71, 72 Default G51 scale / G68 rotation | 1.000 / 0.000 | (none) | G51 and G68 are refused by the interpreter |

## Settings recorded, not modelled

| Setting | Screen value | Why it does not change the check today |
| --- | --- | --- |
| 85 Max corner rounding | 0.0100 in (0.254 mm) | The control may cut inside a programmed corner by up to 0.254 mm. That is less than the 2 mm near-miss band, so a contact it could cause shows as a near miss |
| 49 Skip same tool change | ON | M06 with the same tool in the spindle does nothing. hsim treats every M06 as a tool change, so it may refuse a rapid after M06 that is in fact safe, but it never misses a contact |
| 64 T OFS meas uses work | ON | Changes what the TOOL OFFSET MESUR key stores as H. hsim takes G54 and H as entered, but see the question below |
| 33 Coordinate system | HAAS | Affects G52 and G92. Both are refused by the interpreter until V6 models them |
| 27 G76/G77 shift dir | X- | G76/G77 boring cycles are not modelled yet (V6) |
| 35 G60 offset | 0.3000 in | G60 is refused |
| 44 Min F in radius CC | 50 % | Feed only (cycle time, V8) |
| 57 Exact stop canned X-Y | OFF | Timing only (V8) |
| 10 Limit rapid at 50 % | OFF | Timing only (V8) |
| 56 M30 restore default G | ON | Matters only for a program run twice in a row |
| 42 M00 after M06 | OFF | No stop after tool changes |
| 31 Reset program pointer | ON | Operator behaviour |
| 3, 4, 5 3D graphics, rapid path, drill point | ON | The control's own graphics settings. See the note below |
| 7 Parameter lock | ON | Parameters can still be read, just not changed |
| 81 Tool at powerdown | 1 | Tool changer behaviour at power-off |
| 116 Pivot length, 117 G143 global offset | 0 | Five-axis only |
| RS-232 (11–14, 24, 25, 37, 41) | 38400 baud, even, 1 stop, 8 data, XMODEM, LF only | For sending programs to the machine, not for simulation |

## Questions for the machinist

1. **How are tool lengths set?** With Setting 64 ON, the H values may include the work offset's
   Z, and G54 Z may be zero. hsim places the stock from G54 and the tool tip from the gauge
   length in the tool list. It assumes H equals the gauge-line-to-tip length. If the shop's H
   values are touch-off readings (negative numbers), hsim would put the tool in the wrong
   place. A photo of the tool offset page and the work offset page for one job would settle it.
2. **Does G83 rapid back down to Setting 22 above the last peck?** (See Setting 22 above.)
3. **What software version is on the diagnostics page?**

## The control's graphics mode

Settings 3–5 show that the control has the classic Haas graphics mode, which plots the
programmed path. It does not show the machine, the vise, the tool holder or the stock, and
it checks no collisions. hsim's checks (fixtures, holder and shank, spindle nose, travel limits,
offsets) are the ones the control does not have.
