# Programs in the style of the shop's Fusion 360 post

> **Hand-written test data. Not output of the post, never run on a machine. Do not run them.**
> No number here is a measurement of the shop's machine.

The shop programs its Haas with Autodesk Fusion 360 and the post "SBHX HAAS (pre-NGC)"
(`docs/hsim/fusion-sbhx-post.md`). These programs were written by hand to look like what that
post writes with its default properties, so hsim can be tested against the block forms the shop
will load: inch, sequence numbers from N10 in steps of 5, header comments and a tool list, the
shop's `G103 P1` / `DPRNT[...]` / `G103 P0` status lines, the block-deleted tool check at the
start (`/ N.. T<n> M6`, `/ N.. M0`), `G53 G0 Z0.` retracts with G43 still active, a lone `T`
preload after each G43, `G1 ... F300.` for multi-axis rapids, `M1` before each tool change, and
the end with `G53 G0 Z0.`, `X<middle of the part>`, `G53 G0 Y0.`, `M30`. No text was copied from
the post.

They run in `tests/hsim/fusion_post_test.cc` through the product pipeline (V7 pre-run, V1/V6
interpreter, V4 machine simulation with FCL), with the block delete switch on and off.

| file | what it is |
|---|---|
| `test_vmc_inch_g53.machine.json` | The synthetic test machine (`test-vmc-synthetic`) with an inch control, `g53_ignores_length_offset: true` and `shop_rules.positioning_feed: 7620` (300 in/min: the programs' `G1 ... F300.` moves are checked as rapids against the stock). The G53 value is chosen for the test machine; the shop's file has it `"unset"` (question 9 in `docs/hsim/shop-haas-settings.md`) and the positioning feed as a placeholder (question 14) |
| `vise_fusion.job.json` | 4 x 2.5 x 0.75 in plate in a vise (the `tests/hsim/jobs/vise_inch.job.json` layout) with T2 1/2 in end mill, T3 spot drill, T4 #7 drill, T5 1/4-20 tap, T6 0.250 reamer; H = gauge length |
| `fusion_01_pocket_drill_tap.nc` | clean: helical entry, pocket contour with G41 D2, spot (G81), peck drill (G83 Q) with through-spindle coolant (M88/M89), rigid tap (G84) |
| `fusion_02_face_bore_peck_tap.nc` | clean: facing with `G1 F300.` links, G82 P dwell (ms), G73 Q, G83 I J K, M88 + M8, G85 ream, G89 P dwell, `G94 G4 P1000`, same-tool operations linked with `G1 X Y F300.`, chip-breaking tap series (`G99 G84`, `X Z`, `G98 X Z`) |
| `fusion_03_g28_retract_g0_rapids.nc` | clean: the post with the G28 and G0 options and no tool check, preload or M1 (`G28 G91 Z0.` / `G90` retracts, multi-axis `G0`) |
| `fusion_f01_drill_into_vise_base.nc` | fault: a G83 depth typed as -1.3 drills into the vise base; must be `fixture_contact` on the G83 line |
| `tests/hsim/faults/f36_fusion_positioning_feed_into_stock.nc` | fault (V9 F36, kept with the fault set): the link to a second slot is `G1 X3. Y1.75 Z-0.1 F300.` through uncut stock; must be `rapid_into_stock` ("positioning feed") on that line |
| `fusion_r01_probe_g65.nc` ... `fusion_r06_g95_tapping.nc` | refused on the line of the code hsim does not model: G65 probing, `#3006` message, `G154 P1` on 9.24F, G47 serial engraving with a DPRNT of a macro variable, parametric feeds (`#100=`, `F#100`), G95 tapping |

The `.nc` files were numbered with a small script (blocks get N10, N15, ...; comment, DPRNT and
blank lines get none, as the post does).
