# hsim setup fixtures (task V7)

Machine and job files in the formats of `docs/formats/hsim-setup.md`, version 4
(`hsim.machine/4`, `hsim.job/4`). The Haas machine files name the controller profile
`controllers/haas_classic.controller.json`; the K1 names its placeholder profile
`controllers/infimaker_k1.controller.json`.

`v3/` holds the version 3 originals the files were converted from (RFC 0011 card C5a, with
`tools/hsim:convert_v3_to_v4`): all machine files (also `fusion/` and `tests/hsim/machines/`) and
the jobs in `jobs/`. They are test data: the version 3 reader tests read them, and
`tests/hsim/parity:parity_v4_test` checks that each converted file is the converter's output of its
original and that the parity goldens are the same from the originals. The K1's /4 file was
written by hand (its /3 file names controller `fanuc`, which has no version 4 form). Edit the
version 4 files; the originals stay as they were.

> **No number here is a measurement of the shop's machine.** Do not treat any of these files as
> proof that a program is safe to run.

| file | what it is |
|---|---|
| `machines/shop_haas_vmc.machine.json` | The shop's Haas, **PLACEHOLDER**. The structure (table carries X on the saddle, saddle carries Y, head carries Z) is final; every number is listed in its `placeholders` array until the founder supplies the model, travels, rates, controller settings, and measured geometry. While any placeholder remains, `prerunCheck` reports `placeholder_data` ("cannot verify") for every run. Unknown controller settings (Setting 40 D measure, Setting 58 comp start-up, dwell P units) are `"unset"`, so the interpreter refuses the codes that need them. |
| `machines/infimaker_k1.machine.json` | The InfiMaker K1 desktop 5-axis (table-table B/C), **PLACEHOLDER** written before delivery for RFC 0010. The link tree is a guess (Y saddle carries the B trunnion, which carries the C platter; X and Z on the head side); every value from the manufacturer's published (unverified) specs or guessed is in `placeholders`. Its controller is the placeholder profile `controllers/infimaker_k1.controller.json` (every behaviour unset), and its `rotary` (B, C) and `rapid_path` are unset, so every run on it is "cannot verify". The tool changer, rotary feed modes, dynamic work offset, tool length at M6 and TCPC are not in the file yet (RFC 0010 proposes them as profile settings). |
| `machines/test_vmc.machine.json` | Synthetic test machine for `tests/hsim` (V9). Travels and spindle nose copy the V9 provisional setups. Invented numbers, no placeholders, so test runs can be "verified". Never use it for a real program. |
| `jobs/vise_basic.job.json`, `jobs/vise_tall.job.json`, `jobs/clamps_plate.job.json` | The three V9 provisional setups (`tests/hsim/setups/*.json`) converted to `hsim.job/3` (`g52_at_start: [0, 0, 0]`) (`tool_length_reference: tool_length`, H = gauge length), for `test_vmc`. Each job keeps the table as a fixture box, as V9 had it. |
| `fusion/` | Hand-written programs in the style of the shop's Fusion 360 post, with an inch test machine (`g53_ignores_length_offset: true`) and a five-tool vise job, for `tests/hsim/fusion_post_test.cc`. See `fusion/README.md` |
| `jobs/shop_template.job.json` | **TEMPLATE**, in inch, for `shop-haas-vmc`: the Haimer is reference tool T1 with H1 = 0 (`reference_tool`), other H values touched off on the table setter relative to it, G54 Z set with the Haimer on the part, a vise and two tools (T2, T3). Every value is a PLACEHOLDER (listed in its `placeholders`), so pre-run reports "cannot verify" until the founder fills it in from the control's offset pages. Copy it per job. |
| `jobs/shop_vacuum_template.job.json` | **TEMPLATE**, like `shop_template` but with the vacuum table instead of the vise: the vacuum plate (25 x 18 x 3/4 in, measured) under a 6 x 4 x 1/2 in stock and the vacuum switch box (photo estimates, taller than the stock top) on the table beside it. Where both sit relative to G54 changes per job, so both are PLACEHOLDERS. |

## What the founder needs to supply for the shop machine

From the machine and its documents: model, X/Y/Z travel in machine coordinates (read at each
limit), feed and rapid rates, spindle limit, pocket count, tool-change position, and the table,
spindle nose, and spindle head measured (or a drawing). From the control's settings pages:
control generation and software version, Setting 9 (units), Setting 40 (D as radius or
diameter), Setting 58 (cutter comp type), the G73 retract and G83 clearance settings, how
P without a decimal point is read, the arc end-point tolerance, the nesting limit for M97/M98,
and the shop's rules for H and D numbers. Replace each value, delete its `placeholders` entry,
and have the founder review the file.
