<!-- SPDX-License-Identifier: AGPL-3.0-or-later -->
<!-- Copyright (C) 2026 The cam contributors -->
# hsim on real-size programs

Status: 2026-12-23. How long hsim takes, and how much memory it needs, on programs the size of
the shop's Fusion 360 output (10k to 300k lines), and what limits remain. Every hsim test program
before this was under 45 lines.

## The programs

`tests/hsim/large_program.{h,cc}` generates them (our own code, written from
`docs/hsim/fusion-sbhx-post.md` only; **not** post output, never run on a machine). They are inch
programs in the shape of the shop's post: DPRNT notes, a block-deleted tool check, `G43 Z.. H..`,
`M1`, `G53 G0 Z0.` retracts with G43 active, multi-axis positioning as `G1 ... F300.`, a lone
`T<next>` preload, sequence numbers on every block, four decimals on every coordinate. Each has:

1. adaptive-style clearing with a 1/2 in flat end mill: helical ramp (G3), then trochoidal loops
   of short G1 moves, row by row and level by level, in a 3 x 1.5 in pocket; between levels a
   `G0 Z` retract and a `G1 X.. Y.. F300.` positioning move (checked as a rapid by V4);
2. a 3D parallel finish with a 1/4 in ball end mill over a dome: zig-zag rows of G1 X Y Z moves
   of 0.003 in (0.076 mm, 10k) or 0.002 in (0.051 mm, 100k and 300k);
3. spot drilling (G81) and 4. peck drilling (G83) of a row of holes in the border.

| preset | lines | bytes | motions | adaptive levels | finish rows x points | holes |
| --- | --- | --- | --- | --- | --- | --- |
| `1k` | 2,160 | 43 kB | 2,166 | 1 | 6 x 55 (1.27 mm steps) | 6 |
| `10k` | 10,120 | 223 kB | 10,420 | 1 | 6 x 917 | 20 |
| `100k` | 103,589 | 2.3 MB | 104,729 | 2 | 51 x 1,375 | 60 |
| `300k` | 304,590 | 7.0 MB | 306,990 | 3 | 157 x 1,375 | 120 |

They run on `fixtures/hsim/fusion/test_vmc_inch_g53.machine.json` with
`tests/hsim/jobs/vise_fusion_large.job.json` (the Fusion test plate and vise, plus T7 ball end
mill) and **all verify** (no issue but the 39 interpreter notes for DPRNT and G103).

How to measure (manual; nothing here gates):

```
bazel run -c opt //tests/hsim:large_program_bench -- --preset 100k          # native, through hsim_run
bazel run -c opt //tests/hsim:large_program_bench -- --preset 10k --either  # block delete "either"
bazel run -c opt //tests/hsim:large_program_bench -- --preset 10k --write /tmp/p10k.nc --no-run
```

The bench calls `hsim_run`, the call the web app makes, and prints the time of each stage (from
`hsim_set_progress`), peak RSS, the result sizes and hashes of the JSON and blob (to compare runs
byte for byte). For WebAssembly, the same programs were run under Node.js through
`app/web/hsim_call.js` with the `-c opt` wasm build (`//tools/wasm:hsim_wasm`).
`//tests/hsim:large_program_test` is the regression in the test suite: the 10k program verifies,
and a short-flute variant keeps its 13 shank contacts.

## Results

Apple M-series laptop, macOS, one run each; times vary by about 15 % from run to run. "Before"
is `hsim-integration` at e076b94, "after" is with the two fixes below. Results (JSON and blob) are
byte-identical before and after for every program here.

| program | native before | native after | wasm (Node) before | wasm after | native peak RSS | wasm heap |
| --- | --- | --- | --- | --- | --- | --- |
| 1k | 3.8 s | 3.8 s | not run | 5.7 s | 0.71 GB | 0.65 GB |
| 10k | 9.4 s | 9.2 s | 16.5 s | 12.2 s | 0.76 GB | 0.73 GB |
| 100k | 30.4 s | 22.0 s | 42.9 s | 29.8 s | 0.80 GB | 0.70 GB |
| 300k | 56.3 s | 26.4 s | 72.4 s | 43.0 s | 0.67 GB | 0.58 GB |
| 10k, block delete "either" (two runs) | 17.5 s | 16.5 s | 23.7 s | 22.8 s | 1.0 GB | 0.83 GB |
| 1k, short flutes (110 shank contacts) | 135 s | 71 s | 202 s | 110 s | see below | 0.73 GB |

Native times are back-to-back runs of the two builds. The wasm runs used the programs as
generated before the positioning-feed link between adaptive levels was added (one line fewer per
level); the wasm "before" runs shared the machine with other work and are slower than an idle run
would be.

Result sizes of the clean programs: JSON 29-32 kB (the issue list holds only the notes), blob
7.8 MB (10k), 22 MB (100k), 51 MB (300k): per-motion arrays and the machine timeline.

Where the time goes (native, after; 100k / 300k): setup and pre-run 0.05 / 0.16 s, interpreter
0.07 / 0.24 s, cycle time 0.02 / 0.04 s, display 0.5 / 0.7 s, result writing < 0.02 s; the rest is
V4. Inside V4:

- **Level-2 sweeps** (FCL), about 600 / 1,200 of them, ~20 ms each: 10 per drilled hole (200,
  600 and 1,200 sweeps for 20, 60 and 120 holes). They are the rapids of the drilling cycles
  (G83 pecks back into a hole) against a stock mesh exported before the hole was
  drilled: the sweep finds the "contact", bisects it to 1e-9 of the move (~30 steps), and V2's
  test on the current height map then clears it. Level 1 skips the exact sweep for every other
  motion. 14 / 21 s before the fixes, unchanged by them.
- **Height-map removal** (V2, every motion): most of the 7 / 24 s the native times dropped by
  (fix 2); the display stage replays the same removals (2.1 / 5.6 s -> 0.5 / 0.7 s).
- **Stock mesh uploads**: 4 per program (tool changes and every 2,000 mm^3 removed); the mesh of
  this plate at 0.25 mm cells has up to 450k triangles and each upload rebuilds FCL's
  bounding-volume hierarchy, ~0.6 s.

Memory: the peak is set by the stock mesh in the collision world (FCL keeps 2 bounding volumes of
256 bytes per triangle; the old and the new copy coexist while a refresh is uploaded, ~0.3 GB
each) and by the interpreter's motions (about 1.3 kB per motion: 0.4 GB at 300k). The WebAssembly
heap stays under 0.85 GB for every program here (limit 4 GB). The native macOS peak RSS of the
short-flute program varies from run to run between 1.3 and 6.4 GB, but its live heap stays under 0.6 GB: the macOS allocator
keeps the freed 0.2-0.3 GB blocks of each upload mapped; the WebAssembly heap (dlmalloc) reuses
them (0.73 GB).

## Fixes (2026-12-23)

Each keeps every result byte-identical; the arguments are in the code for review.

1. **V4: no second export of an unchanged stock** (`machine_sim.cc`, `refreshStock`). On a
   non-flute contact `confirmStock` exports and uploads the stock, then `ownCut`'s first piece
   exported the same height-map snapshot again. When the snapshot is the one of the last
   export, the refresh is recorded as before (snapshot list, mesh index) and the geometry kept.
   Short-flute program 135 s -> 71 s.
2. **V2: skip cells the tool cannot cut** (`heightmap_stock.cc`, `lowestBound`). Before sampling
   the profile over a cell, a lower bound on what the sampling can return (lowest tip Z plus the
   least profile offset at the cell's distance from the segment) is compared with the cell's
   height; if it reaches the height the cell cannot change. Property test and a dense-finish
   reference test in `heightmap_stock_test.cc`. 300k program 56.3 s -> 26.4 s.

Checked and left: the FCL adapter's mesh preparation (`prepare`, maps for welding and edge
checks): rewriting it with sorted vectors gained under 10 % of the upload time, not worth a change
to tier-1 code.

## Known limits

- **A contact on most motions is slow.** Each such motion re-exports and re-uploads the stock
  (the contact must be confirmed on the current stock, and `ownCut` re-checks the shank or holder
  against the motion's own cut): about 0.8 s per motion natively, 1 s in the browser. A 100k-line
  program with a systematic shank or holder contact (stick-out too short for the depth) would run
  for hours before showing "issues found". Not changed here: any shortcut (stopping after N
  errors, not confirming repeated contacts) changes the issue list and, for stopping early, can
  hide a later "cannot verify"; it needs a founder decision.
- **Issue floods make huge results.** Every flagged motion adds 0.7-1.2 kB of JSON. The 300k
  program with its finish at F700. (above the positioning feed, so every finishing move is a
  rapid into the stock, and above max_feed) gives 279,202 issues, a 211 MB JSON, and takes
  271 s natively (each contact computes its exact contact point). The WebAssembly engine
  completes it (548 s under Node, heap 1.34 GB, the 211 MB JSON then copied into a JavaScript
  string); the browser app, which lists every issue, was not tried with it. A cap or a summary per kind would be an API change (`hsim_api.h` revision)
  and is not made here.
- **Block delete "either"** runs the whole check twice: twice the time.
- **Native and WebAssembly results differ in the last digits** (found here, not caused by these
  changes: the same at e076b94). On the short-flute programs the issues, kinds and lines agree,
  but contact points and distances differ in the 12th digit, and for two contacts at distance 0
  a different touching point is reported (any touching point is allowed by the port). Native
  arm64 builds probably fuse multiply-adds; WebAssembly does not. Browsers all run the same
  WebAssembly, so G5 (determinism across browsers) is not affected; a native tool comparing its
  JSON with the browser's would see the difference.
- Sequence numbers above N99999 (N goes to 1.5 million in the 300k program) are accepted. Whether
  the shop's post wraps them and what the 1997 control does with them is not known.
- Programs this size do not fit the 1997 control's memory and are drip-fed; hsim checks the file,
  not the transfer.
