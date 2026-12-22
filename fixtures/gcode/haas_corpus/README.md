# Haas dialect corpus (V6)

Programs in the Haas mill dialect for the hsim interpreter (task V6, decision 0009).

**These programs are hand-written and have never been run or verified on a machine.** They
exercise interpreter features (cutter compensation, M97 local subroutines, M98 subprograms);
they are not proof that any program is safe to run, and their expected tool paths in
`engine/sim/interp/haas_dialect_test.cc` were computed by hand.

Real shop programs (V6 "Done when": at least 30, supplied by the founder) go here too, each
with a note saying where it came from and whether it ran on the machine.

| File | What it exercises |
| --- | --- |
| `O00101_profile_g41.nc` | G41 outside profile of a 40 x 40 square, Type A / B start-up, G40 lead-out |
| `O00102_local_sub_drill.nc` | M97 P1000 local subroutine holding hole positions for G81 and G83 |
| `O00103_main_m98.nc` + `O01000.nc` | M98 P1000 called twice; compensation started and cancelled inside the subprogram |
| `O00104_pocket_arc_corners.nc` | G42 inside wall of a pocket with R8 corner arcs (inside arcs offset to R3 with a 10 mm tool) |
| `O00105_bolt_patterns.nc` | G81 L0 then G70 bolt-hole circle (6 holes); G83 L0 then G71 bolt-hole arc (3 holes) |
| `O00106_boring_g76_g77.nc` | G76 fine bore (P dwell, Q shift) at two holes; G77 back bore (R below the part, bore up to Z) |
| `O00107_circular_pocket_g13.nc` | G13 circular pocket, I only, three G91 Z steps with L3; G53 G49 Z0 at the end |
| `O00108_peck_ijk_dwell.nc` | G82 with an integer P dwell, G04 P1.5, G83 with I/J/K pecks |

Machine-profile values the tests assume (to be confirmed on the shop's control): D registers
hold the diameter (Setting 40), and the start-up type is given per test. O00106 assumes Setting 27
(G76/G77 shift direction) is X-, as on the shop's settings page. O00107's G13 path uses the
interpreter's assumed lead-in (`CircularPocketPath::kAssumedSemicircleLeadIn`), which must be
checked against the control's own graphics before it is trusted.
