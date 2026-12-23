<!-- SPDX-License-Identifier: AGPL-3.0-or-later -->
<!-- Copyright (C) 2026 The cam contributors -->
# Shop Haas VF-3: machine-day checklist

Print this and take it to the machine. Every blank is a value that hsim still treats as a
placeholder (`fixtures/hsim/machines/shop_haas_vmc.machine.json`, `fixtures/hsim/jobs/shop_template.job.json`),
so until it is filled in, hsim reports "cannot verify". Work top to bottom: the sections
follow the machine's state. Write values in **inch, exactly as the control shows them**. Tape
readings to the nearest 1/16 in are fine unless the line says otherwise.

The background for each item is in [shop-haas-settings.md](shop-haas-settings.md) (question
numbers in brackets).

Safety: the MDI tests in section 4 move the machine. Do them with the machinist, the table
clear, the feed override low, and a hand on FEED HOLD.

## 1. Before power-up (doors open, machine off)

- [ ] Vacuum table on today? Note if it is, and roughly where it sits (inch from the table's
      left and front edges): `______ / ______`
- [ ] Photograph the carousel pockets: which pockets hold a tool, and anything long or wide
      (face mills, long drills, boring heads).

## 2. Power-up and home (POWER UP / RESTART, then ZERO RET all axes)

- [ ] With Z at home: tape from the **table top to the spindle nose face**: `______ in`
      (confirms the photo estimate of 23 1/8 in) [15]
- [ ] Same Z: table top to the **bottom of the carousel pocket blocks**: `______ in`
      (photo estimate 22 1/4 in) [15]
- [ ] Machine position at home on the POS page (MACHINE column) X `______` Y `______` Z `______`

## 3. Photos of the control screens (no motion)

Photograph each page whole; keep the photos out of the public repo if a page shows job names.

- [ ] **TOOL OFFSET page, every row (1 to 20)**: H geometry, H wear, D geometry, D wear. All
      rows, not only today's tools: hsim uses the other rows to size the tools left in the carousel.
- [ ] **WORK ZERO OFFSET page**: G54 to G59 (and G52 if shown).
- [ ] The **Haimer's length**, if the warm-up macro stores it (a macro variable or a note).
      Otherwise: H of one tool plus its real length (holder catalogue gauge length + measured
      stick-out) gives it; two tools should agree within 0.002 in. [1]

## 4. MDI tests (with the machinist)

- [ ] **G53 with a length offset** [9]: `T2 M06`, `G90 G54 G43 H02 Z2.` (with nothing under the tool), then `G53 G0 Z0.`
      Does it alarm (overtravel), or go to machine Z0? Does POS (MACHINE) show Z0 after?
      Result: `__________________________`
- [ ] **G28 and the length offset** [4]: with G43 H02 active, `G91 G28 Z0.`, then `G90`. Does the
      POS page still show the offset? Result: `__________________________`
- [ ] **G12/G13 path** [6]: in graphics mode (Setting 3/4 graphics), `G13 I0.6 D0 F20.` with the
      cutter-comp D at 0. Sketch the lead-in: `__________________________`
- [ ] **Boring bar after M19** [7]: load the boring bar, `M19`. Which way does the insert point
      (toward +X, −X, +Y, −Y)? `______`

## 5. Jogging (handle, low speed)

- [ ] **Travel limits** (POS page, MACHINE column), jog slowly to each soft limit:
      X− `______` X+ `______` Y− `______` Y+ `______` Z− `______` Z+ `______`
- [ ] Which way does the table move for +X? `______` For +Y (toward or away from you)? `______`
- [ ] **Carousel parked, Z home:** tape from the spindle axis to the nearest point of the
      carousel rim, along −X: `______ in` (photo estimate 7 1/2 in) [15]

## 6. Tape measurements (machine stopped, E-stop in)

- [ ] **P-Cool nozzle box** on the right of the head [17]: width (X) `______`, depth (Y) `______`,
      its bottom above the spindle nose face `______`, spindle axis to its near (left) side `______`
- [ ] **Coolant lines**: how far below the nose face the lowest hanging line reaches: `______`
- [ ] **Spindle nose**: largest diameter near the face `______`, and how far above the face that
      diameter starts `______`
- [ ] **Spindle head housing** (the block above the nose): width X `______`, depth Y `______`, its
      bottom above the nose face `______`
- [ ] **Table**: length (X) `______`, width (Y) `______`. Tool setter stylus: from the table's
      right edge `______`, from its rear edge `______`, top above the table `______` [16]

## 7. Stopwatch (cycle time only, not safety)

- [ ] Tool-to-tool M06 `______ s`   - [ ] M03 to full speed (S8000) `______ s`
- [ ] M05 to stop `______ s`

## 8. One posted program

- [ ] Post one real job from Fusion with the shop's usual settings and keep the `.nc` file. It
      settles the G53/G28 question, the post options, and what the `/` block-delete lines look
      like [9, 13]. It stays out of the public repo; only facts about its format go in.

## 9. Ask the machinist

- [ ] Are tools ever loaded into the carousel without being touched off? (Then their H is
      stale or 0 and hsim cannot see them.)
- [ ] Largest tool the carousel takes: diameter `______`, length `______`
- [ ] Does the control accept DPRNT and `#3006` messages? [8, 11] Is G187 known on 9.24F? [10]
- [ ] Is D always the tool number in this shop? (`shop_rules.d_must_match_t`)

When done, send the photos and this sheet; each value goes into the machine or job file and
its placeholder entry is deleted.
