# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Unit tests for the Haas post (package O3). Run on a host Python 3.11+:
  cd post/posts/haas && python3 -m unittest discover -s tests -t tests
and inside the sandbox by //tests/golden/haas:haas_golden_test.
"""
import dataclasses
import importlib.util
import math
import unittest

import fixture_streams as fx
from fixture_streams import DRILL68, FLAT10, TAP_M8

import campost
from campost import (Circular, Comment, Coolant, Cycle, Dwell, Linear, ProgramEnd,
                     ProgramStart, Rapid, SectionEnd, SectionStart, Spindle, Vec2, Vec3)

_spec = importlib.util.spec_from_file_location("haas_post", fx.POST_FILE)
haas = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(haas)


def run(records, machine=None, **props):
  post = haas.Post()
  post.machine = machine or fx.generic_haas_vmc()
  post.properties = {k: str(v) for k, v in props.items()}
  for r in records:
    post.handle(r)
  return post.program_text(), post.warnings()


def lines(records, **kw):
  return run(records, **kw)[0].splitlines()


def start(tool=FLAT10, rpm=9549.0, name="1234"):
  return [ProgramStart(name, "TEST", True), SectionStart("op", "Op", "G54", "xy"), tool,
          Spindle(rpm, True), Rapid(Vec3(0.0, 0.0, 25.0)), Rapid(Vec3(0.0, 0.0, 5.0))]


END = [SectionEnd(), ProgramEnd()]


def tap_cycle(f=1.25 * 600.0, **changes):
  c = Cycle("tap_right", 25.0, 5.0, -15.0, 0.0, 0.0, f, True, (Vec2(10.0, 10.0),))
  return dataclasses.replace(c, **changes)


class FixtureStreams(unittest.TestCase):

  def test_every_fixture_posts_without_warnings_and_deterministically(self):
    for name, make in fx.STREAMS.items():
      with self.subTest(name):
        a, warnings = run(make())
        b, _ = run(make())
        self.assertEqual(a, b)
        self.assertEqual(warnings, [])
        self.assertTrue(a.startswith("%\nO0100"))
        self.assertTrue(a.endswith("G28 G91 Z0.\nG90\nM30\n%\n"))

  def test_safe_start_and_tool_list_come_before_motion(self):
    out = lines(fx.two_tools())
    self.assertEqual(out[5:8], ["(T3 D=6.8 - 6.8MM CARBIDE DRILL 140DEG)",
                                "G90 G17 G40 G49 G80 G94 G21", "(SPOT)"])
    self.assertEqual(out[4], "(T2 D=10. - 10MM 90DEG SPOT DRILL)")

  def test_tool_change_block_order(self):
    out = lines(fx.simple_contour())
    i = out.index("T1 M06 (10MM 3FL CARBIDE FLAT END MILL)")
    self.assertEqual(out[i + 1:i + 3], ["G00 G90 G54 X-15. Y-5. S9549 M03", "G43 H01 Z25. M08"])

  def test_second_tool_stops_spindle_and_retracts_first(self):
    out = lines(fx.two_tools())
    i = out.index("T3 M06 (6.8MM CARBIDE DRILL 140DEG)")
    self.assertEqual(out[i - 5:i], ["G80", "M05", "G28 G91 Z0.", "G90", "(DRILL)"])
    self.assertEqual(out[i + 1:i + 3], ["G00 G90 G54 X15. Y15. S5617 M03", "G43 H03 Z25."])

  def test_peck_cycle_matches_draft_layout(self):
    out = lines(fx.drill_cycle())
    i = out.index("G99 G83 X15. Y15. Z-18. R2. Q3. F674.")
    self.assertEqual(out[i + 1:i + 5], ["X85.", "Y45.", "X15.", "G80"])


class MachineLimits(unittest.TestCase):

  def test_spindle_clamped_to_machine_maximum_with_warning(self):
    text, warnings = run(start(rpm=15000.0) + END)
    self.assertIn("S12000 M03", text)
    self.assertNotIn("S15000", text)
    self.assertEqual(len(warnings), 1)
    self.assertIn("clamped", warnings[0])

  def test_spindle_over_maximum_refused_without_clamping(self):
    with self.assertRaises(campost.Unsupported):
      run(start(rpm=15000.0) + END, clamp_spindle="false")

  def test_arcs_split_at_machine_max_sweep(self):
    full = Circular(Vec3(5.0, 0.0, -1.0), Vec3(0.0, 0.0, 0.0), "xy", True, 0, 500.0)
    recs = start() + [Linear(Vec3(5.0, 0.0, -1.0), 300.0), full] + END
    arcs_pi = [l for l in lines(recs) if l.startswith(("G03", "X-5.", "X5."))]
    self.assertEqual(arcs_pi, ["G03 X-5. Y0. I-5. J0. F500.", "X5. Y0. I5. J0."])
    quarter = fx.generic_haas_vmc(capabilities={"max_arc_sweep": math.pi / 2})
    out = [l for l in lines(recs, machine=quarter) if " I" in l]
    self.assertEqual(len(out), 4)

  def test_absolute_arc_centers_refused(self):
    m = fx.generic_haas_vmc(capabilities={"arcs_ijk_incremental": False})
    recs = start() + [Linear(Vec3(5.0, 0.0, -1.0), 300.0),
                      Circular(Vec3(-5.0, 0.0, -1.0), Vec3(0.0, 0.0, 0.0), "xy", True, 0, 500.0)]
    with self.assertRaises(campost.Unsupported):
      run(recs + END, machine=m)

  def test_tool_number_beyond_capacity_refused(self):
    big = dataclasses.replace(FLAT10, number=21, h=21)
    with self.assertRaises(campost.Unsupported):
      run(start(tool=big) + END)

  def test_cycle_not_listed_by_machine_is_expanded(self):
    m = fx.generic_haas_vmc(capabilities={"cycles": ("G81",)})
    out = lines(fx.drill_cycle(), machine=m)
    self.assertFalse(any("G83" in l for l in out))
    self.assertIn("G01 Z-1. F674.", out)


class Tapping(unittest.TestCase):

  def test_rigid_tap_writes_s_alone_before_g84(self):
    out = lines(start(tool=TAP_M8, rpm=600.0) + [tap_cycle()] + END)
    i = out.index("S600")
    self.assertEqual(out[i + 1], "G98 G84 X10. Y10. Z-15. R5. F750.")
    self.assertEqual(out[i + 2:i + 4], ["G80", "M05"])
    self.assertFalse(any("M29" in l for l in out))

  def test_tap_feed_must_match_pitch_times_speed(self):
    with self.assertRaises(campost.InvalidRecord):
      run(start(tool=TAP_M8, rpm=600.0) + [tap_cycle(f=700.0)] + END)

  def test_tap_with_clamped_spindle_refused(self):
    recs = start(tool=TAP_M8, rpm=13000.0) + [tap_cycle(f=1.25 * 13000.0)] + END
    with self.assertRaises(campost.InvalidRecord):
      run(recs)

  def test_tap_with_counterclockwise_spindle_refused(self):
    recs = start(tool=TAP_M8, rpm=600.0)
    recs[3] = Spindle(600.0, False)
    with self.assertRaises(campost.InvalidRecord):
      run(recs + [tap_cycle()] + END)

  def test_left_hand_tap_not_on_machine_is_refused_unless_floating_expansion_allowed(self):
    recs = start(tool=TAP_M8, rpm=600.0)
    recs[3] = Spindle(600.0, False)
    recs += [tap_cycle(type="tap_left")] + END
    with self.assertRaises(campost.InvalidRecord):
      run(recs)
    out = lines(recs, allow_tap_expansion="true")
    self.assertIn("S600 M03", out)  # reversed at the bottom by the expansion
    self.assertFalse(any("G74" in l for l in out))

  def test_peck_tapping_refused(self):
    with self.assertRaises(campost.Unsupported):
      run(start(tool=TAP_M8, rpm=600.0) + [tap_cycle(peck=2.0)] + END)


class Cycles(unittest.TestCase):

  def test_g98_cycle_first_moves_to_record_clearance(self):
    c = Cycle("drill", 25.0, 2.0, -5.0, 0.0, 0.0, 300.0, True, (Vec2(0.0, 0.0),))
    out = lines(start() + [c] + END)  # tool at Z5 before the cycle
    i = out.index("G00 Z25.")
    self.assertEqual(out[i + 1], "G98 G81 X0. Y0. Z-5. R2. F300.")

  def test_cycle_starting_below_r_refused(self):
    c = Cycle("drill", 25.0, 10.0, -5.0, 0.0, 0.0, 300.0, False, (Vec2(0.0, 0.0),))
    with self.assertRaises(campost.InvalidRecord):
      run(start() + [c] + END)  # tool at Z5, R at 10

  def test_dwell_only_on_g82_and_zero_dwell_becomes_g81(self):
    c = Cycle("peck_full", 25.0, 2.0, -5.0, 1.0, 0.5, 300.0, False, (Vec2(0.0, 0.0),))
    with self.assertRaises(campost.Unsupported):
      run(start() + [c] + END)
    d = Cycle("drill_dwell", 25.0, 2.0, -5.0, 0.0, 0.0, 300.0, False, (Vec2(0.0, 0.0),))
    self.assertIn("G99 G81 X0. Y0. Z-5. R2. F300.", lines(start() + [d] + END))

  def test_repeated_hole_still_has_an_axis_word(self):
    c = Cycle("drill", 25.0, 2.0, -5.0, 0.0, 0.0, 300.0, False,
              (Vec2(0.0, 0.0), Vec2(0.0, 0.0)))
    out = lines(start() + [c] + END)
    i = out.index("G99 G81 X0. Y0. Z-5. R2. F300.")
    self.assertEqual(out[i + 1:i + 3], ["X0.", "G80"])

  def test_after_g80_next_move_states_motion_and_all_axes(self):
    c = Cycle("drill", 25.0, 2.0, -5.0, 0.0, 0.0, 300.0, False, (Vec2(0.0, 0.0),))
    out = lines(start() + [c, Rapid(Vec3(0.0, 0.0, 25.0))] + END)
    i = out.index("G80")
    self.assertEqual(out[i + 1], "G00 X0. Y0. Z25.")


class Safety(unittest.TestCase):

  def test_motion_before_first_tool_refused(self):
    with self.assertRaises(campost.InvalidRecord):
      run([ProgramStart("1", "", True), Rapid(Vec3(0.0, 0.0, 10.0))])

  def test_feed_move_first_after_tool_change_refused(self):
    recs = [ProgramStart("1", "", True), SectionStart(), FLAT10, Spindle(1000.0, True),
            Linear(Vec3(0.0, 0.0, 10.0), 100.0)]
    with self.assertRaises(campost.InvalidRecord):
      run(recs)

  def test_feed_move_with_spindle_stopped_refused(self):
    recs = start() + [Spindle(0.0, True), Linear(Vec3(0.0, 0.0, 0.0), 100.0)]
    with self.assertRaises(campost.InvalidRecord):
      run(recs)

  def test_length_offset_zero_refused(self):
    with self.assertRaises(campost.InvalidRecord):
      run(start(tool=dataclasses.replace(FLAT10, h=0)) + END)

  def test_program_number_rules(self):
    for name in ("ABC", "0", "100000", "9001"):
      with self.subTest(name), self.assertRaises(campost.Unsupported):
        run(start(name=name) + END)

  def test_unsupported_coolant_refused(self):
    for mode in ("mist", "air"):
      with self.subTest(mode), self.assertRaises(campost.Unsupported):
        run(start() + [Coolant(mode)] + END)

  def test_unknown_work_offset_refused_and_extended_offset_mapped(self):
    recs = start()
    recs[1] = SectionStart("op", "Op", "G59.1", "xy")
    with self.assertRaises(campost.Unsupported):
      run(recs + END)
    recs[1] = SectionStart("op", "Op", "G54.1 P7", "xy")
    self.assertIn("G00 G90 G154 P7 X0. Y0. S9549 M03", lines(recs + END))

  def test_work_offset_change_needs_a_rapid(self):
    recs = start() + [SectionEnd(), SectionStart("op2", "Op2", "G55", "xy"),
                      Linear(Vec3(1.0, 0.0, 5.0), 100.0)]
    with self.assertRaises(campost.InvalidRecord):
      run(recs)
    recs[-1] = Rapid(Vec3(1.0, 0.0, 5.0))
    self.assertIn("G00 G55 X1.", lines(recs + END))


class Coolants(unittest.TestCase):

  def test_coolant_restored_on_next_tool_when_left_on(self):
    recs = start() + [Coolant("flood"), SectionEnd(), SectionStart("op2", "Op2", "G54", "xy"),
                      DRILL68, Spindle(5000.0, True), Rapid(Vec3(1.0, 1.0, 25.0))] + END
    out = lines(recs)
    i = out.index("T3 M06 (6.8MM CARBIDE DRILL 140DEG)")
    self.assertEqual(out[i - 5:i - 1], ["M09", "M05", "G28 G91 Z0.", "G90"])
    self.assertEqual(out[i + 2], "G43 H03 Z25. M08")
    self.assertEqual(out[-3:], ["G90", "M30", "%"])
    self.assertIn("M09", out[i + 2:])

  def test_through_spindle_coolant(self):
    out = lines(start() + [Coolant("through_tool"), Coolant("flood"), Coolant("off")] + END)
    self.assertEqual(out[out.index("M88") + 1:out.index("M88") + 4], ["M89", "M08", "M09"])


class Formatting(unittest.TestCase):

  def test_dwell_in_seconds_always_has_a_decimal_point(self):
    out = lines(start() + [Dwell(1.0), Dwell(0.25)] + END)
    self.assertIn("G04 P1.", out)
    self.assertIn("G04 P0.25", out)

  def test_comments_are_sanitized(self):
    out = lines(start() + [Comment("check (depth); 100% ok")] + END)
    self.assertIn("(CHECK DEPTH 100 OK)", out)

  def test_inch_output(self):
    recs = start()
    recs[0] = ProgramStart("1234", "TEST", False)
    out = lines(recs + [Linear(Vec3(25.4, 0.0, 5.0), 254.0)] + END)
    self.assertIn("G90 G17 G40 G49 G80 G94 G20", out)
    self.assertIn("G43 H01 Z0.9843", out)
    self.assertIn("G01 X1. F10.", out)

  def test_g53_retract_and_sequence_numbers(self):
    out = lines(start() + END, retract="g53", sequence_numbers="true")
    self.assertEqual(out[-3:], ["N80 G53 G00 Z0.", "N90 M30", "%"])
    self.assertEqual(out[5], "N10 G90 G17 G40 G49 G80 G94 G21")

  def test_unknown_record_handlers_are_all_defined(self):
    for name in ("on_program_start", "on_section_start", "on_tool_change", "on_spindle",
                 "on_coolant", "on_rapid", "on_linear", "on_circular", "on_cycle", "on_dwell",
                 "on_comment", "on_section_end", "on_program_end"):
      self.assertIn(name, haas.Post.__dict__, name)


if __name__ == "__main__":
  unittest.main()
