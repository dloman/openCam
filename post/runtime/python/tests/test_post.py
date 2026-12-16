# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Post base class: dispatch, state tracking, defaults, properties; FreeCAD command list."""
import math
import unittest

import campost
from campost import freecad
from campost.machine import Capabilities, Machine
from campost.records import (Circular, Comment, Coolant, Cycle, Dwell, Linear, ProgramEnd,
                             ProgramStart, Rapid, SectionEnd, SectionStart, Spindle, ToolChange,
                             Vec2, Vec3)


class MovesOnly(campost.Post):
  """Handles plain moves only; cycles fall back to the default expansion."""

  def on_rapid(self, r):
    self.write("G0", f"Z{r.to.z:g}")

  def on_linear(self, r):
    self.write("G1", f"Z{r.to.z:g}")

  def on_dwell(self, r):
    self.write(f"G4 P{r.s:g}")


def machine(cycles=()):
  return Machine(capabilities=Capabilities(cycles=tuple(cycles), max_arc_sweep=math.pi))


def drill(**kw):
  args = dict(type="drill", clearance_z=10.0, retract_z=2.0, bottom_z=-5.0, peck=0.0, dwell=0.0,
              f=100.0, return_to_clearance=True, points=(Vec2(0, 0),))
  args.update(kw)
  return Cycle(**args)


class PostTest(unittest.TestCase):

  def make(self, cls=MovesOnly, cycles=(), **props):
    p = cls()
    p.machine = machine(cycles)
    p.properties = {k: str(v) for k, v in props.items()}
    return p

  def test_unhandled_record_is_unsupported_not_dropped(self):
    p = self.make()
    with self.assertRaises(campost.Unsupported):
      p.handle(Comment("hello"))
    with self.assertRaises(campost.Unsupported):
      p.handle(Circular(Vec3(0, 0, 0), Vec3(1, 0, 0)))

  def test_position_spindle_tool_tracking(self):
    p = self.make()
    self.assertIsNone(p.position)
    p.handle(Rapid(Vec3(1, 2, 3)))
    self.assertEqual(p.position, Vec3(1, 2, 3))
    p.on_spindle = lambda r: None
    p.handle(Spindle(1000.0, True))
    self.assertEqual(p.spindle, Spindle(1000.0, True))
    p.on_tool_change = lambda r: None
    p.handle(ToolChange(number=2))
    self.assertEqual(p.tool.number, 2)
    self.assertIsNone(p.spindle)  # the control stops the spindle on M6
    self.assertIsNone(p.position)  # and leaves the work frame

  def test_metric_is_known_inside_on_program_start(self):
    seen = []

    class P(campost.Post):
      def on_program_start(self, r):
        seen.append(self.metric)

    p = self.make(P)
    p.handle(ProgramStart("1", "", False))
    self.assertEqual(seen, [False])

  def test_cycle_expanded_when_machine_lacks_it(self):
    p = self.make()
    p.handle(Rapid(Vec3(0, 0, 10)))
    p.handle(drill())
    self.assertEqual(p.program_text(), "G0 Z10\nG0 Z2\nG1 Z-5\nG0 Z10\n")
    self.assertEqual(p.position, Vec3(0, 0, 10))

  def test_cycle_the_machine_has_must_be_emitted_by_the_post(self):
    p = self.make(cycles=("G81",))
    p.handle(Rapid(Vec3(0, 0, 10)))
    with self.assertRaises(campost.Unsupported):
      p.handle(drill())

  def test_expansion_errors_are_invalid_records(self):
    p = self.make()
    p.handle(Rapid(Vec3(0, 0, 1)))  # below R
    with self.assertRaises(campost.InvalidRecord):
      p.handle(drill())

  def test_properties(self):
    p = self.make(peck_clearance=0.25, use_r="true", name="abc", count="3")
    self.assertEqual(p.prop("peck_clearance", 1.0), 0.25)
    self.assertIs(p.prop("use_r", False), True)
    self.assertEqual(p.prop("name", ""), "abc")
    self.assertEqual(p.prop("count", 0), 3)
    self.assertEqual(p.prop("missing", 7), 7)
    with self.assertRaises(campost.InvalidRecord):
      p.prop("name", 1.0)
    with self.assertRaises(campost.InvalidRecord):
      p.prop("name", True)

  def test_write(self):
    p = self.make()
    p.write("G0", None, "", "X1.")
    p.write()
    self.assertEqual(p.program_text(), "G0 X1.\n")
    with self.assertRaises(ValueError):
      p.write("G0\nM30")

  def test_split_arc_uses_machine_limit(self):
    p = self.make()
    p.handle(Rapid(Vec3(5, 0, 0)))
    segs = p.split_arc(Circular(Vec3(5, 0, 0), Vec3(0, 0, 0)))
    self.assertEqual(len(segs), 2)
    with self.assertRaises(campost.InvalidRecord):
      p.split_arc(Circular(Vec3(0, 7, 0), Vec3(0, 0, 0)))


class FreecadTest(unittest.TestCase):

  def test_command_list(self):
    C = freecad.Command
    recs = [
        ProgramStart("1", "", True), SectionStart("op", "Contour", "G54", "xy"),
        ToolChange(number=1), Spindle(1000.0, True), Coolant("flood"),
        Rapid(Vec3(5, 0, 10)), Linear(Vec3(5, 0, -1), 120.0, "plunge"),
        Circular(Vec3(0, 5, -1), Vec3(0, 0, 0), "xy", True, 0, 600.0, "cutting"),
        Dwell(0.5), Comment("done"), Rapid(Vec3(0, 0, 10)),
        Cycle("peck_full", 10.0, 2.0, -6.0, 2.0, 0.0, 90.0, False, (Vec2(1, 1),)),
        Coolant("off"), SectionEnd(), ProgramEnd(),
    ]
    self.assertEqual(freecad.commands(recs), [
        C("(Contour)"), C("G54"), C("G17"), C("M6", {"T": 1}), C("M3", {"S": 1000.0}), C("M8"),
        C("G0", {"X": 5, "Y": 0, "Z": 10}), C("G1", {"X": 5, "Y": 0, "Z": -1, "F": 120.0}),
        C("G3", {"X": 0, "Y": 5, "Z": -1, "I": -5, "J": 0, "F": 600.0}),
        C("G4", {"P": 0.5}), C("(done)"), C("G0", {"X": 0, "Y": 0, "Z": 10}),
        C("G99"), C("G83", {"X": 1, "Y": 1, "Z": -6.0, "R": 2.0, "F": 90.0, "Q": 2.0}),
        C("G80"), C("M9"),
    ])

  def test_feed_in_mm_per_second(self):
    cmds = freecad.commands([Rapid(Vec3(0, 0, 0)), Linear(Vec3(1, 0, 0), 600.0, "cutting")],
                            feed_unit="mm/s")
    self.assertEqual(cmds[1].Parameters["F"], 10.0)

  def test_unknown_coolant_is_unsupported(self):
    with self.assertRaises(campost.Unsupported):
      freecad.commands([Coolant("through_tool")])


if __name__ == "__main__":
  unittest.main()
