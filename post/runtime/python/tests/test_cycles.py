# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Canned-cycle expansion: the exact move list for every cycle type."""
import unittest

from campost.cycles import CYCLE_CODES, CycleError, end_position, expand_cycle
from campost.records import Cycle, Dwell, Linear, Rapid, Spindle, Vec2, Vec3

V = Vec3


def cyc(kind, **kw):
  args = dict(type=kind, clearance_z=25.0, retract_z=2.0, bottom_z=-7.0, peck=3.0, dwell=0.0,
              f=500.0, return_to_clearance=True, points=(Vec2(0.0, 0.0),))
  args.update(kw)
  return Cycle(**args)


START = V(0.0, 0.0, 25.0)


class ExpandTest(unittest.TestCase):

  def test_every_type_has_a_code(self):
    self.assertEqual(sorted(CYCLE_CODES.values()),
                     ["G73", "G74", "G81", "G82", "G83", "G84", "G85"])

  def test_drill_g98(self):
    self.assertEqual(expand_cycle(cyc("drill"), START), [
        Rapid(V(0, 0, 2)), Linear(V(0, 0, -7), 500.0, "plunge"), Rapid(V(0, 0, 25))])

  def test_drill_dwell_g99(self):
    c = cyc("drill_dwell", dwell=0.2, return_to_clearance=False)
    self.assertEqual(expand_cycle(c, START), [
        Rapid(V(0, 0, 2)), Linear(V(0, 0, -7), 500.0, "plunge"), Dwell(0.2), Rapid(V(0, 0, 2))])

  def test_peck_full(self):
    c = cyc("peck_full")
    self.assertEqual(expand_cycle(c, START, peck_clearance=1.0), [
        Rapid(V(0, 0, 2)),
        Linear(V(0, 0, -1), 500.0, "plunge"), Rapid(V(0, 0, 2)),
        Rapid(V(0, 0, 0)), Linear(V(0, 0, -4), 500.0, "plunge"), Rapid(V(0, 0, 2)),
        Rapid(V(0, 0, -3)), Linear(V(0, 0, -7), 500.0, "plunge"), Rapid(V(0, 0, 25))])

  def test_peck_chip_break(self):
    c = cyc("peck_chip_break", return_to_clearance=False)
    self.assertEqual(expand_cycle(c, START, chip_break_retract=0.5), [
        Rapid(V(0, 0, 2)),
        Linear(V(0, 0, -1), 500.0, "plunge"), Rapid(V(0, 0, -0.5)),
        Linear(V(0, 0, -4), 500.0, "plunge"), Rapid(V(0, 0, -3.5)),
        Linear(V(0, 0, -7), 500.0, "plunge"), Rapid(V(0, 0, 2))])

  def test_tapping_refused_unless_allowed(self):
    with self.assertRaises(CycleError):
      expand_cycle(cyc("tap_right"), START, Spindle(500.0, True))

  def test_tap_right_floating(self):
    c = cyc("tap_right", dwell=0.1)
    self.assertEqual(expand_cycle(c, START, Spindle(500.0, True), allow_tap_expansion=True), [
        Rapid(V(0, 0, 2)), Linear(V(0, 0, -7), 500.0, "plunge"), Dwell(0.1),
        Spindle(500.0, False), Linear(V(0, 0, 2), 500.0, "retract"), Spindle(500.0, True),
        Rapid(V(0, 0, 25))])

  def test_tap_hand_and_spindle_checked(self):
    with self.assertRaises(CycleError):
      expand_cycle(cyc("tap_left"), START, Spindle(500.0, True), allow_tap_expansion=True)
    with self.assertRaises(CycleError):
      expand_cycle(cyc("tap_right"), START, None, allow_tap_expansion=True)
    ok = expand_cycle(cyc("tap_left", return_to_clearance=False), START, Spindle(500.0, False),
                      allow_tap_expansion=True)
    self.assertEqual(ok[2], Spindle(500.0, True))  # reversed after reaching the bottom
    self.assertEqual(ok[-1], Spindle(500.0, False))

  def test_bore_feed_out(self):
    self.assertEqual(expand_cycle(cyc("bore_feed_out", return_to_clearance=False), START), [
        Rapid(V(0, 0, 2)), Linear(V(0, 0, -7), 500.0, "plunge"),
        Linear(V(0, 0, 2), 500.0, "retract")])

  def test_fixture_peck_drill_four_holes_g99(self):
    # engine/fixtures clDrillCycle: G83 R2 Z-18 Q3, G99, four holes.
    pts = (Vec2(15, 15), Vec2(85, 15), Vec2(85, 45), Vec2(15, 45))
    c = cyc("peck_full", bottom_z=-18.0, f=674.0, return_to_clearance=False, points=pts)
    moves = expand_cycle(c, V(15, 15, 25))
    plunges = [m for m in moves if isinstance(m, Linear)]
    self.assertEqual(len(plunges), 4 * 7)  # 20 mm deep in 3 mm pecks: 7 pecks per hole
    self.assertTrue(all(m.f == 674.0 for m in plunges))
    self.assertEqual(min(m.to.z for m in plunges), -18.0)
    # Between holes the tool travels at R (G99), never lower.
    xy_moves = [(a, b) for a, b in zip(moves, moves[1:])
                if isinstance(b, Rapid) and (a.to.x, a.to.y) != (b.to.x, b.to.y)]
    self.assertEqual(len(xy_moves), 3)
    self.assertTrue(all(a.to.z == 2.0 and b.to.z == 2.0 for a, b in xy_moves))
    self.assertEqual(moves[-1].to, end_position(c))
    self.assertEqual(end_position(c), V(15, 45, 2))

  def test_g98_moves_between_holes_at_clearance(self):
    c = cyc("drill", points=(Vec2(0, 0), Vec2(10, 0)))
    moves = expand_cycle(c, START)
    self.assertIn(Rapid(V(10, 0, 25)), moves)
    self.assertEqual(moves[-1], Rapid(V(10, 0, 25)))

  def test_safety_checks(self):
    with self.assertRaises(CycleError):  # rapid into the part
      expand_cycle(cyc("drill"), V(0, 0, 1.0))
    with self.assertRaises(CycleError):
      expand_cycle(cyc("drill"), None)
    with self.assertRaises(CycleError):
      expand_cycle(cyc("peck_full", peck=0.0), START)
    with self.assertRaises(CycleError):
      expand_cycle(cyc("drill", bottom_z=3.0), START)
    with self.assertRaises(CycleError):
      expand_cycle(cyc("drill", clearance_z=1.0), START)
    with self.assertRaises(CycleError):
      expand_cycle(cyc("drill", f=0.0), START)
    with self.assertRaises(CycleError):
      expand_cycle(cyc("drill", points=()), START)
    with self.assertRaises(CycleError):
      expand_cycle(cyc("spiral"), START)


if __name__ == "__main__":
  unittest.main()
