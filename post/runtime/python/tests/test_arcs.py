# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Arc sweep, splitting, IJK and R words (exact analytic cases)."""
import math
import unittest

from campost.arcs import ArcError, split_arc, sweep_of
from campost.records import Circular, Vec3

TOL = 1e-12


def arc(to, center, ccw=True, turns=0, plane="xy"):
  return Circular(Vec3(*to), Vec3(*center), plane, ccw, turns, 1000.0, "cutting")


class SweepTest(unittest.TestCase):

  def test_quarter_ccw_and_three_quarter_cw(self):
    start = Vec3(5.0, 0.0, 0.0)
    self.assertAlmostEqual(sweep_of(start, arc((0, 5, 0), (0, 0, 0), True)), math.pi / 2, delta=TOL)
    self.assertAlmostEqual(sweep_of(start, arc((0, 5, 0), (0, 0, 0), False)), 3 * math.pi / 2,
                           delta=TOL)

  def test_full_circle_and_turns(self):
    start = Vec3(5.0, 0.0, 0.0)
    self.assertEqual(sweep_of(start, arc((5, 0, 0), (0, 0, 0))), 2 * math.pi)
    self.assertEqual(sweep_of(start, arc((5, 0, -3), (0, 0, 0), turns=1)), 4 * math.pi)

  def test_xz_plane_follows_g18_convention(self):
    # G18: u = Z, v = X. From Z = +5 (u axis) counterclockwise a quarter turn reaches X = +5.
    start = Vec3(0.0, 0.0, 5.0)
    self.assertAlmostEqual(sweep_of(start, arc((5, 0, 0), (0, 0, 0), True, plane="xz")),
                           math.pi / 2, delta=TOL)

  def test_yz_plane_follows_g19_convention(self):
    # G19: u = Y, v = Z. From Y = +5 counterclockwise a quarter turn reaches Z = +5.
    start = Vec3(0.0, 5.0, 0.0)
    self.assertAlmostEqual(sweep_of(start, arc((0, 0, 5), (0, 0, 0), True, plane="yz")),
                           math.pi / 2, delta=TOL)


class SplitTest(unittest.TestCase):

  def test_no_split_needed(self):
    segs = split_arc(Vec3(5, 0, 0), arc((0, 5, 0), (0, 0, 0)), max_sweep=math.pi)
    self.assertEqual(len(segs), 1)
    self.assertEqual(segs[0].end, Vec3(0, 5, 0))
    self.assertEqual(segs[0].motion_code(), "G3")
    self.assertEqual(segs[0].center_offsets(), {"I": -5.0, "J": 0.0})
    self.assertEqual(segs[0].center_offsets(incremental=False), {"I": 0.0, "J": 0.0})
    self.assertEqual(segs[0].r_value(), 5.0)

  def test_full_circle_split_in_halves(self):
    segs = split_arc(Vec3(5, 0, 0), arc((5, 0, 0), (0, 0, 0)), max_sweep=math.pi)
    self.assertEqual(len(segs), 2)
    mid = segs[0].end
    self.assertAlmostEqual(mid.x, -5.0, delta=TOL)
    self.assertAlmostEqual(mid.y, 0.0, delta=TOL)
    self.assertEqual(segs[1].start, mid)
    self.assertEqual(segs[1].end, Vec3(5, 0, 0))  # the exact record end, not recomputed
    self.assertAlmostEqual(segs[1].center_offsets()["I"], 5.0, delta=TOL)
    for s in segs:
      self.assertAlmostEqual(s.sweep, math.pi, delta=TOL)
      self.assertAlmostEqual(s.r_value(), 5.0, delta=TOL)  # exactly 180 degrees: positive R

  def test_full_circle_unsplit_is_one_ijk_block_and_has_no_r(self):
    segs = split_arc(Vec3(5, 0, 0), arc((5, 0, 0), (0, 0, 0)))
    self.assertEqual(len(segs), 1)
    with self.assertRaises(ArcError):
      segs[0].r_value()

  def test_r_is_negative_above_180_degrees(self):
    segs = split_arc(Vec3(5, 0, 0), arc((0, 5, 0), (0, 0, 0), ccw=False))
    self.assertEqual(len(segs), 1)
    self.assertEqual(segs[0].motion_code(), "G2")
    self.assertEqual(segs[0].r_value(), -5.0)

  def test_fixture_helix_two_turns(self):
    # engine/fixtures clHelixRamp: from (54,30,1) two CCW turns around (50,30) down to z=-5.
    start = Vec3(54.0, 30.0, 1.0)
    rec = arc((54, 30, -5), (50, 30, 0), True, turns=1)
    segs = split_arc(start, rec, max_sweep=math.pi)
    self.assertEqual(len(segs), 4)
    for k, s in enumerate(segs, start=1):
      self.assertAlmostEqual(s.end.z, 1.0 - 1.5 * k, delta=1e-12)
      self.assertAlmostEqual(s.end.x, 54.0 if k % 2 == 0 else 46.0, delta=1e-12)
      self.assertAlmostEqual(s.end.y, 30.0, delta=1e-12)
      self.assertEqual(s.center.z, s.start.z)
      off = s.center_offsets()
      self.assertAlmostEqual(off["I"], 50.0 - s.start.x, delta=1e-12)
      self.assertAlmostEqual(off["J"], 0.0, delta=1e-12)
    self.assertEqual(segs[-1].end, Vec3(54.0, 30.0, -5.0))

  def test_xz_center_letters(self):
    segs = split_arc(Vec3(0, 0, 5), arc((5, 0, 0), (0, 0, 0), True, plane="xz"))
    self.assertEqual(segs[0].center_offsets(), {"I": 0.0, "K": -5.0})

  def test_rejects_inconsistent_radius(self):
    with self.assertRaises(ArcError):
      split_arc(Vec3(5, 0, 0), arc((0, 5.01, 0), (0, 0, 0)))
    split_arc(Vec3(5, 0, 0), arc((0, 5.001, 0), (0, 0, 0)))  # within 0.002 mm

  def test_rejects_degenerate_and_unknown(self):
    with self.assertRaises(ArcError):
      split_arc(Vec3(0, 0, 0), arc((0, 0, 0), (0, 0, 0)))
    with self.assertRaises(ArcError):
      split_arc(Vec3(5, 0, 0), arc((0, 5, 0), (0, 0, 0), plane="uv"))
    with self.assertRaises(ArcError):
      split_arc(Vec3(5, 0, 0), arc((0, 5, 0), (0, 0, 0), turns=-1))

  def test_every_split_point_on_the_circle(self):
    segs = split_arc(Vec3(5, 0, 0), arc((5, 0, -2), (0, 0, 0), False, turns=2), max_sweep=0.3)
    self.assertEqual(len(segs), math.ceil(6 * math.pi / 0.3))
    for s in segs:
      self.assertAlmostEqual(math.hypot(s.end.x, s.end.y), 5.0, delta=1e-12)
      self.assertLessEqual(s.sweep, 0.3)


if __name__ == "__main__":
  unittest.main()
