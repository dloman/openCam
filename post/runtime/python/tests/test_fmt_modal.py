# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Number formatting and modal words."""
import unittest

from campost.fmt import MM_PER_INCH, Format, IntFormat
from campost.modal import Group, ModalState, Word, block


class FormatTest(unittest.TestCase):

  def test_defaults_keep_decimal_point_and_drop_trailing_zeros(self):
    f = Format(3)
    self.assertEqual(f(12.5), "12.5")
    self.assertEqual(f(12), "12.")
    self.assertEqual(f(-3.25), "-3.25")
    self.assertEqual(f(0.0), "0.")
    self.assertEqual(f(0.1234), "0.123")

  def test_never_negative_zero(self):
    f = Format(3)
    self.assertEqual(f(-0.0), "0.")
    self.assertEqual(f(-0.0004), "0.")
    self.assertEqual(Format(3, trailing_zeros=True)(-0.0004), "0.000")
    self.assertEqual(Format(3, plus_sign=True)(-0.0004), "0.")

  def test_rounding_is_of_the_exact_binary_value(self):
    # 0.0005 is stored as 0.000500000000000000010408..., so it rounds up;
    # 2.675 is stored as 2.67499999999999982236431605997495353221893310546875.
    self.assertEqual(Format(3)(0.0005), "0.001")
    self.assertEqual(Format(2)(2.675), "2.67")
    self.assertEqual(Format(3)(1.0005), "1.")  # stored as 1.000499999999999944...
    self.assertEqual(Format(4)(1.00005), "1.0001")  # stored as 1.000050000000000105...
    self.assertEqual(Format(3)(-1.9996), "-2.")

  def test_options(self):
    self.assertEqual(Format(3, trailing_zeros=True)(1.5), "1.500")
    self.assertEqual(Format(3, decimal_point=False)(12.0), "12")
    self.assertEqual(Format(3, decimal_point=False)(12.5), "12.5")
    self.assertEqual(Format(3, leading_zero=False)(0.5), ".5")
    self.assertEqual(Format(3, leading_zero=False)(-0.5), "-.5")
    self.assertEqual(Format(3, leading_zero=False)(0.0), "0.")
    self.assertEqual(Format(3, plus_sign=True)(2.0), "+2.")
    self.assertEqual(Format(0)(7.4), "7.")
    self.assertEqual(Format(0, decimal_point=False)(7.6), "8")

  def test_inch_scale(self):
    f = Format(4, scale=1.0 / MM_PER_INCH)
    self.assertEqual(f(25.4), "1.")
    self.assertEqual(f(-12.7), "-0.5")
    self.assertEqual(f(1.0), "0.0394")

  def test_rejects_bad_input(self):
    with self.assertRaises(ValueError):
      Format(3)(float("nan"))
    with self.assertRaises(ValueError):
      Format(3)(float("inf"))
    with self.assertRaises(ValueError):
      Format(10)

  def test_int_format(self):
    self.assertEqual(IntFormat()(12), "12")
    self.assertEqual(IntFormat(4)(7), "0007")
    self.assertEqual(IntFormat(4)(3.0), "0003")
    with self.assertRaises(ValueError):
      IntFormat()(1.5)
    with self.assertRaises(ValueError):
      IntFormat()(True)


class ModalTest(unittest.TestCase):

  def test_word_suppresses_repeats_of_the_formatted_text(self):
    x = Word("X", Format(3))
    self.assertEqual(x(1.0), "X1.")
    self.assertIsNone(x(1.0))
    self.assertIsNone(x(1.0001))  # same text, same value for the control
    self.assertEqual(x(1.002), "X1.002")
    self.assertEqual(x.force(1.002), "X1.002")
    x.reset()
    self.assertEqual(x(1.002), "X1.002")

  def test_non_modal_word_always_written(self):
    p = Word("P", Format(3), modal=False)
    self.assertEqual(p(0.5), "P0.5")
    self.assertEqual(p(0.5), "P0.5")

  def test_group(self):
    motion = Group("motion")
    self.assertEqual(motion("G0"), "G0")
    self.assertIsNone(motion("G0"))
    self.assertEqual(motion("G1"), "G1")
    self.assertEqual(motion.force("G1"), "G1")

  def test_state_reset(self):
    s = ModalState(x=Word("X", Format(3)), motion=Group())
    s.x(1.0)
    s.motion("G1")
    s.reset("x")
    self.assertEqual(s.x(1.0), "X1.")
    self.assertIsNone(s.motion("G1"))
    s.reset()
    self.assertEqual(s.motion("G1"), "G1")
    with self.assertRaises(AttributeError):
      s.y  # noqa: B018

  def test_block(self):
    self.assertEqual(block("G1", None, "X1.", "", "F100."), "G1 X1. F100.")
    self.assertEqual(block(None, None), "")


if __name__ == "__main__":
  unittest.main()
