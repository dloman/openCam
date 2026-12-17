# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Number formatting for NC words.

Rounding is Python's correctly rounded decimal conversion of the exact binary value
(f"{x:.3f}"). Inside the WebAssembly sandbox this is bit-for-bit identical on every host, so
posted programs are byte-identical across platforms.

Controls differ in how they read a number without a decimal point: on many Fanuc-style
controls "X12" means 12 least increments (0.012 mm), not 12 mm. Formats therefore keep the
decimal point by default ("X12.").
"""

MM_PER_INCH = 25.4


class Format:
  """Formats a float for an NC word.

  decimals: digits after the decimal point (rounded).
  trailing_zeros: keep zeros after the point ("1.500" instead of "1.5").
  decimal_point: always write the point, even for whole numbers ("12." instead of "12").
  leading_zero: "0.5" (True) or ".5" (False).
  plus_sign: write "+" for positive values.
  scale: multiplied in before rounding (for example 1 / 25.4 for inch output).
  """

  def __init__(self, decimals=3, trailing_zeros=False, decimal_point=True, leading_zero=True,
               plus_sign=False, scale=1.0):
    if not isinstance(decimals, int) or decimals < 0 or decimals > 9:
      raise ValueError("decimals must be an integer from 0 to 9")
    self.decimals = decimals
    self.trailing_zeros = trailing_zeros
    self.decimal_point = decimal_point
    self.leading_zero = leading_zero
    self.plus_sign = plus_sign
    self.scale = scale

  def __call__(self, value):
    return self.format(value)

  def format(self, value):
    x = float(value) * self.scale
    if x != x or x in (float("inf"), float("-inf")):
      raise ValueError(f"cannot format non-finite number {value!r}")
    s = f"{abs(x):.{self.decimals}f}"  # e.g. "12.500"; "12" when decimals == 0
    is_zero = s.strip("0.") == ""
    if "." in s and not self.trailing_zeros:
      s = s.rstrip("0")  # "12.500" -> "12.5", "12.000" -> "12."
    if "." not in s and self.decimal_point:
      s += "."
    if s.endswith(".") and not self.decimal_point:
      s = s[:-1]
    if not self.leading_zero and not is_zero and s.startswith("0."):
      s = s[1:]  # "0.5" -> ".5"
    if is_zero:
      return s  # never "-0." or "+0."
    if x < 0:
      return "-" + s
    return ("+" if self.plus_sign else "") + s


class IntFormat:
  """Formats an integer word (tool, offset, line number, program number)."""

  def __init__(self, width=0):
    self.width = width

  def __call__(self, value):
    return self.format(value)

  def format(self, value):
    if isinstance(value, float):
      if not value.is_integer():
        raise ValueError(f"expected a whole number, got {value!r}")
      value = int(value)
    if not isinstance(value, int) or isinstance(value, bool):
      raise ValueError(f"expected an integer, got {value!r}")
    if value < 0:
      return "-" + str(-value).zfill(self.width)
    return str(value).zfill(self.width)
