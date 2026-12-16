# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Modal state: write a word only when the control does not already hold that value.

Comparison is on the formatted text, which is exactly what the control sees: two values that
format the same are the same to the control.

Safety: after anything that leaves the control's state unknown to the post (program start,
tool change, a home return, a canned cycle the control runs itself), call reset() on the
affected words so the next block states them again.
"""


class Word:
  """An address letter with a format, e.g. Word("X", Format(3))."""

  def __init__(self, letter, fmt, modal=True):
    self.letter = letter
    self.fmt = fmt
    self.modal = modal
    self.last = None

  def __call__(self, value):
    """Return "X12.5", or None when modal and unchanged."""
    text = self.letter + self.fmt(value)
    if self.modal and text == self.last:
      return None
    self.last = text
    return text

  def force(self, value):
    """Return the word even if unchanged, and remember it."""
    self.last = None
    return self(value)

  def reset(self):
    self.last = None


class Group:
  """A modal code group whose members exclude each other: motion (G0 G1 G2 G3), plane
  (G17 G18 G19), distance mode (G90 G91), and so on."""

  def __init__(self, name=""):
    self.name = name
    self.last = None

  def __call__(self, code):
    """Return the code, or None when it is already active."""
    if code == self.last:
      return None
    self.last = code
    return code

  def force(self, code):
    self.last = None
    return self(code)

  def reset(self):
    self.last = None


class ModalState:
  """A named collection of words and groups that can be reset together."""

  def __init__(self, **items):
    self._items = dict(items)

  def __getattr__(self, name):
    try:
      return self.__dict__["_items"][name]
    except KeyError:
      raise AttributeError(name) from None

  def reset(self, *names):
    """Reset the named items, or every item when no names are given."""
    for name in names or self._items:
      self._items[name].reset()


def block(*words):
  """Join the non-empty words of one NC block with single spaces."""
  return " ".join(w for w in words if w)
