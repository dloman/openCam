# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Test post that fails on its first rapid (O2 runtime tests): line 15 divides by zero."""
import campost


class Post(campost.Post):

  def __getattr__(self, name):
    if name.startswith("on_"):
      return lambda r: None
    raise AttributeError(name)

  def on_rapid(self, r):
    self.write("G0", 1 / 0)
