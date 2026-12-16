# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Test post that handles only program start and end (O2 runtime tests): every other record
must be reported as unsupported, never dropped."""
import campost


class Post(campost.Post):

  def on_program_start(self, r):
    self.write("%")

  def on_program_end(self, r):
    self.write("%")
