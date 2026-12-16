# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Trivial test post for the O2 runtime tests. NOT FOR MACHINING: no safe-start block, no
home returns, no machine-specific codes. It exercises the API (formats, modal words, arc
splitting with IJK, cycle expansion) so the runtime's output can be checked byte for byte.
"""
import campost
from campost import Format, Group, IntFormat, ModalState, Word, block
from campost.fmt import MM_PER_INCH

_COOLANT = {"off": "M9", "flood": "M8", "mist": "M7"}


class Post(campost.Post):

  def on_program_start(self, r):
    scale = 1.0 if self.metric else 1.0 / MM_PER_INCH
    xyz = Format(3 if self.metric else 4, scale=scale)
    feed = Format(1 if self.metric else 2, scale=scale)
    self.m = ModalState(
        motion=Group("motion"), plane=Group("plane"),
        x=Word("X", xyz), y=Word("Y", xyz), z=Word("Z", xyz), f=Word("F", feed))
    self.ijk = {"I": Word("I", xyz, modal=False), "J": Word("J", xyz, modal=False),
                "K": Word("K", xyz, modal=False)}
    self.int = IntFormat()
    self.write("%")
    self.write(f"O{self.int(int(r.name))}", f"({r.comment})" if r.comment else None)
    self.write("(TRIVIAL TEST POST - NOT FOR MACHINING)")
    self.write("G21" if self.metric else "G20", "G90")

  def on_section_start(self, r):
    self.write(f"({r.op_name})")
    self.write(r.wcs, self.m.plane(campost.arcs.PLANE_CODES[r.plane]))

  def on_tool_change(self, r):
    self.write(f"T{self.int(r.number)}", "M6", f"({r.desc})" if r.desc else None)
    self.m.reset("motion", "x", "y", "z", "f")
    self.pending_h = r.h

  def on_spindle(self, r):
    self.write(f"S{self.int(round(r.rpm))}", "M3" if r.cw else "M4")

  def on_coolant(self, r):
    if r.mode not in _COOLANT:
      raise campost.Unsupported(f"no code for coolant '{r.mode}'")
    self.write(_COOLANT[r.mode])

  def _xyz(self, p):
    return self.m.x(p.x), self.m.y(p.y), self.m.z(p.z)

  def on_rapid(self, r):
    if self.position is None:  # first move after a tool change: state every axis
      self.m.reset("x", "y", "z")
      h = getattr(self, "pending_h", 0)
      self.write(self.m.motion("G0"), *self._xyz(r.to), f"G43 H{self.int(h)}" if h else None)
      return
    self.write(self.m.motion("G0"), *self._xyz(r.to))

  def on_linear(self, r):
    self.write(self.m.motion("G1"), *self._xyz(r.to), self.m.f(r.f))

  def on_circular(self, r):
    for seg in self.split_arc(r):
      self.write(self.m.plane(campost.arcs.PLANE_CODES[seg.plane]),
                 self.m.motion(seg.motion_code()), *self._xyz(seg.end),
                 *(self.ijk[k](v) for k, v in seg.center_offsets().items()), self.m.f(r.f))

  def on_cycle(self, r):
    self.expand(r)  # always expanded in this test post

  def on_dwell(self, r):
    self.write("G4", f"P{Format(3)(r.s)}")

  def on_comment(self, r):
    self.write(f"({r.text})")

  def on_section_end(self, r):
    pass

  def on_program_end(self, r):
    self.write("M30")
    self.write("%")
