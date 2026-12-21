# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Machine echo post for the PostRuntime conformance suite. NOT FOR MACHINING: it writes the
machine definition it received (RFC 0007 kinematics fields) and nothing else, so the suite can
check that every field reaches the post unchanged.

One line per item, space separated; empty strings are written as "-", booleans as 0/1, and
numbers with repr(), which round-trips doubles exactly:
  MACHINE <kinematic_type> <workpiece_link>
  CAPABILITIES <tilted_plane> <tool_center_point> <inverse_time_feed>
  LINK <name> <parent> <address> <type> <axis x y z> <origin x y z> <min> <max> <continuous>
       <max_feed> <rapid_rate>                         (one line, definition order)
  SPINDLE <link> <gauge_point x y z> <tool_direction x y z>
  TOOL_CHANGE <x y z> | TOOL_CHANGE none
"""
import campost


def _s(text):
  return text if text else "-"


def _b(flag):
  return "1" if flag else "0"


def _v(vec):
  return " ".join(repr(float(e)) for e in vec)


class Post(campost.Post):

  def on_program_start(self, r):
    m = self.machine
    self.write("MACHINE", m.kinematic_type, _s(m.workpiece_link))
    c = m.capabilities
    self.write("CAPABILITIES", _b(c.tilted_plane), _b(c.tool_center_point), _b(c.inverse_time_feed))
    for link in m.links:
      j = link.joint
      self.write("LINK", _s(link.name), _s(link.parent), _s(link.address), j.type, _v(j.axis),
                 _v(j.origin), repr(float(j.min)), repr(float(j.max)), _b(j.continuous),
                 repr(float(j.max_feed)), repr(float(j.rapid_rate)))
    s = m.spindle
    self.write("SPINDLE", _s(s.link), _v(s.gauge_point), _v(s.tool_direction))
    tc = m.tool_change_position
    self.write("TOOL_CHANGE", _v(tc) if tc is not None else "none")

  def _ignore(self, r):
    pass

  on_section_start = on_tool_change = on_spindle = on_coolant = _ignore
  on_rapid = on_linear = on_circular = on_cycle = on_dwell = on_comment = _ignore
  on_section_end = on_program_end = _ignore
