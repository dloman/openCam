# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""FreeCAD-style command list, for porting FreeCAD CAM post processors (LGPL-2.1+).

FreeCAD posts walk a list of Path.Command objects (`c.Name`, `c.Parameters`) and turn each
into a block. commands() builds the same kind of list from CLData so a ported post's main loop
can stay close to the original. What still has to change in a ported post:
  - entry point: define class Post(campost.Post) whose on_program_end (or similar) loops over
    commands() and calls self.write(...) instead of returning or saving a string;
  - FreeCAD.Units / Path / PathScripts imports: not available in the sandbox;
  - feeds: FreeCAD stores F in mm/s and its posts convert to mm/min. Pass feed_unit="mm/s"
    to keep that conversion unchanged, or keep the default "mm/min" and drop it.

Mapping (all positions in mm, work frame):
  SectionStart  "(op_name)" comment, the work offset ("G54"), plane code when it changes
  ToolChange    M6 {T}            Spindle  M3/M4 {S}       Coolant  M8 flood, M7 mist, M9 off
  Rapid         G0 {X Y Z}        Linear   G1 {X Y Z F}
  Circular      G2/G3 {X Y Z I J K F}, split at max_arc_sweep, I/J/K incremental from start
  Cycle         G98/G99, then G81/G82/G83/G73/G84/G74/G85 {X Y Z R F [Q] [P]} per hole, G80
  Dwell         G4 {P seconds}    Comment  "(text)"
"""
from campost import arcs
from campost.cycles import CYCLE_CODES, end_position
from campost.post import Unsupported
from campost.records import (Circular, Comment, Coolant, Cycle, Dwell, Linear, Rapid,
                             SectionStart, Spindle, ToolChange)

_COOLANT = {"flood": "M8", "mist": "M7", "off": "M9"}


class Command:
  """Stand-in for FreeCAD's Path.Command: Name and Parameters (dict of letter -> float)."""

  __slots__ = ("Name", "Parameters")

  def __init__(self, name, parameters=None):
    self.Name = name
    self.Parameters = dict(parameters or {})

  def __repr__(self):
    return f"Command({self.Name!r}, {self.Parameters!r})"

  def __eq__(self, other):
    return isinstance(other, Command) and (self.Name, self.Parameters) == (
        other.Name, other.Parameters)


def commands(records, max_arc_sweep=0.0, feed_unit="mm/min"):
  """Commands for a list of CLData records, in order."""
  if feed_unit not in ("mm/min", "mm/s"):
    raise ValueError("feed_unit must be 'mm/min' or 'mm/s'")
  feed = (lambda f: f) if feed_unit == "mm/min" else (lambda f: f / 60.0)
  out = []
  position = None
  plane = None
  for r in records:
    if isinstance(r, SectionStart):
      out.append(Command(f"({r.op_name})"))
      out.append(Command(r.wcs))
      if r.plane != plane:
        out.append(Command(arcs.PLANE_CODES[r.plane]))
        plane = r.plane
    elif isinstance(r, ToolChange):
      out.append(Command("M6", {"T": r.number}))
      position = None
    elif isinstance(r, Spindle):
      out.append(Command("M3" if r.cw else "M4", {"S": r.rpm}))
    elif isinstance(r, Coolant):
      if r.mode not in _COOLANT:
        raise Unsupported(f"FreeCAD command list has no code for coolant '{r.mode}'")
      out.append(Command(_COOLANT[r.mode]))
    elif isinstance(r, Rapid):
      out.append(Command("G0", {"X": r.to.x, "Y": r.to.y, "Z": r.to.z}))
      position = r.to
    elif isinstance(r, Linear):
      out.append(Command("G1", {"X": r.to.x, "Y": r.to.y, "Z": r.to.z, "F": feed(r.f)}))
      position = r.to
    elif isinstance(r, Circular):
      if position is None:
        raise ValueError("arc with unknown start position")
      if r.plane != plane:
        out.append(Command(arcs.PLANE_CODES[r.plane]))
        plane = r.plane
      for seg in arcs.split_arc(position, r, max_arc_sweep):
        params = {"X": seg.end.x, "Y": seg.end.y, "Z": seg.end.z}
        params.update(seg.center_offsets(incremental=True))
        params["F"] = feed(r.f)
        out.append(Command(seg.motion_code(), params))
      position = r.to
    elif isinstance(r, Cycle):
      out.append(Command("G98" if r.return_to_clearance else "G99"))
      for p in r.points:
        params = {"X": p.x, "Y": p.y, "Z": r.bottom_z, "R": r.retract_z, "F": feed(r.f)}
        if r.type in ("peck_full", "peck_chip_break"):
          params["Q"] = r.peck
        if r.dwell > 0.0:
          params["P"] = r.dwell
        out.append(Command(CYCLE_CODES[r.type], params))
      out.append(Command("G80"))
      position = end_position(r)
    elif isinstance(r, Dwell):
      out.append(Command("G4", {"P": r.s}))
    elif isinstance(r, Comment):
      out.append(Command(f"({r.text})"))
  return out
