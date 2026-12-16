# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""CLData records as Python objects (mirror of engine/ports/cldata.h, version 1).

Positions are in the setup (WCS) frame, tool tip center, mm. Feeds mm/min, angles radians,
dwell seconds. Records are immutable; posts read them and write program text.
"""
from dataclasses import dataclass, field
from typing import NamedTuple

CLDATA_VERSION = 1


class Vec2(NamedTuple):
  x: float
  y: float


class Vec3(NamedTuple):
  x: float
  y: float
  z: float


@dataclass(frozen=True)
class Cutter:
  shape: str = "flat"  # flat, ball, bull, chamfer, spot_drill, drill, tap, thread_mill, face_mill
  diameter: float = 0.0
  corner_radius: float = 0.0
  tip_diameter: float = 0.0
  tip_angle: float = 0.0
  flute_length: float = 0.0
  shoulder_length: float = 0.0
  shank_diameter: float = 0.0
  overall_length: float = 0.0
  flutes: int = 0
  thread_pitch: float = 0.0


@dataclass(frozen=True)
class ProgramStart:
  name: str = ""
  comment: str = ""
  metric: bool = True  # output units requested by the user (records are always mm)


@dataclass(frozen=True)
class SectionStart:
  op_id: str = ""
  op_name: str = ""
  wcs: str = "G54"
  plane: str = "xy"  # xy, xz, yz


@dataclass(frozen=True)
class ToolChange:
  number: int = 0
  h: int = 0  # length offset register
  d: int = 0  # diameter offset register
  desc: str = ""
  cutter: Cutter = field(default_factory=Cutter)


@dataclass(frozen=True)
class Spindle:
  rpm: float = 0.0
  cw: bool = True


@dataclass(frozen=True)
class Coolant:
  mode: str = "off"  # off, flood, mist, air, through_tool


@dataclass(frozen=True)
class Rapid:
  to: Vec3 = Vec3(0.0, 0.0, 0.0)


@dataclass(frozen=True)
class Linear:
  to: Vec3 = Vec3(0.0, 0.0, 0.0)
  f: float = 0.0
  type: str = "cutting"  # rapid, cutting, lead_in, lead_out, ramp, plunge, link, retract


@dataclass(frozen=True)
class Circular:
  """Arc from the current position to `to` around `center` in `plane`.

  Only the in-plane components of `center` are meaningful. The axis normal to the plane moves
  linearly with the swept angle (helix). Sweep: the arc from start to end in the given
  direction (a full circle when start == end), plus `turns` extra full turns.
  """
  to: Vec3 = Vec3(0.0, 0.0, 0.0)
  center: Vec3 = Vec3(0.0, 0.0, 0.0)
  plane: str = "xy"
  ccw: bool = True
  turns: int = 0
  f: float = 0.0
  type: str = "cutting"


@dataclass(frozen=True)
class Cycle:
  type: str = "drill"  # drill, drill_dwell, peck_full, peck_chip_break, tap_right, tap_left, bore_feed_out
  clearance_z: float = 0.0  # initial level (G98 return)
  retract_z: float = 0.0  # R plane
  bottom_z: float = 0.0  # final depth (tip)
  peck: float = 0.0  # Q, 0 if unused
  dwell: float = 0.0  # seconds
  f: float = 0.0  # mm/min (taps: pitch * rpm)
  return_to_clearance: bool = True  # G98 (True) or G99 (False) between points
  points: tuple = ()  # Vec2 hole positions in WCS XY


@dataclass(frozen=True)
class Dwell:
  s: float = 0.0


@dataclass(frozen=True)
class Comment:
  text: str = ""


@dataclass(frozen=True)
class SectionEnd:
  pass


@dataclass(frozen=True)
class ProgramEnd:
  pass


class RecordError(ValueError):
  """A CLData line that does not match the version-1 schema."""


def _vec3(v):
  if not (isinstance(v, list) and len(v) == 3):
    raise RecordError("expected [x, y, z]")
  return Vec3(float(v[0]), float(v[1]), float(v[2]))


def _cutter(o):
  return Cutter(
      shape=o["shape"], diameter=o["diameter"], corner_radius=o["corner_radius"],
      tip_diameter=o["tip_diameter"], tip_angle=o["tip_angle"], flute_length=o["flute_length"],
      shoulder_length=o["shoulder_length"], shank_diameter=o["shank_diameter"],
      overall_length=o["overall_length"], flutes=int(o["flutes"]),
      thread_pitch=o["thread_pitch"])


def from_json(o):
  """Build a record from one decoded CLData JSON Lines object (engine/cldata/jsonl_codec)."""
  try:
    t = o["t"]
    if t == "program_start":
      return ProgramStart(o["name"], o["comment"], o["metric"])
    if t == "section_start":
      return SectionStart(o["op_id"], o["op_name"], o["wcs"], o["plane"])
    if t == "tool_change":
      return ToolChange(int(o["number"]), int(o["h"]), int(o["d"]), o["desc"], _cutter(o["cutter"]))
    if t == "spindle":
      return Spindle(o["rpm"], o["cw"])
    if t == "coolant":
      return Coolant(o["mode"])
    if t == "rapid":
      return Rapid(_vec3(o["to"]))
    if t == "linear":
      return Linear(_vec3(o["to"]), o["f"], o["type"])
    if t == "circular":
      return Circular(_vec3(o["to"]), _vec3(o["center"]), o["plane"], o["ccw"], int(o["turns"]),
                      o["f"], o["type"])
    if t == "cycle":
      pts = tuple(Vec2(float(p[0]), float(p[1])) for p in o["points"])
      return Cycle(o["type"], o["clearance_z"], o["retract_z"], o["bottom_z"], o["peck"],
                   o["dwell"], o["f"], o["return_to_clearance"], pts)
    if t == "dwell":
      return Dwell(o["s"])
    if t == "comment":
      return Comment(o["text"])
    if t == "section_end":
      return SectionEnd()
    if t == "program_end":
      return ProgramEnd()
  except (KeyError, TypeError, IndexError) as e:
    raise RecordError(f"record '{o.get('t', '?')}': missing or invalid field {e}") from None
  raise RecordError(f"unknown record type '{t}'")
