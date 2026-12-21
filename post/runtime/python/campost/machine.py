# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Machine definition as seen by posts (mirror of engine/types/machine.h)."""
from dataclasses import dataclass, field


@dataclass(frozen=True)
class AxisLimits:
  min: float = 0.0  # mm, machine coordinates
  max: float = 0.0
  max_feed: float = 0.0  # mm/min
  rapid_rate: float = 0.0  # mm/min


@dataclass(frozen=True)
class Capabilities:
  cycles: tuple = ()  # supported canned cycles, e.g. ("G81", "G83")
  cutter_compensation: bool = True
  arcs_ijk_incremental: bool = True
  max_arc_sweep: float = 0.0  # radians, 0 = unrestricted
  tilted_plane: bool = False  # G68.2 or the control's equivalent
  tool_center_point: bool = False  # G43.4 or the control's equivalent
  inverse_time_feed: bool = False  # G93


@dataclass(frozen=True)
class Joint:
  type: str = "fixed"  # fixed, linear, rotary
  axis: tuple = (0.0, 0.0, 1.0)  # unit, machine frame at home (RFC 0007)
  origin: tuple = (0.0, 0.0, 0.0)  # rotary: a point on the axis, mm
  min: float = 0.0  # mm (linear) or rad (rotary); ignored if continuous
  max: float = 0.0
  continuous: bool = False
  max_feed: float = 0.0  # mm/min or rad/min; 0 = not checked
  rapid_rate: float = 0.0


@dataclass(frozen=True)
class Link:
  name: str = ""
  parent: str = ""  # empty only for "base"
  address: str = ""  # X Y Z A B C U V W; empty for fixed joints
  joint: Joint = field(default_factory=Joint)


@dataclass(frozen=True)
class Spindle:
  link: str = ""
  gauge_point: tuple = (0.0, 0.0, 0.0)
  tool_direction: tuple = (0.0, 0.0, -1.0)


@dataclass(frozen=True)
class Machine:
  name: str = ""
  controller: str = "haas"  # fanuc, haas, linuxcnc, grbl, siemens, heidenhain
  x: AxisLimits = field(default_factory=AxisLimits)
  y: AxisLimits = field(default_factory=AxisLimits)
  z: AxisLimits = field(default_factory=AxisLimits)
  max_spindle_rpm: float = 0.0
  tool_capacity: int = 0
  capabilities: Capabilities = field(default_factory=Capabilities)
  # Kinematics (RFC 0007); empty for a definition that only drives a 3-axis post.
  links: tuple = ()  # of Link, definition order
  spindle: Spindle = field(default_factory=Spindle)
  workpiece_link: str = ""
  kinematic_type: str = "unspecified"  # three_axis, four_axis_table, table_table, head_head,
                                       # head_table
  tool_change_position: tuple = None  # (x, y, z) machine coordinates, or None


def _axis(o):
  return AxisLimits(o["min"], o["max"], o["max_feed"], o["rapid_rate"])


def _vec(v):
  return tuple(float(e) for e in v)


def _link(o):
  j = o["joint"]
  return Link(name=o["name"], parent=o["parent"], address=o["address"],
              joint=Joint(type=j["type"], axis=_vec(j["axis"]), origin=_vec(j["origin"]),
                          min=j["min"], max=j["max"], continuous=j["continuous"],
                          max_feed=j["max_feed"], rapid_rate=j["rapid_rate"]))


def from_json(o):
  c = o["capabilities"]
  s = o.get("spindle")
  tc = o.get("tool_change_position")
  return Machine(
      name=o["name"], controller=o["controller"], x=_axis(o["x"]), y=_axis(o["y"]),
      z=_axis(o["z"]), max_spindle_rpm=o["max_spindle_rpm"], tool_capacity=int(o["tool_capacity"]),
      capabilities=Capabilities(
          cycles=tuple(c["cycles"]), cutter_compensation=c["cutter_compensation"],
          arcs_ijk_incremental=c["arcs_ijk_incremental"], max_arc_sweep=c["max_arc_sweep"],
          tilted_plane=c.get("tilted_plane", False),
          tool_center_point=c.get("tool_center_point", False),
          inverse_time_feed=c.get("inverse_time_feed", False)),
      links=tuple(_link(l) for l in o.get("links", ())),
      spindle=Spindle(s["link"], _vec(s["gauge_point"]), _vec(s["tool_direction"])) if s else Spindle(),
      workpiece_link=o.get("workpiece_link", ""),
      kinematic_type=o.get("kinematic_type", "unspecified"),
      tool_change_position=_vec(tc) if tc is not None else None)
