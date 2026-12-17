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


def _axis(o):
  return AxisLimits(o["min"], o["max"], o["max_feed"], o["rapid_rate"])


def from_json(o):
  c = o["capabilities"]
  return Machine(
      name=o["name"], controller=o["controller"], x=_axis(o["x"]), y=_axis(o["y"]),
      z=_axis(o["z"]), max_spindle_rpm=o["max_spindle_rpm"], tool_capacity=int(o["tool_capacity"]),
      capabilities=Capabilities(
          cycles=tuple(c["cycles"]), cutter_compensation=c["cutter_compensation"],
          arcs_ijk_incremental=c["arcs_ijk_incremental"], max_arc_sweep=c["max_arc_sweep"]))
