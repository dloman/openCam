# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Python copies of the C++ fixtures the Haas post is tested with (engine/fixtures/fixtures.cc):
genericHaasVmc() and the four CLData streams. Keep them in step with fixtures.cc; the golden
test (tests/golden/haas) runs the real C++ fixtures through the sandbox, so a drift shows up
there as a difference between these unit tests and the goldens.
"""
import math
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_API = os.path.normpath(os.path.join(_HERE, "..", "..", "..", "runtime", "python"))
if os.path.isdir(_API) and _API not in sys.path:
  sys.path.insert(0, _API)  # host runs; in the sandbox campost is on PYTHONPATH already

from campost import (Circular, Coolant, Cutter, Cycle, Linear, ProgramEnd,  # noqa: E402
                     ProgramStart, Rapid, SectionEnd, SectionStart, Spindle, ToolChange, Vec2,
                     Vec3)
from campost.machine import AxisLimits, Capabilities, Machine  # noqa: E402

POST_FILE = os.path.normpath(os.path.join(_HERE, "..", "haas_post.py"))


def generic_haas_vmc(**changes):
  caps = dict(cycles=("G73", "G81", "G82", "G83", "G84", "G85"), cutter_compensation=True,
              arcs_ijk_incremental=True, max_arc_sweep=math.pi)
  caps.update(changes.pop("capabilities", {}))
  m = dict(name="Generic 3-axis VMC (Haas-like conventions)", controller="haas",
           x=AxisLimits(-762.0, 0.0, 16500.0, 25400.0), y=AxisLimits(-406.0, 0.0, 16500.0, 25400.0),
           z=AxisLimits(-508.0, 0.0, 16500.0, 25400.0), max_spindle_rpm=12000.0,
           tool_capacity=20, capabilities=Capabilities(**caps))
  m.update(changes)
  return Machine(**m)


FLAT10 = ToolChange(1, 1, 1, "10mm 3FL carbide flat end mill",
                    Cutter("flat", 10.0, flute_length=22.0, shoulder_length=30.0,
                           shank_diameter=10.0, overall_length=75.0, flutes=3))
SPOT10 = ToolChange(2, 2, 2, "10mm 90deg spot drill",
                    Cutter("spot_drill", 10.0, tip_angle=math.radians(90.0), flute_length=15.0,
                           shank_diameter=10.0, overall_length=70.0, flutes=2))
DRILL68 = ToolChange(3, 3, 3, "6.8mm carbide drill 140deg",
                     Cutter("drill", 6.8, tip_angle=math.radians(140.0), flute_length=40.0,
                            shank_diameter=8.0, overall_length=90.0, flutes=2))
TAP_M8 = ToolChange(4, 4, 4, "M8x1.25 spiral point tap",
                    Cutter("tap", 8.0, flute_length=20.0, shank_diameter=8.0, overall_length=90.0,
                           flutes=3, thread_pitch=1.25))


def simple_contour():
  z, f = -2.0, 1200.0
  return [
      ProgramStart("1001", "FIXTURE SIMPLE CONTOUR", True),
      SectionStart("op-contour", "Contour", "G54", "xy"),
      FLAT10, Spindle(9549.0, True), Coolant("flood"),
      Rapid(Vec3(-15.0, -5.0, 25.0)), Rapid(Vec3(-15.0, -5.0, 5.0)),
      Linear(Vec3(-15.0, -5.0, z), 300.0, "plunge"),
      Linear(Vec3(-10.0, -5.0, z), f, "lead_in"),
      Circular(Vec3(-5.0, 0.0, z), Vec3(-10.0, 0.0, z), "xy", True, 0, f, "lead_in"),
      Linear(Vec3(-5.0, 60.0, z), f),
      Circular(Vec3(0.0, 65.0, z), Vec3(0.0, 60.0, z), "xy", False, 0, f),
      Linear(Vec3(100.0, 65.0, z), f),
      Circular(Vec3(105.0, 60.0, z), Vec3(100.0, 60.0, z), "xy", False, 0, f),
      Linear(Vec3(105.0, 0.0, z), f),
      Circular(Vec3(100.0, -5.0, z), Vec3(100.0, 0.0, z), "xy", False, 0, f),
      Linear(Vec3(0.0, -5.0, z), f),
      Circular(Vec3(-5.0, 0.0, z), Vec3(0.0, 0.0, z), "xy", False, 0, f),
      Circular(Vec3(-10.0, 5.0, z), Vec3(-10.0, 0.0, z), "xy", True, 0, f, "lead_out"),
      Rapid(Vec3(-10.0, 5.0, 25.0)),
      Coolant("off"), SectionEnd(), ProgramEnd(),
  ]


def drill_cycle():
  pts = (Vec2(15.0, 15.0), Vec2(85.0, 15.0), Vec2(85.0, 45.0), Vec2(15.0, 45.0))
  return [
      ProgramStart("1002", "FIXTURE PECK DRILL", True),
      SectionStart("op-drill", "Peck drill", "G54", "xy"),
      DRILL68, Spindle(5617.0, True), Coolant("flood"),
      Rapid(Vec3(15.0, 15.0, 25.0)),
      Cycle("peck_full", 25.0, 2.0, -18.0, 3.0, 0.0, 674.0, False, pts),
      Coolant("off"), SectionEnd(), ProgramEnd(),
  ]


def helix_ramp():
  return [
      ProgramStart("1003", "FIXTURE HELIX RAMP", True),
      SectionStart("op-helix", "Helix bore", "G54", "xy"),
      FLAT10, Spindle(9549.0, True),
      Rapid(Vec3(54.0, 30.0, 25.0)), Rapid(Vec3(54.0, 30.0, 1.0)),
      Circular(Vec3(54.0, 30.0, -5.0), Vec3(50.0, 30.0, 0.0), "xy", True, 1, 800.0, "ramp"),
      Circular(Vec3(54.0, 30.0, -5.0), Vec3(50.0, 30.0, 0.0), "xy", True, 0, 1200.0),
      Linear(Vec3(50.0, 30.0, -5.0), 1200.0, "lead_out"),
      Rapid(Vec3(50.0, 30.0, 25.0)),
      SectionEnd(), ProgramEnd(),
  ]


def two_tools():
  out = [ProgramStart("1004", "FIXTURE TWO TOOLS", True)]
  pts = (Vec2(15.0, 15.0), Vec2(85.0, 15.0))
  for spot in (True, False):
    out += [
        SectionStart("op-spot" if spot else "op-drill", "Spot" if spot else "Drill", "G54", "xy"),
        SPOT10 if spot else DRILL68, Spindle(4775.0 if spot else 5617.0, True),
        Rapid(Vec3(15.0, 15.0, 25.0)),
        Cycle("drill_dwell" if spot else "drill", 25.0, 2.0, -2.0 if spot else -12.0, 0.0,
              0.2 if spot else 0.0, 382.0 if spot else 674.0, True, pts),
        SectionEnd(),
    ]
  return out + [ProgramEnd()]


STREAMS = {"simple_contour": simple_contour, "drill_cycle": drill_cycle,
           "helix_ramp": helix_ramp, "two_tools": two_tools}
