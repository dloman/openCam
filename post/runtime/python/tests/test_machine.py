# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Machine definition mirror: RFC 0007 kinematics fields are read, and older requests without
them still load (posts ignore what they do not use)."""
import unittest

from campost import machine

_AXIS = {"min": -100.0, "max": 0.0, "max_feed": 5000.0, "rapid_rate": 10000.0}
_CAPS = {"cycles": ["G81"], "cutter_compensation": True, "arcs_ijk_incremental": True,
         "max_arc_sweep": 0.0}


def _base():
  return {"name": "m", "controller": "haas", "x": _AXIS, "y": _AXIS, "z": _AXIS,
          "max_spindle_rpm": 8000.0, "tool_capacity": 20, "capabilities": dict(_CAPS)}


class MachineTest(unittest.TestCase):

  def test_request_without_kinematics_loads_with_defaults(self):
    m = machine.from_json(_base())
    self.assertEqual(m.links, ())
    self.assertEqual(m.kinematic_type, "unspecified")
    self.assertIsNone(m.tool_change_position)
    self.assertFalse(m.capabilities.tilted_plane)

  def test_kinematics_fields_are_read(self):
    o = _base()
    o["capabilities"].update(tilted_plane=True, tool_center_point=False, inverse_time_feed=True)
    o["links"] = [
        {"name": "base", "parent": "", "address": "",
         "joint": {"type": "fixed", "axis": [0, 0, 1], "origin": [0, 0, 0], "min": 0, "max": 0,
                   "continuous": False, "max_feed": 0, "rapid_rate": 0}},
        {"name": "c", "parent": "base", "address": "C",
         "joint": {"type": "rotary", "axis": [0, 0, 1], "origin": [1, 2, 3], "min": 0, "max": 0,
                   "continuous": True, "max_feed": 10.0, "rapid_rate": 20.0}}]
    o["spindle"] = {"link": "base", "gauge_point": [0, 0, 5], "tool_direction": [0, 0, -1]}
    o["workpiece_link"] = "c"
    o["kinematic_type"] = "four_axis_table"
    o["tool_change_position"] = [0, 0, 0]
    m = machine.from_json(o)
    self.assertTrue(m.capabilities.tilted_plane)
    self.assertTrue(m.capabilities.inverse_time_feed)
    self.assertEqual(len(m.links), 2)
    self.assertEqual(m.links[1].address, "C")
    self.assertEqual(m.links[1].joint.origin, (1.0, 2.0, 3.0))
    self.assertTrue(m.links[1].joint.continuous)
    self.assertEqual(m.spindle.gauge_point, (0.0, 0.0, 5.0))
    self.assertEqual(m.workpiece_link, "c")
    self.assertEqual(m.kinematic_type, "four_axis_table")
    self.assertEqual(m.tool_change_position, (0.0, 0.0, 0.0))


if __name__ == "__main__":
  unittest.main()
