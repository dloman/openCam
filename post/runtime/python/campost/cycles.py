# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Canned-cycle expansion: turn a Cycle record into plain moves, for controls that lack the
cycle (or for simulation and checks).

The moves follow the Fanuc/Haas definitions, with the initial level taken from the record
(clearance_z) rather than from wherever the tool happens to be:

  every hole   rapid XY at the current height, rapid down to R (retract_z), then:
  drill        G81  feed to bottom
  drill_dwell  G82  feed to bottom, dwell
  peck_full    G83  feed one peck; rapid up to R; rapid back down to `peck_clearance` above
                    the previous depth; repeat until bottom
  peck_chip_break G73 feed one peck; rapid up by `chip_break_retract`; repeat until bottom
  tap_right    G84  feed to bottom, dwell if set, reverse spindle, feed out to R, restore
  tap_left     G74  same, for a left-hand tap (spindle counterclockwise)
  bore_feed_out G85 feed to bottom, dwell if set, feed out to R
  then         the drilling cycles rapid out of the hole straight to clearance_z
               (return_to_clearance, G98) or to R (G99); the tapping and boring cycles feed
               out to R, and with G98 then rapid up to clearance_z.

Tapping expansion only reproduces a floating-holder tap (no spindle synchronization). It is
refused unless the caller allows it explicitly.
"""
from campost.records import Dwell, Linear, Rapid, Spindle, Vec3

CYCLE_CODES = {
    "drill": "G81",
    "drill_dwell": "G82",
    "peck_full": "G83",
    "peck_chip_break": "G73",
    "tap_right": "G84",
    "tap_left": "G74",
    "bore_feed_out": "G85",
}

_EPS = 1e-9


class CycleError(ValueError):
  """A cycle record that cannot be expanded safely."""


def _check(c, start):
  if c.type not in CYCLE_CODES:
    raise CycleError(f"unknown cycle type '{c.type}'")
  if not c.points:
    raise CycleError("cycle has no points")
  if not c.retract_z > c.bottom_z:
    raise CycleError(f"cycle R plane {c.retract_z!r} must be above the bottom {c.bottom_z!r}")
  if c.clearance_z < c.retract_z - _EPS:
    raise CycleError(f"cycle clearance {c.clearance_z!r} is below its R plane {c.retract_z!r}")
  if not c.f > 0.0:
    raise CycleError("cycle feed must be positive")
  if c.dwell < 0.0:
    raise CycleError("cycle dwell must not be negative")
  if start is None:
    raise CycleError("cycle position unknown: no move before the cycle")
  if start.z < c.retract_z - _EPS:
    raise CycleError(f"cycle starts at Z {start.z!r}, below its R plane {c.retract_z!r}; the "
                     "first move to the hole would be a rapid inside the part")


def expand_cycle(c, start, spindle=None, peck_clearance=1.0, chip_break_retract=0.5,
                 allow_tap_expansion=False):
  """Return the list of records (Rapid, Linear, Dwell, Spindle) equivalent to cycle `c`
  starting from position `start` (Vec3). `spindle` is the active Spindle record (needed for
  tapping)."""
  _check(c, start)
  pecking = c.type in ("peck_full", "peck_chip_break")
  if pecking and not c.peck > 0.0:
    raise CycleError(f"{CYCLE_CODES[c.type]} needs a positive peck depth")
  if c.type == "peck_full" and not peck_clearance > 0.0:
    raise CycleError("peck_clearance must be positive")
  if c.type == "peck_chip_break" and not chip_break_retract > 0.0:
    raise CycleError("chip_break_retract must be positive")
  tapping = c.type in ("tap_right", "tap_left")
  if tapping:
    if not allow_tap_expansion:
      raise CycleError("tapping cycle not expanded: the control must tap (G84/G74), or allow "
                       "floating-holder expansion explicitly")
    if spindle is None or not spindle.rpm > 0.0:
      raise CycleError("tapping cycle without a running spindle")
    if spindle.cw != (c.type == "tap_right"):
      raise CycleError("spindle direction does not match the tap hand")

  out = []
  z = start.z
  ret = c.clearance_z if c.return_to_clearance else c.retract_z
  for p in c.points:
    out.append(Rapid(Vec3(p.x, p.y, z)))
    out.append(Rapid(Vec3(p.x, p.y, c.retract_z)))
    here = lambda zz: Vec3(p.x, p.y, zz)  # noqa: E731
    if c.type in ("drill", "drill_dwell"):
      out.append(Linear(here(c.bottom_z), c.f, "plunge"))
      if c.type == "drill_dwell" and c.dwell > 0.0:
        out.append(Dwell(c.dwell))
      out.append(Rapid(here(ret)))
    elif c.type == "peck_full":
      depth = c.retract_z
      while depth > c.bottom_z + _EPS:
        target = max(depth - c.peck, c.bottom_z)
        if depth < c.retract_z:
          out.append(Rapid(here(min(depth + peck_clearance, c.retract_z))))
        out.append(Linear(here(target), c.f, "plunge"))
        out.append(Rapid(here(c.retract_z if target > c.bottom_z + _EPS else ret)))
        depth = target
    elif c.type == "peck_chip_break":
      depth = c.retract_z
      while depth > c.bottom_z + _EPS:
        target = max(depth - c.peck, c.bottom_z)
        out.append(Linear(here(target), c.f, "plunge"))
        depth = target
        if depth > c.bottom_z + _EPS:
          out.append(Rapid(here(min(depth + chip_break_retract, c.retract_z))))
      out.append(Rapid(here(ret)))
    elif tapping:
      out.append(Linear(here(c.bottom_z), c.f, "plunge"))
      if c.dwell > 0.0:
        out.append(Dwell(c.dwell))
      out.append(Spindle(spindle.rpm, not spindle.cw))
      out.append(Linear(here(c.retract_z), c.f, "retract"))
      out.append(Spindle(spindle.rpm, spindle.cw))
    elif c.type == "bore_feed_out":
      out.append(Linear(here(c.bottom_z), c.f, "plunge"))
      if c.dwell > 0.0:
        out.append(Dwell(c.dwell))
      out.append(Linear(here(c.retract_z), c.f, "retract"))
    if tapping or c.type == "bore_feed_out":
      out.append(Rapid(here(ret)))  # dropped below when ret == R
    z = ret
  return _drop_null_moves(out, start)


def end_position(c):
  """Where the tool is after the cycle: over the last hole at clearance (G98) or R (G99)."""
  last = c.points[-1]
  return Vec3(last.x, last.y, c.clearance_z if c.return_to_clearance else c.retract_z)


def _drop_null_moves(records, start):
  """Remove moves that go nowhere (e.g. the XY rapid when already over the hole)."""
  out = []
  pos = start
  for r in records:
    if isinstance(r, (Rapid, Linear)):
      if r.to == pos:
        continue
      pos = r.to
    out.append(r)
  return out
