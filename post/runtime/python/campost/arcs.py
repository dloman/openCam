# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Arc rules: plane mapping, sweep, splitting, and IJK / R words.

Plane convention (same as G17 / G18 / G19): each plane has in-plane axes (u, v) and a normal n
with u x v = n.
  xy (G17): u = X, v = Y, n = Z
  xz (G18): u = Z, v = X, n = Y
  yz (G19): u = Y, v = Z, n = X
"ccw" means counterclockwise looking from +n toward the origin, i.e. G3. Only the in-plane
components of the CLData center are used; the normal axis moves linearly with swept angle
(helix), from the start position to `to`.

Sweep: the arc from start to end in the given direction; a full circle when start and end
coincide in the plane; plus 2*pi per extra turn.
"""
import math

from campost.records import Vec3

TWO_PI = 2.0 * math.pi

# Positions closer than this in the plane count as the same point (full circle).
SAME_POINT_MM = 1e-7

PLANE_CODES = {"xy": "G17", "xz": "G18", "yz": "G19"}
_AXES = {"xy": (0, 1, 2), "xz": (2, 0, 1), "yz": (1, 2, 0)}  # (u, v, n) indices into Vec3
_CENTER_LETTERS = ("I", "J", "K")  # X, Y, Z offsets


class ArcError(ValueError):
  """An arc that cannot be posted as given (inconsistent radius, unknown plane, ...)."""


class ArcSegment:
  """One arc block: start and end (Vec3), center (Vec3; normal component = start's), plane,
  direction, sweep in radians (> 0), and radius."""

  __slots__ = ("start", "end", "center", "plane", "ccw", "sweep", "radius")

  def __init__(self, start, end, center, plane, ccw, sweep, radius):
    self.start, self.end, self.center = start, end, center
    self.plane, self.ccw, self.sweep, self.radius = plane, ccw, sweep, radius

  def __repr__(self):
    return (f"ArcSegment(start={tuple(self.start)}, end={tuple(self.end)}, "
            f"center={tuple(self.center)}, plane={self.plane!r}, ccw={self.ccw}, "
            f"sweep={self.sweep!r}, radius={self.radius!r})")

  def motion_code(self):
    return "G3" if self.ccw else "G2"

  def center_offsets(self, incremental=True):
    """In-plane center words as {"I": value, "J": value} (letters depend on the plane).
    Incremental: center minus start (Fanuc/Haas default). Absolute: the center itself."""
    u, v, _ = _AXES[self.plane]
    out = {}
    for axis in sorted((u, v)):
      value = self.center[axis] - self.start[axis] if incremental else self.center[axis]
      out[_CENTER_LETTERS[axis]] = value
    return out

  def r_value(self):
    """Signed R word: +radius up to 180 degrees, -radius above (Fanuc convention).
    A full circle cannot be written with R."""
    if self.sweep >= TWO_PI - 1e-9:
      raise ArcError("a full circle cannot be written with R; use IJK or split the arc")
    return self.radius if self.sweep <= math.pi + 1e-12 else -self.radius


def _plane_axes(plane):
  try:
    return _AXES[plane]
  except KeyError:
    raise ArcError(f"unknown arc plane '{plane}'") from None


def sweep_of(start, circ):
  """Total swept angle (radians, > 0) of a Circular record starting at `start`."""
  u, v, _ = _plane_axes(circ.plane)
  su, sv = start[u] - circ.center[u], start[v] - circ.center[v]
  eu, ev = circ.to[u] - circ.center[u], circ.to[v] - circ.center[v]
  if math.hypot(circ.to[u] - start[u], circ.to[v] - start[v]) <= SAME_POINT_MM:
    base = TWO_PI
  else:
    a0, a1 = math.atan2(sv, su), math.atan2(ev, eu)
    base = (a1 - a0) % TWO_PI if circ.ccw else (a0 - a1) % TWO_PI
    if base == 0.0:
      base = TWO_PI
  if circ.turns < 0:
    raise ArcError("arc turns must not be negative")
  return base + TWO_PI * circ.turns


def split_arc(start, circ, max_sweep=0.0, radius_tolerance=0.002):
  """Split a Circular record into ArcSegments of at most `max_sweep` radians each
  (0 = no limit except that a segment never exceeds one full turn).

  Raises ArcError when the start and end radii differ by more than `radius_tolerance` mm:
  posting such an arc would make the control alarm or cut a different path.
  """
  u, v, n = _plane_axes(circ.plane)
  r0 = math.hypot(start[u] - circ.center[u], start[v] - circ.center[v])
  r1 = math.hypot(circ.to[u] - circ.center[u], circ.to[v] - circ.center[v])
  if r0 <= SAME_POINT_MM:
    raise ArcError("arc start lies on its center")
  if abs(r0 - r1) > radius_tolerance:
    raise ArcError(f"arc start radius {r0!r} and end radius {r1!r} differ by more than "
                   f"{radius_tolerance} mm")
  sweep = sweep_of(start, circ)
  limit = TWO_PI if max_sweep <= 0.0 else min(max_sweep, TWO_PI)
  count = max(1, math.ceil(sweep / limit - 1e-9))
  step = sweep / count
  a0 = math.atan2(start[v] - circ.center[v], start[u] - circ.center[u])
  sign = 1.0 if circ.ccw else -1.0
  segments = []
  previous = start
  for k in range(1, count + 1):
    if k == count:
      end = circ.to  # exact end point, never a recomputed one
    else:
      a = a0 + sign * step * k
      p = [0.0, 0.0, 0.0]
      p[u] = circ.center[u] + r0 * math.cos(a)
      p[v] = circ.center[v] + r0 * math.sin(a)
      p[n] = start[n] + (circ.to[n] - start[n]) * (k / count)
      end = Vec3(*p)
    c = [0.0, 0.0, 0.0]
    c[u], c[v], c[n] = circ.center[u], circ.center[v], previous[n]
    segments.append(ArcSegment(previous, end, Vec3(*c), circ.plane, circ.ccw, step, r0))
    previous = end
  return segments
