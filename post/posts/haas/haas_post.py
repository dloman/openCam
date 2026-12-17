# Ported from FreeCAD CAM post processors (https://github.com/FreeCAD/FreeCAD, commit
# 9c2b215db1fd53729ce759051586c13718c8c50d): src/Mod/CAM/Path/Post/scripts/fanuc_legacy_post.py
# (Copyright (c) 2014 sliptonic, (c) 2021 shadowbane1000) and haas_post.py (Copyright 2026
# sliptonic). LGPL-2.1-or-later; the original notices are kept at the end of this file.
#
# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Haas mill post processor (package O3). SAFETY-CRITICAL: output is not proven on a machine.

Targets Haas vertical mills (Fanuc-style dialect, Next Generation Control). Written against the
campost API (post/runtime/README.md); runs inside the Wasmtime sandbox.

What comes from FreeCAD (see the notices at the end of this file):
  fanuc_legacy_post.py  program layout (% marks, header, preamble, operations, postamble),
                        modal suppression of repeated G codes and axis words, Z/R/Q always
                        written on the first canned-cycle block (DRILL_PARAM_REQ), spindle stop
                        and Z retract before a tool change, G43 H after every tool change,
                        upper-case comments.
  haas_post.py          Haas specifics: five-digit O number, safe-start codes
                        G17 G40 G49 G80 G90 G94, rigid tapping as S<rpm> alone ahead of the G84
                        block (a Haas has no M29 rigid-tap mode word), M05 before the retract,
                        the G53 G00 Z0. retract as an option.
What is new here: everything is driven by CLData records instead of FreeCAD path objects;
machine limits (spindle clamp, maximum arc sweep, listed cycles); refusal of records the
control cannot do (campost.Unsupported) or that would be unsafe (campost.InvalidRecord);
header tool list; coolant restore after a tool change; layout matched to the hand-written
drafts in fixtures/gcode.

Output (metric shown; G20 and inch formats when ProgramStart.metric is false):
  %
  O01001 (COMMENT)
  (header: post warning, machine, tool list)
  G90 G17 G40 G49 G80 G94 G21                 safe start
  (OPERATION)
  T1 M06 (TOOL DESCRIPTION)
  G00 G90 G54 X.. Y.. S.. M03                 XY at tool-change height, spindle on
  G43 H01 Z.. M08                             length offset with the first Z move, coolant
  ... moves, G02/G03 with IJK, canned cycles, G04 P<seconds with a decimal point> ...
  M09 / M05 / G28 G91 Z0. / G90               before the next tool change and at the end
  M30
  %

Properties (self.prop):
  retract              "g28" (default: G28 G91 Z0. then G90) or "g53" (G53 G00 Z0.)
  clamp_spindle        true (default): S above the machine maximum is clamped with a warning;
                       false: refused. Rigid tapping with a clamped spindle is always refused.
  sequence_numbers     false (default); true writes N10, N20, ... on every block after the
                       O line
  allow_tap_expansion  see campost: floating-holder expansion of taps the machine cannot cycle
  peck_clearance, chip_break_retract   see campost: only used when a cycle is expanded
"""
import campost
from campost import Format, Group, IntFormat, ModalState, Word, arcs, cycles
from campost.fmt import MM_PER_INCH

# --- Haas words (from FreeCAD haas_post.py / fanuc_legacy_post.py) ----------------------
SAFE_START = "G90 G17 G40 G49 G80 G94"
RETRACT = {"g28": ("G28 G91 Z0.", "G90"), "g53": ("G53 G00 Z0.",)}
PROGRAM_NUMBER_MAX = 99999
RESERVED_PROGRAMS = range(9000, 10000)  # O09000-O09999 belong to the control
EXTENDED_OFFSET_MAX = 99  # G154 P1-P99
LENGTH_OFFSET_MAX = 200  # H1-H200

MOTION = {"rapid": "G00", "linear": "G01", True: "G03", False: "G02"}
# Coolant: (on code, off code). Haas M07 is the shower-coolant option, not mist; air blast
# exists as M73 (tool air blast) and M83 (auto air jet) depending on options. Both are refused
# rather than guessed.
COOLANT = {"flood": ("M08", "M09"), "through_tool": ("M88", "M89")}
# Cycles this post writes natively, when the machine lists them. Everything else is expanded
# by campost (tapping only with allow_tap_expansion).
NATIVE_CYCLES = ("drill", "drill_dwell", "peck_full", "peck_chip_break", "tap_right",
                 "bore_feed_out")

_COMMENT_CHARS = frozenset("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789 .,-+=/*:#_")
_EPS = 1e-6


def comment(text):
  """'(TEXT)': upper case, only characters every Haas accepts in a comment. Parentheses,
  semicolons, '%' and anything else become spaces (a nested '(' or a '%' would end the comment
  or the program on some controls)."""
  cleaned = "".join(c if c in _COMMENT_CHARS else " " for c in str(text).upper())
  cleaned = " ".join(cleaned.split())
  return f"({cleaned})" if cleaned else None


class Post(campost.Post):

  # --- program start ----------------------------------------------------------------
  def on_program_start(self, r):
    self.retract = self.prop("retract", "g28").lower()
    if self.retract not in RETRACT:
      raise campost.InvalidRecord(f"property 'retract' must be g28 or g53, not {self.retract!r}")
    self.clamp_spindle = self.prop("clamp_spindle", True)
    self.sequence_numbers = self.prop("sequence_numbers", False)

    scale = 1.0 if self.metric else 1.0 / MM_PER_INCH
    xyz = Format(3 if self.metric else 4, scale=scale)
    self.feed_fmt = Format(3 if self.metric else 4, scale=scale)
    self.m = ModalState(
        motion=Group("motion"), plane=Group("plane"), wcs=Group("wcs"),
        x=Word("X", xyz), y=Word("Y", xyz), z=Word("Z", xyz), f=Word("F", self.feed_fmt))
    self.ijk = {k: Word(k, xyz, modal=False) for k in ("I", "J", "K")}
    self.cyc = {k: Word(k, xyz, modal=False) for k in ("Z", "R", "Q")}
    self.seconds = Format(3)  # dwell: always with a decimal point (no point = milliseconds)
    self.dia = Format(3)
    self.int = IntFormat()
    self.h_fmt = IntFormat(2)

    try:
      number = int(r.name)
    except ValueError:
      number = -1
    if not 1 <= number <= PROGRAM_NUMBER_MAX or number in RESERVED_PROGRAMS:
      raise campost.Unsupported(
          f"program name {r.name!r}: a Haas needs a program number from 1 to 99999 "
          "(O09000-O09999 are reserved by the control)")

    title = comment(r.comment)
    self.header = [f"O{IntFormat(5)(number)}" + (f" {title}" if title else "")]
    self.header.append("(OPENCAM HAAS POST - OUTPUT NOT VERIFIED ON A MACHINE)")
    if self.machine is not None and comment(self.machine.name):
      self.header.append(comment("MACHINE: " + self.machine.name))
    self.tools = []  # header tool list, in order of first use
    self.body = []
    self.first_tool = True
    self.section_lines = []  # operation comment, written before the next block
    self.pending_spindle = None  # spindle block waiting for the first move after a tool change
    self.pending_coolant = None  # coolant mode waiting for the G43 block
    self.pending_wcs = None
    self.pending_h = None
    self.coolant = "off"  # mode the control is running
    self.spindle_on = False
    self.rpm = 0  # S the control was given
    self.warned = set()
    self.m.plane("G17")  # from the safe start

  # --- output helpers ---------------------------------------------------------------
  def _block(self, *words):
    text = " ".join(str(w) for w in words if w)
    if text:
      self.body.append(text)

  def _begin(self):
    """Write the pending operation comment ahead of the next block."""
    for line in self.section_lines:
      self.body.append(line)
    self.section_lines = []

  def _flush_pending(self):
    """Write a spindle command that is still waiting, as its own block. Waiting coolant is
    only written once the tool is in the work (G43 block), never during a tool change."""
    if self.pending_spindle is not None:
      self._block(*self.pending_spindle)
      self.pending_spindle = None
    if self.pending_coolant is not None and self.position is not None:
      self._block(*self._coolant_codes(self.pending_coolant))
      self.pending_coolant = None

  def _retract_blocks(self):
    if self.coolant != "off":
      self._block(*self._coolant_codes("off"))
    if self.spindle_on:
      self._block("M05")
      self.spindle_on = False
    for line in RETRACT[self.retract]:
      self._block(line)
    self.m.reset("motion", "x", "y", "z")

  def _require_tool(self, what):
    if self.tool is None:
      raise campost.InvalidRecord(f"{what} before the first tool change: no tool length offset "
                                  "is active")

  def _require_cutting(self, what):
    if self.position is None:
      raise campost.InvalidRecord(f"{what} with unknown start position: the first move after "
                                  "a tool change must be a rapid")
    if not self.spindle_on:
      raise campost.InvalidRecord(f"{what} with the spindle stopped")

  def _feed(self, f):
    if not f > 0.0:
      raise campost.InvalidRecord(f"feed {f!r} must be positive")
    limits = [a.max_feed for a in (self.machine.x, self.machine.y, self.machine.z)
              if a.max_feed > 0.0] if self.machine else []
    if limits and f > min(limits) + _EPS:
      self._warn_once(f"feed {f:g} mm/min is above the machine's slowest axis maximum "
                f"{min(limits):g} mm/min; the control will limit it")
    return self.m.f(f)

  def _warn_once(self, message):
    if message not in self.warned:
      self.warned.add(message)
      self.warn(message)

  # --- sections and tools -----------------------------------------------------------
  def on_section_start(self, r):
    self._flush_pending()
    line = comment(r.op_name)
    if line:
      self.section_lines.append(line)
    code = self._wcs_code(r.wcs)
    if code != self.m.wcs.last:
      self.pending_wcs = code

  def _wcs_code(self, wcs):
    w = " ".join(wcs.upper().split())
    if w in ("G54", "G55", "G56", "G57", "G58", "G59"):
      return w
    for prefix in ("G54.1 P", "G154 P"):
      if w.startswith(prefix) and w[len(prefix):].isdigit():
        n = int(w[len(prefix):])
        if 1 <= n <= EXTENDED_OFFSET_MAX:
          return f"G154 P{n}"
    raise campost.Unsupported(f"work offset {wcs!r}: a Haas has G54-G59 and G154 P1-P99")

  def on_tool_change(self, r):
    capacity = self.machine.tool_capacity if self.machine else 0
    if r.number < 1 or (capacity > 0 and r.number > capacity):
      raise campost.Unsupported(f"tool T{r.number}: the machine has pockets 1 to {capacity}")
    if not 1 <= r.h <= LENGTH_OFFSET_MAX:
      raise campost.InvalidRecord(f"tool T{r.number} has length offset H{r.h}; it must be 1 to "
                                  f"{LENGTH_OFFSET_MAX} (H0 would run without a length offset)")
    self._flush_pending_spindle_only()
    restore = self.pending_coolant if self.pending_coolant is not None else (
        self.coolant if self.coolant != "off" else None)
    self.pending_coolant = None
    if not self.first_tool:
      self._retract_blocks()
    self._begin()
    self._block(f"T{self.int(r.number)}", "M06", comment(r.desc))
    self.first_tool = False
    self.coolant = "off"
    self.spindle_on = False
    self.rpm = 0
    self.pending_h = r.h
    self.pending_coolant = restore  # coolant stays on across a tool change in CLData
    self.m.reset("motion", "x", "y", "z", "f")
    if not any(t[0] == r.number for t in self.tools):
      self.tools.append((r.number, r.cutter.diameter, r.desc))

  def _flush_pending_spindle_only(self):
    if self.pending_spindle is not None:
      self._block(*self.pending_spindle)
      self.pending_spindle = None
      self.spindle_on = True

  # --- spindle and coolant ----------------------------------------------------------
  def on_spindle(self, r):
    self._require_tool("spindle")
    if r.rpm < 0.0:
      raise campost.InvalidRecord(f"spindle speed {r.rpm!r} must not be negative")
    self._begin()
    if r.rpm == 0.0:
      self.pending_spindle = None
      self._block("M05")
      self.spindle_on = False
      self.rpm = 0
      return
    rpm = r.rpm
    limit = self.machine.max_spindle_rpm if self.machine else 0.0
    if limit > 0.0 and rpm > limit:
      if not self.clamp_spindle:
        raise campost.Unsupported(f"spindle speed {rpm:g} rpm is above the machine maximum "
                                  f"{limit:g} rpm")
      self.warn(f"spindle speed {rpm:g} rpm clamped to the machine maximum {limit:g} rpm")
      rpm = limit
    s = int(round(rpm))
    if s < 1:
      raise campost.InvalidRecord(f"spindle speed {r.rpm!r} rounds to S0")
    words = (f"S{self.int(s)}", "M03" if r.cw else "M04")
    self._flush_pending_spindle_only()
    if self.position is None:
      self.pending_spindle = words  # written with the first XY move after the tool change
    else:
      self._block(*words)
    self.spindle_on = True
    self.rpm = s

  def _coolant_codes(self, mode):
    """Blocks' words to go from the running coolant to `mode`; updates self.coolant."""
    words = []
    if mode != self.coolant:
      if self.coolant != "off":
        words.append(COOLANT[self.coolant][1])
      if mode != "off":
        words.append(COOLANT[mode][0])
    self.coolant = mode
    return words

  def on_coolant(self, r):
    if r.mode != "off" and r.mode not in COOLANT:
      raise campost.Unsupported(
          f"coolant '{r.mode}': this Haas post writes flood (M08) and through-spindle (M88) "
          "only; M07 is the shower option and air blast codes depend on the machine's options")
    self._begin()
    if self.position is None and r.mode != "off":
      self.pending_coolant = r.mode  # written on the G43 block of the next tool
      return
    if r.mode == "off":
      self.pending_coolant = None
    for code in self._coolant_codes(r.mode):
      self._block(code)

  # --- moves ------------------------------------------------------------------------
  def on_rapid(self, r):
    self._require_tool("rapid")
    self._begin()
    if self.position is None:
      # First move after a tool change: XY at the tool-change height with the work offset
      # and spindle start, then the length offset with the Z move (and coolant).
      spindle = self.pending_spindle or ()
      self.pending_spindle = None
      wcs = self.m.wcs.force(self.pending_wcs or self.m.wcs.last or "G54")
      self.pending_wcs = None
      self._block(self.m.motion.force("G00"), "G90", wcs, self.m.x.force(r.to.x),
                  self.m.y.force(r.to.y), *spindle)
      coolant = []
      if self.pending_coolant is not None:
        coolant = self._coolant_codes(self.pending_coolant)
        self.pending_coolant = None
      self._block("G43", f"H{self.h_fmt(self.pending_h)}", self.m.z.force(r.to.z), *coolant)
      self.pending_h = None
      return
    self._flush_pending()
    wcs = self.m.wcs(self.pending_wcs) if self.pending_wcs else None
    self.pending_wcs = None
    xyz = [self.m.x(r.to.x), self.m.y(r.to.y), self.m.z(r.to.z)]
    if wcs is None and not any(xyz):
      return  # already there
    # A work offset change gets its own explicit G00 (never inherited from an earlier block).
    self._block(self.m.motion.force("G00") if wcs else self.m.motion("G00"), wcs, *xyz)

  def _no_pending_wcs(self, what):
    if self.pending_wcs:
      raise campost.InvalidRecord(f"work offset change to {self.pending_wcs} must be followed "
                                  f"by a rapid, not a {what}")

  def on_linear(self, r):
    self._require_cutting("feed move")
    self._no_pending_wcs("feed move")
    self._begin()
    self._flush_pending()
    xyz = [self.m.x(r.to.x), self.m.y(r.to.y), self.m.z(r.to.z)]
    if not any(xyz):
      return  # zero-length move
    self._block(self.m.motion("G01"), *xyz, self._feed(r.f))

  def on_circular(self, r):
    self._require_cutting("arc")
    self._no_pending_wcs("arc")
    if self.machine is not None and not self.machine.capabilities.arcs_ijk_incremental:
      raise campost.Unsupported("the machine declares absolute arc centers; a Haas reads I/J/K "
                                "incremental from the arc start")
    self._begin()
    self._flush_pending()
    axis_words = (("I", self.m.x), ("J", self.m.y), ("K", self.m.z))
    for seg in self.split_arc(r):
      in_plane = seg.center_offsets(incremental=True)  # e.g. {"I": .., "J": ..} for G17
      # The in-plane end point is always written (a G02/G03 without it would be a full circle
      # on a Haas); the axis normal to the plane only when it moves (helix).
      axes = [w.force(v) if c in in_plane else w(v) for (c, w), v in zip(axis_words, seg.end)]
      self._block(self.m.plane(arcs.PLANE_CODES[seg.plane]), self.m.motion(MOTION[seg.ccw]),
                  *axes, *(self.ijk[k](v) for k, v in in_plane.items()), self._feed(r.f))

  # --- canned cycles ----------------------------------------------------------------
  def on_cycle(self, r):
    self._require_tool("canned cycle")
    self._no_pending_wcs("canned cycle")
    self._begin()
    self._flush_pending()
    zero_dwell_g82 = r.type == "drill_dwell" and not r.dwell > 0.0  # written as G81
    listed = self.machine.capabilities.cycles if self.machine else ()
    if (r.type not in NATIVE_CYCLES or not self.cycle_supported(r)
        or (zero_dwell_g82 and "G81" not in listed)):
      self.expand(r)  # campost: plain moves through on_rapid / on_linear / on_dwell
      return
    # Same checks as the expansion (R above bottom, clearance above R, start not below R,
    # positive feed, running spindle in the tap's direction), so the native and expanded
    # cycles accept exactly the same records.
    try:
      cycles.expand_cycle(r, self.position, self.spindle, allow_tap_expansion=True,
                          peck_clearance=1.0, chip_break_retract=0.5)
    except cycles.CycleError as e:
      raise campost.InvalidRecord(str(e)) from None
    self._require_cutting("canned cycle")
    code = cycles.CYCLE_CODES[r.type]
    if zero_dwell_g82:
      code = "G81"  # same motion without the dwell
    if r.dwell > 0.0 and r.type != "drill_dwell":
      raise campost.Unsupported(f"{code} with a dwell: this post writes a bottom dwell only "
                                "for G82 (drill_dwell)")
    if r.type == "tap_right":
      if r.peck > 0.0:
        raise campost.Unsupported("peck tapping (G84 Q) is not written by this post")
      self._check_tap_feed(r)

    self._block(self.m.plane("G17"))  # drilling along Z needs G17; written only if not active
    if r.return_to_clearance and abs(self.position.z - r.clearance_z) > _EPS:
      # G98 returns to the Z the cycle starts from: put the tool at the record's clearance.
      self._block(self.m.motion.force("G00"), self.m.z(r.clearance_z))
    if r.type == "tap_right":
      self._block(f"S{self.int(self.rpm)}")  # Haas rigid tap: S alone ahead of the G84 block

    first = r.points[0]
    words = [self.m.x.force(first.x), self.m.y.force(first.y), self.cyc["Z"](r.bottom_z),
             self.cyc["R"](r.retract_z)]
    if r.type in ("peck_full", "peck_chip_break"):
      words.append(self.cyc["Q"](r.peck))
    if code == "G82":
      words.append(f"P{self.seconds(r.dwell)}")
    self._feed(r.f)  # checks and warns
    words.append(self.m.f.force(r.f))
    self._block("G98" if r.return_to_clearance else "G99", code, *words)
    for p in r.points[1:]:
      xy = [self.m.x(p.x), self.m.y(p.y)]
      if not any(xy):
        xy = [self.m.x.force(p.x)]  # same hole again: a block needs an axis word to drill
      self._block(*xy)
    self._block("G80")
    # After G80 the next move states its motion code and every axis again.
    self.m.reset("motion", "x", "y", "z")

  def _check_tap_feed(self, r):
    cutter = self.tool.cutter if self.tool is not None else None
    if self.spindle is not None and self.rpm != int(round(self.spindle.rpm)):
      raise campost.InvalidRecord(
          f"rigid tap with the spindle clamped from {self.spindle.rpm:g} to {self.rpm} rpm: "
          "feed and speed would no longer match the thread pitch")
    if cutter is not None and cutter.thread_pitch > 0.0:
      expected = cutter.thread_pitch * self.rpm
      if abs(r.f - expected) > max(0.001, 1e-4 * expected):
        raise campost.InvalidRecord(
            f"rigid tap feed {r.f:g} mm/min does not match pitch {cutter.thread_pitch:g} mm x "
            f"S{self.rpm} = {expected:g} mm/min")

  # --- other records ----------------------------------------------------------------
  def on_dwell(self, r):
    if r.s < 0.0:
      raise campost.InvalidRecord(f"dwell {r.s!r} s must not be negative")
    self._begin()
    self._flush_pending()
    if self.seconds(r.s) in ("0.", "0"):
      self.warn(f"dwell of {r.s!r} s rounds to zero and is not written")
      return
    self._block("G04", f"P{self.seconds(r.s)}")

  def on_comment(self, r):
    self._begin()
    self._block(comment(r.text))

  def on_section_end(self, r):
    self._begin()
    self._flush_pending()

  def on_program_end(self, r):
    self._begin()
    self._flush_pending()
    if self.pending_coolant is not None:
      self.warn(f"coolant '{self.pending_coolant}' was requested after the last move and is "
                "not written")
    self._retract_blocks()
    self._block("M30")
    self.write("%")
    for line in self.header:
      self.write(line)
    for number, diameter, desc in self.tools:
      self.write(comment(f"T{number} D={self.dia(diameter)} - {desc}"))
    units = "G21" if self.metric else "G20"
    lines = [f"{SAFE_START} {units}"] + self.body
    for i, line in enumerate(lines):
      self.write(f"N{10 * (i + 1)} {line}" if self.sequence_numbers else line)
    self.write("%")


# --- Original FreeCAD notices -----------------------------------------------------------
#
# fanuc_legacy_post.py:
# ***************************************************************************
# *   Copyright (c) 2014 sliptonic <shopinthewoods@gmail.com>               *
# *   Copyright (c) 2021 shadowbane1000 <tyler@colberts.us>                 *
# *                                                                         *
# *   This file is part of the FreeCAD CAx development system.              *
# *                                                                         *
# *   This program is free software; you can redistribute it and/or modify  *
# *   it under the terms of the GNU Lesser General Public License (LGPL)    *
# *   as published by the Free Software Foundation; either version 2 of     *
# *   the License, or (at your option) any later version.                   *
# *   for detail see the LICENCE text file.                                 *
# *                                                                         *
# *   FreeCAD is distributed in the hope that it will be useful,            *
# *   but WITHOUT ANY WARRANTY; without even the implied warranty of        *
# *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the         *
# *   GNU Lesser General Public License for more details.                   *
# *                                                                         *
# *   You should have received a copy of the GNU Library General Public     *
# *   License along with FreeCAD; if not, write to the Free Software        *
# *   Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  *
# *   USA                                                                   *
# *                                                                         *
# ***************************************************************************
# (The file's SPDX tag is LGPL-2.1-or-later.)
#
# haas_post.py:
# SPDX-FileCopyrightText: 2026 sliptonic <shopinthewoods@gmail.com>
# SPDX-FileNotice: Part of the FreeCAD project.
# (The file's SPDX tag is LGPL-2.1-or-later.)
#   FreeCAD is free software: you can redistribute it and/or modify
#   it under the terms of the GNU Lesser General Public License as
#   published by the Free Software Foundation, either version 2.1
#   of the License, or (at your option) any later version.
#
#   FreeCAD is distributed in the hope that it will be useful,
#   but WITHOUT ANY WARRANTY; without even the implied warranty
#   of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
#   See the GNU Lesser General Public License for more details.
#
#   You should have received a copy of the GNU Lesser General Public
#   License along with FreeCAD. If not, see https://www.gnu.org/licenses
#
# This file as a whole is distributed under AGPL-3.0-or-later, which LGPL-2.1-or-later allows
# (LGPL-2.1 section 3 / GPL-3.0 compatibility).
