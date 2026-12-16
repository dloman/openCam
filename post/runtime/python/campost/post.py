# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Base class for post processors.

A post is a Python file that defines `class Post(campost.Post)` and overrides one callback per
CLData record type it handles:

  on_program_start  on_section_start  on_tool_change  on_spindle  on_coolant
  on_rapid  on_linear  on_circular  on_cycle  on_dwell  on_comment
  on_section_end  on_program_end

Callbacks write blocks with self.write(...). Every callback a post does not override raises
Unsupported, so a record is never dropped silently. The one exception is on_cycle: by default
it expands cycles the machine does not list in machine.capabilities.cycles into plain moves
and passes them to on_rapid / on_linear / on_dwell / on_spindle; posts that emit canned cycles
override it and call self.expand(record) for the ones they cannot emit.

State kept for the post (read-only for posts; updated after each callback returns):
  self.position   Vec3 of the tool tip before the current record, or None when unknown
                  (before the first move, and after a tool change until the next move)
  self.spindle    the active Spindle record, or None
  self.tool       the active ToolChange record, or None
  self.metric     True for metric output (from ProgramStart)
"""
from campost import arcs, cycles
from campost.records import (Circular, Comment, Coolant, Cycle, Dwell, Linear, ProgramEnd,
                             ProgramStart, Rapid, SectionEnd, SectionStart, Spindle, ToolChange)


class Unsupported(Exception):
  """Raised by a post that cannot output a record (reported as kUnsupported)."""


class InvalidRecord(Exception):
  """A record the post API itself rejects as unsafe or inconsistent (kInvalidArgument)."""


_CALLBACKS = {
    ProgramStart: "on_program_start",
    SectionStart: "on_section_start",
    ToolChange: "on_tool_change",
    Spindle: "on_spindle",
    Coolant: "on_coolant",
    Rapid: "on_rapid",
    Linear: "on_linear",
    Circular: "on_circular",
    Cycle: "on_cycle",
    Dwell: "on_dwell",
    Comment: "on_comment",
    SectionEnd: "on_section_end",
    ProgramEnd: "on_program_end",
}

_TRUE = {"1", "true", "yes", "on"}
_FALSE = {"0", "false", "no", "off"}


class Post:
  def __init__(self):
    self.machine = None
    self.properties = {}
    self.position = None
    self.spindle = None
    self.tool = None
    self.metric = True
    self._lines = []
    self._warnings = []

  # --- output ---------------------------------------------------------------------------
  def write(self, *words):
    """Write one block: the non-empty words joined by single spaces. Empty blocks are
    skipped."""
    text = " ".join(str(w) for w in words if w is not None and w != "")
    if "\n" in text or "\r" in text:
      raise ValueError("write() takes one block; line breaks are added by the runtime")
    if text:
      self._lines.append(text)

  def warn(self, message):
    """Add a warning to the post output (shown to the user, not written into the program)."""
    self._warnings.append(str(message))

  # --- properties -----------------------------------------------------------------------
  def prop(self, name, default):
    """User property `name` converted to the type of `default` (bool, int, float or str)."""
    raw = self.properties.get(name)
    if raw is None:
      return default
    try:
      if isinstance(default, bool):
        low = raw.strip().lower()
        if low in _TRUE:
          return True
        if low in _FALSE:
          return False
        raise ValueError(raw)
      if isinstance(default, int):
        return int(raw)
      if isinstance(default, float):
        return float(raw)
      return raw
    except ValueError:
      raise InvalidRecord(f"property '{name}': cannot read {raw!r} as "
                          f"{type(default).__name__}") from None

  # --- helpers for posts ----------------------------------------------------------------
  def split_arc(self, record, max_sweep=None):
    """ArcSegments for a Circular record from the current position. max_sweep defaults to
    machine.capabilities.max_arc_sweep (0 = no limit)."""
    if self.position is None:
      raise InvalidRecord("arc with unknown start position: no move before it")
    if max_sweep is None:
      max_sweep = self.machine.capabilities.max_arc_sweep if self.machine else 0.0
    try:
      return arcs.split_arc(self.position, record, max_sweep)
    except arcs.ArcError as e:
      raise InvalidRecord(str(e)) from None

  def cycle_supported(self, record):
    """True when the machine lists the G-code for this cycle type."""
    code = cycles.CYCLE_CODES.get(record.type)
    return bool(self.machine) and code in self.machine.capabilities.cycles

  def expand(self, record):
    """Expand a Cycle record into plain moves and handle each of them."""
    try:
      moves = cycles.expand_cycle(
          record, self.position, self.spindle,
          peck_clearance=self.prop("peck_clearance", 1.0),
          chip_break_retract=self.prop("chip_break_retract", 0.5),
          allow_tap_expansion=self.prop("allow_tap_expansion", False))
    except cycles.CycleError as e:
      raise InvalidRecord(str(e)) from None
    for m in moves:
      self.handle(m)

  # --- default callbacks ----------------------------------------------------------------
  def on_cycle(self, record):
    if self.cycle_supported(record):
      raise Unsupported(f"the machine has {cycles.CYCLE_CODES[record.type]} but this post does "
                        "not emit canned cycles; override on_cycle")
    self.expand(record)

  def __getattr__(self, name):
    if name.startswith("on_") and name in _CALLBACKS.values():
      def missing(record):
        raise Unsupported(f"this post does not handle {type(record).__name__} records")
      return missing
    raise AttributeError(name)

  # --- dispatch (used by the runtime) ---------------------------------------------------
  def handle(self, record):
    """Call the callback for `record`, then update position and modal state."""
    name = _CALLBACKS.get(type(record))
    if name is None:
      raise InvalidRecord(f"not a CLData record: {record!r}")
    if isinstance(record, ProgramStart):
      self.metric = record.metric  # before the callback, so it can set up its formats
    getattr(self, name)(record)
    if isinstance(record, (Rapid, Linear, Circular)):
      self.position = record.to
    elif isinstance(record, Cycle):
      self.position = cycles.end_position(record)
    elif isinstance(record, Spindle):
      self.spindle = record
    elif isinstance(record, ToolChange):
      # The control stops the spindle and moves to its tool-change position: the tool's
      # place in the work frame is unknown until the next rapid states all axes.
      self.tool = record
      self.spindle = None
      self.position = None

  def program_text(self):
    return "".join(line + "\n" for line in self._lines)

  def warnings(self):
    return list(self._warnings)
