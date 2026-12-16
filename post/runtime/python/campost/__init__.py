# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""campost: the post-processor API (package O2, decision 0004).

Posts are Python files that define `class Post(campost.Post)`; see campost.post for the
callbacks. They run inside a WebAssembly sandbox (Wasmtime + CPython for WASI) with no file,
network, or process access, a fixed clock, and a fixed random seed.

Modules:
  records  CLData records (mirror of engine/ports/cldata.h)
  machine  machine definition (mirror of engine/types/machine.h)
  fmt      number formatting for NC words
  modal    modal words and code groups
  arcs     arc planes, sweep, splitting, IJK and R words
  cycles   canned-cycle expansion into plain moves
  freecad  FreeCAD-style command list, for porting FreeCAD post processors
"""
from campost import arcs, cycles, fmt, freecad, machine, modal, records
from campost.fmt import Format, IntFormat
from campost.modal import Group, ModalState, Word, block
from campost.post import InvalidRecord, Post, Unsupported
from campost.records import (Circular, Comment, Coolant, Cutter, Cycle, Dwell, Linear,
                             ProgramEnd, ProgramStart, Rapid, SectionEnd, SectionStart, Spindle,
                             ToolChange, Vec2, Vec3)

API_VERSION = 1

__all__ = [
    "API_VERSION", "Circular", "Comment", "Coolant", "Cutter", "Cycle", "Dwell", "Format",
    "Group", "IntFormat", "InvalidRecord", "Linear", "ModalState", "Post", "ProgramEnd",
    "ProgramStart", "Rapid", "SectionEnd", "SectionStart", "Spindle", "ToolChange",
    "Unsupported", "Vec2", "Vec3", "Word", "arcs", "block", "cycles", "fmt", "freecad",
    "machine", "modal", "records",
]
