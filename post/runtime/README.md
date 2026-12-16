<!-- SPDX-License-Identifier: AGPL-3.0-or-later -->
<!-- Copyright (C) 2026 The cam contributors -->
# Post runtime (package O2)

Post processors are Python files run in a sandbox: CPython built for WebAssembly
(`python.wasm`) inside an embedded Wasmtime runtime (decision 0004,
`docs/decisions/0004-python-posts.md`). The C++ side is `engine/adapters/wasmtime`; this
directory holds the Python API posts import (`python/campost`), its tests, and test posts.

## Writing a post

A post is one `.py` file that defines `class Post(campost.Post)` and overrides one callback per
CLData record type:

```python
import campost
from campost import Format, Group, ModalState, Word

class Post(campost.Post):
  def on_program_start(self, r):
    xyz = Format(3)  # "X12.", "X-0.5"
    self.m = ModalState(motion=Group(), x=Word("X", xyz), y=Word("Y", xyz), z=Word("Z", xyz))
    self.write("%")

  def on_rapid(self, r):
    self.write(self.m.motion("G0"), self.m.x(r.to.x), self.m.y(r.to.y), self.m.z(r.to.z))
  ...
```

- **Callbacks:** `on_program_start`, `on_section_start`, `on_tool_change`, `on_spindle`,
  `on_coolant`, `on_rapid`, `on_linear`, `on_circular`, `on_cycle`, `on_dwell`, `on_comment`,
  `on_section_end`, `on_program_end`. Records are in `campost.records` (mm, mm/min, radians,
  seconds). A callback the post does not define makes the run fail with kUnsupported: records
  are never dropped silently.
- **State:** `self.position` (None until the first move and after each tool change),
  `self.spindle`, `self.tool`, `self.metric`, `self.machine`, `self.properties`.
- **Output:** `self.write(*words)` writes one block; `self.warn(text)` adds a warning for the
  user. `print()` never reaches the program; printed text comes back as warnings.
- **Arcs:** `self.split_arc(record)` splits at the machine's maximum sweep and gives each
  segment's `motion_code()`, `center_offsets()` (IJK) and `r_value()` (signed R). Arcs whose
  start and end radii differ by more than 0.002 mm are rejected.
- **Cycles:** by default, cycles the machine does not list are expanded into plain moves.
  A post that emits canned cycles overrides `on_cycle` and calls `self.expand(record)` for the
  ones it cannot emit. Tapping is only expanded with the property `allow_tap_expansion=true`
  (floating holders).
- **Properties:** `self.prop("name", default)` reads a user property as the default's type.
- **Errors:** raise `campost.Unsupported("why")` for a record the control cannot do. Any other
  exception is reported as kParse with the post file, line, and record index.
- **Porting FreeCAD posts:** `campost.freecad.commands(records)` gives a FreeCAD-style command
  list (`Name`, `Parameters`); see that module for what still has to change.

## What a post can and cannot do

Allowed: the Python standard library (pure Python only), and reading files in its own
directory. Not available: other host files, writing any file, network, processes, native
modules, the real clock (every clock reads 2000-01-01T00:00:00Z), real randomness, sleeping.
A run is stopped with kCancelled when it uses up its fuel (about two minutes of work by
default), its memory (1 GiB), or its output cap (256 MiB).

## Tests

`bazel test //engine/adapters/wasmtime:wasmtime_post_runtime_test` runs the campost unit tests
(`python/tests`) inside the sandbox, compares the trivial test post's output for every fixture
stream with `testdata/golden` (the same bytes on every platform), and checks errors, sandbox
escapes, and limits. For quick iteration the unit tests also run on a host Python 3.11+:
`cd post/runtime/python && python3 -m unittest discover -s tests -t tests`.

The golden files come from `testdata/trivial_post.py`, which is **not for machining**: they
prove the runtime is deterministic, not that the program is safe. Changing them needs a reason
in the commit message.
