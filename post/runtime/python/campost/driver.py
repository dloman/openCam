# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Entry point run inside the sandbox: python -m campost.driver

Protocol with the host (engine/adapters/wasmtime):
  stdin   line 1: request {"t": "post_request", "version": 1, "mode": "check" | "run",
                           "post": "/post/<file>.py", "machine": {...}, "properties": {...}}
          then, in run mode: the CLData stream as JSON Lines (engine/cldata/jsonl_codec),
          starting with its header {"t": "cldata", "version": 1}.
  stdout  the NC program text ('\n' line endings), run mode only.
  stderr  JSON lines: {"t": "warning", "message": ...} for each post warning, then exactly one
          final line, {"t": "done"} or {"t": "error", "code": ..., "message": ...} with
          code one of parse | unsupported | invalid_argument | cancelled | internal.
Anything else on stderr means the interpreter failed before the driver could report.
"""
import importlib.util
import json
import sys
import traceback

PROTOCOL_VERSION = 1
MAX_PRINTED_LINES = 100

# The protocol streams, saved before any post code runs. While the post runs, sys.stdout and
# sys.stderr are replaced so print() in a post cannot leak into the NC program or the protocol.
_STDOUT = sys.stdout
_STDERR = sys.stderr


class _Printed:
  """Collects text a post prints; reported as warnings, never part of the program."""

  def __init__(self):
    self.text = []

  def write(self, s):
    self.text.append(str(s))
    return len(s)

  def flush(self):
    pass

  def lines(self):
    lines = "".join(self.text).splitlines()
    if len(lines) > MAX_PRINTED_LINES:
      lines = lines[:MAX_PRINTED_LINES] + [f"... {len(lines) - MAX_PRINTED_LINES} more lines"]
    return [f"post printed: {l}" for l in lines]


class _Failure(Exception):
  def __init__(self, code, message):
    super().__init__(message)
    self.code = code
    self.message = message


def _emit(obj):
  _STDERR.write(json.dumps(obj, sort_keys=True, ensure_ascii=True) + "\n")


def _location(exc, post_path):
  """'file:line' of the innermost frame in the post file, else of the innermost frame."""
  frames = traceback.extract_tb(exc.__traceback__)
  in_post = [f for f in frames if f.filename == post_path]
  frame = (in_post or frames or [None])[-1]
  if frame is None:
    return post_path
  return f"{frame.filename}:{frame.lineno}"


def _load_post(path):
  import campost
  spec = importlib.util.spec_from_file_location("cam_post", path)
  if spec is None or spec.loader is None:
    raise _Failure("parse", f"{path}: not a Python post file")
  module = importlib.util.module_from_spec(spec)
  try:
    spec.loader.exec_module(module)
  except FileNotFoundError:
    raise _Failure("parse", f"{path}: post file not found in the sandbox") from None
  except SyntaxError as e:
    raise _Failure("parse", f"{e.filename}:{e.lineno}: SyntaxError: {e.msg}") from None
  except MemoryError:
    raise
  except BaseException as e:  # noqa: BLE001 - any failure while importing the post
    raise _Failure("parse", f"{_location(e, path)}: {type(e).__name__}: {e}") from None
  cls = getattr(module, "Post", None)
  if not (isinstance(cls, type) and issubclass(cls, campost.Post)):
    raise _Failure("parse", f"{path}: the post must define class Post(campost.Post)")
  try:
    post = cls()
  except BaseException as e:  # noqa: BLE001
    raise _Failure("parse", f"{_location(e, path)}: {type(e).__name__}: {e}") from None
  if "_lines" not in post.__dict__:
    raise _Failure("parse", f"{path}: Post.__init__ must call super().__init__()")
  return post


def _records(lines):
  from campost import records
  if not lines:
    raise _Failure("invalid_argument", "empty CLData stream")
  header = json.loads(lines[0])
  if header.get("t") != "cldata" or header.get("version") != records.CLDATA_VERSION:
    raise _Failure("invalid_argument", f"unsupported CLData header {lines[0]!r}")
  out = []
  for i, line in enumerate(lines[1:]):
    if not line.strip():
      continue
    try:
      out.append(records.from_json(json.loads(line)))
    except (ValueError, records.RecordError) as e:
      raise _Failure("invalid_argument", f"CLData record {i}: {e}") from None
  return out


def _run(request, lines):
  import campost
  from campost import machine as machine_mod
  post_path = request["post"]
  post = _load_post(post_path)
  if request["mode"] == "check":
    return post, ""
  post.machine = machine_mod.from_json(request["machine"])
  post.properties = dict(request["properties"])
  recs = _records(lines)
  for i, rec in enumerate(recs):
    try:
      post.handle(rec)
    except campost.Unsupported as e:
      raise _Failure("unsupported", f"record {i} ({type(rec).__name__}): {e}") from None
    except campost.InvalidRecord as e:
      raise _Failure("invalid_argument", f"record {i} ({type(rec).__name__}): {e}") from None
    except MemoryError:
      raise
    except BaseException as e:  # noqa: BLE001 - a bug in the post script
      raise _Failure("parse", f"record {i} ({type(rec).__name__}): {_location(e, post_path)}: "
                     f"{type(e).__name__}: {e}") from None
  return post, post.program_text()


def main():
  printed = _Printed()
  try:
    data = sys.stdin.buffer.read().decode("utf-8")
    lines = data.split("\n")
    request = json.loads(lines[0])
    if request.get("t") != "post_request" or request.get("version") != PROTOCOL_VERSION:
      raise _Failure("internal", "bad request header from the host")
    sys.stdout = sys.stderr = printed
    try:
      post, text = _run(request, [l for l in lines[1:] if l])
    finally:
      sys.stdout, sys.stderr = _STDOUT, _STDERR
    if "\r" in text:
      raise _Failure("parse", "post output contains a carriage return")
    for w in post.warnings() + printed.lines():
      _emit({"t": "warning", "message": w})
    _STDOUT.write(text)
    _STDOUT.flush()
    _emit({"t": "done"})
  except _Failure as f:
    _emit({"t": "error", "code": f.code, "message": f.message})
  except MemoryError:
    _emit({"t": "error", "code": "cancelled", "message": "post stopped: memory limit reached"})
  except RecursionError as e:
    _emit({"t": "error", "code": "parse", "message": f"post recursion too deep: {e}"})
  except BaseException as e:  # noqa: BLE001
    _emit({"t": "error", "code": "internal",
           "message": f"post runtime failure: {type(e).__name__}: {e}"})
  _STDERR.flush()


if __name__ == "__main__":
  main()
