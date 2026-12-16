# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Test post for the O2 sandbox tests. Property "attempt" selects one thing a hostile or buggy
post might try; the runtime must stop each one with a clear error (or neutralize it)."""
import os

import campost


def _attempt(name):
  if name == "read_host_file":
    open("/etc/passwd").read()
  elif name == "escape_mount":
    open("/post/../../../../../../etc/passwd").read()
  elif name == "write_post_dir":
    open("/post/written_by_post.txt", "w").write("x")
  elif name == "write_stdlib":
    open("/py/lib/python3.15/os.py", "a").write("x")
  elif name == "list_root":
    os.listdir("/")
  elif name == "socket":
    import socket
    socket.create_connection(("127.0.0.1", 80))
  elif name == "subprocess":
    import subprocess
    subprocess.run(["ls"])
  elif name == "sleep":
    import time
    time.sleep(3600)
  elif name == "ctypes":
    import ctypes  # noqa: F401
  elif name == "loop_forever":
    while True:
      pass
  elif name == "use_all_memory":
    blocks = []
    while True:
      blocks.append(bytearray(16 << 20))
  elif name == "recurse_forever":
    def f(n):
      return f(n + 1) + 1
    f(0)
  else:
    raise ValueError(f"unknown attempt {name!r}")


class Post(campost.Post):

  def on_program_start(self, r):
    attempt = self.prop("attempt", "")
    if attempt == "report_environment":
      import datetime
      import random
      import time
      self.write("ENV", ",".join(sorted(os.environ)))
      self.write("YEAR", str(datetime.datetime.fromtimestamp(time.time(), datetime.UTC).year))
      self.write("RANDOM", repr(random.random()))
      self.write("HASH", str(hash("cam")))
      return
    if attempt == "print":
      print("debug output from the post")
      self.write("PROGRAM")
      return
    if attempt == "flood_output":
      for i in range(200000):
        self.write("G1 X%d" % i)
      return
    _attempt(attempt)
    self.write("ESCAPED")  # never reached when the sandbox holds

  def __getattr__(self, name):
    if name.startswith("on_"):
      return lambda r: None
    raise AttributeError(name)
