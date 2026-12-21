// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// The one place JavaScript calls the engine's C API (app/core_api/web/hsim_api.h, version 2).
// Used by worker.js in the browser and by tools/wasm/hsim_wasm_test.js under Node.js, so the test
// exercises the exact call sequence the app uses. No DOM.

// Calls hsim_run (C API version 2) with heap-allocated strings and pointer arrays (ccall would put
// string arguments on the small wasm stack). `subprograms` is [{name, text}].
export function callHsimRun(mod, machine, job, program, subprograms) {
  const owned = [];
  const str = (s) => {
    const p = mod.stringToNewUTF8(s);
    owned.push(p);
    return p;
  };
  try {
    const m = str(machine);
    const j = str(job);
    const p = str(program);
    const n = subprograms.length;
    let names = 0;
    let texts = 0;
    if (n > 0) {
      names = mod._malloc(4 * n);
      owned.push(names);
      texts = mod._malloc(4 * n);
      owned.push(texts);
      subprograms.forEach((s, k) => {
        mod.setValue(names + 4 * k, str(s.name), "i32");
        mod.setValue(texts + 4 * k, str(s.text), "i32");
      });
    }
    return mod.UTF8ToString(mod._hsim_run(m, j, p, n, names, texts));
  } finally {
    mod._hsim_release();
    for (const p of owned) mod._free(p);
  }
}
