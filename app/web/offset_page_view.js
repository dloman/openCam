// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Offset pages dialog: the DOM side of offset_page.js. Draws the loaded job's offsets as the Haas
// TOOL OFFSET page (tool rows 1..tool_capacity: H geometry, H wear, D geometry, D wear, with the
// tool length each H implies and the row checks) and the WORK ZERO OFFSET page (G52, G54..G59),
// for typing them in from photos of the control. Enter moves down a column, as on the control.
// A block pasted into a cell (or into the paste box) fills several rows. The edited job is read by
// the engine (hsim_validate_setup, in a worker) before it is downloaded or used. Nothing leaves
// the browser.
//
// All rules (blank is not zero, placeholders, units, output order) live in offset_page.js, which
// the Node.js tests exercise; this file only draws and wires.

import {
  buildJob,
  cellOrder,
  cellProblem,
  createOffsetPage,
  kToolColumns,
  offsetChecks,
  pasteAt,
  pasteRows,
  setCell,
} from "./offset_page.js";
import { readerError } from "./setup_editor.js";

function el(tag, attrs = {}, ...children) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === "class") e.className = v;
    else if (k.startsWith("on")) e.addEventListener(k.slice(2), v);
    else e.setAttribute(k, v);
  }
  for (const c of children) if (c !== null && c !== undefined && c !== false) e.append(c instanceof Node ? c : String(c));
  return e;
}

// `getFiles()` -> {machine: {name, text} | null, job: {name, text} | null}
// `validate(machineText, jobText)` -> Promise of hsim_validate_setup's JSON
// `onUse({machine, job})`: the edited files ({name, text}), already read by the engine
export function createOffsetPageView({ dialog, getFiles, validate, onUse }) {
  const $ = (sel) => dialog.querySelector(sel);
  let page = null;
  let source = null;   // job and machine texts the page was made from

  function status(text, cls = "") {
    const s = $("#offsets-status");
    s.className = "editor-status " + cls;
    s.replaceChildren(...(Array.isArray(text) ? text : [text]));
  }

  function input(cell, label) {
    const inp = el("input", {
      type: "text",
      class: "ofs-cell",
      "data-cell": cell.id,
      value: cell.text,
      placeholder: cell.hint,
      spellcheck: "false",
      autocomplete: "off",
      inputmode: "decimal",
      "aria-label": label,
      title: cell.hint ? `placeholder: the file's guess is ${cell.hint}; type the value the control shows` : label,
    });
    inp.addEventListener("input", () => {
      setCell(page, cell.id, inp.value);
      refreshCell(inp);
      refreshChecks();
    });
    inp.addEventListener("keydown", (e) => {
      if (e.key !== "Enter") return;
      e.preventDefault();
      moveDown(cell.id, e.shiftKey ? -1 : 1);
    });
    inp.addEventListener("paste", (e) => {
      const text = e.clipboardData ? e.clipboardData.getData("text") : "";
      const r = pasteAt(page, cell.id, text);
      if (!r.handled) return;
      e.preventDefault();
      afterPaste(r);
    });
    return inp;
  }

  // Next cell in the same column (tool table) or the same axis (work offsets).
  function moveDown(cellId, dir) {
    const ids = cellOrder(page);
    const k = ids.indexOf(cellId);
    const isTool = (id) => id.startsWith("length_offsets") || id.startsWith("diameter_offsets");
    const stride = isTool(cellId) ? kToolColumns.length : 3;
    const next = ids[k + dir * stride];
    const target = next && isTool(next) === isTool(cellId) && dialog.querySelector(`[data-cell="${CSS.escape(next)}"]`);
    if (target) {
      target.focus();
      target.select();
    }
  }

  function refreshCell(inp) {
    const cell = inp.dataset.cell;
    const problem = cellProblem(page, cell);
    inp.classList.toggle("bad", !!problem);
    inp.classList.toggle("edited", inp.value !== initialOf(cell));
    inp.title = problem || inp.getAttribute("aria-label");
  }

  function initialOf(cellId) {
    for (const g of page.groups.values()) for (const c of g.cells) if (c.id === cellId) return c.initialText;
    return "";
  }

  function refreshAll() {
    for (const inp of dialog.querySelectorAll(".ofs-cell")) {
      inp.value = page.groups.size ? textOf(inp.dataset.cell) : "";
      refreshCell(inp);
    }
    refreshChecks();
  }

  function textOf(cellId) {
    for (const g of page.groups.values()) for (const c of g.cells) if (c.id === cellId) return c.text;
    return "";
  }

  function refreshChecks() {
    const ch = offsetChecks(page);
    const digits = page.digits;
    for (const r of page.rows) {
      const info = ch.rows[r.num];
      const lCell = dialog.querySelector(`[data-length="${r.num}"]`);
      const nCell = dialog.querySelector(`[data-notes="${r.num}"]`);
      if (!lCell || !nCell) continue;
      lCell.textContent = info.length === null ? "" : (info.guess ? "~" : "") + info.length.toFixed(digits);
      nCell.replaceChildren(...info.messages.map((m) => el("div", { class: "ofs-msg " + m.level }, m.text)));
    }
    $("#offsets-notes").replaceChildren(...ch.notes.map((n) => el("div", { class: "ofs-msg warn" }, n)));
  }

  function toolTable() {
    const ch = offsetChecks(page);
    const dName = page.dMeasure === "radius" ? "RADIUS" : "DIA";
    const head = el("tr", {},
      el("th", {}, "TOOL"),
      el("th", {}, "LENGTH", el("br"), "GEOMETRY"),
      el("th", {}, "LENGTH", el("br"), "WEAR"),
      el("th", {}, dName, el("br"), "GEOMETRY"),
      el("th", {}, dName, el("br"), "WEAR"),
      el("th", { title: ch.reference ? ch.reference.label : "" }, "L", el("br"), "(GAUGE)"),
      el("th", { class: "ofs-notes-head" }, "checks"));
    const body = page.rows.map((r) => el("tr", { "data-row": r.num, class: r.num > page.capacity ? "ofs-extra" : "" },
      el("td", { class: "ofs-num" }, String(r.num)),
      ...kToolColumns.map((c) => {
        const g = r.groups[c.part];
        const cell = g.cells[c.comp === "geometry" ? 0 : 1];
        return el("td", {}, input(cell, `${c.part === "length_offsets" ? "H" : "D"}${r.num} ${c.comp}`));
      }),
      el("td", { class: "ofs-len", "data-length": r.num }),
      el("td", { class: "ofs-notes", "data-notes": r.num })));
    return el("table", { class: "ofs-table" }, el("thead", {}, head), el("tbody", {}, ...body));
  }

  function workTable() {
    const row = (code, g) => el("tr", {},
      el("td", { class: "ofs-num" }, code),
      ...g.cells.map((c, k) => el("td", {}, input(c, `${code} ${"XYZ"[k]}`))));
    return el("table", { class: "ofs-table" },
      el("thead", {}, el("tr", {}, el("th", {}, "G CODE"), el("th", {}, "X AXIS"), el("th", {}, "Y AXIS"), el("th", {}, "Z AXIS"))),
      el("tbody", {}, row("G52", page.g52), ...page.work.map((w) => row(w.code, w.group))));
  }

  function render() {
    const files = getFiles();
    const jobText = files.job ? files.job.text : null;
    const machineText = files.machine ? files.machine.text : null;
    if (!page || !source || source.job !== jobText || source.machine !== machineText) {
      page = jobText !== null ? createOffsetPage(jobText, machineText) : null;
      source = { job: jobText, machine: machineText };
    }
    const body = $("#offsets-body");
    const has = page && !page.error;
    for (const id of ["#offsets-check", "#offsets-download", "#offsets-use", "#offsets-paste-apply"]) $(id).disabled = !has;
    if (!page) {
      body.replaceChildren(el("p", { class: "muted" }, "Open a job file (or an example) first."));
      status("");
      return;
    }
    if (page.error) {
      body.replaceChildren(el("p", { class: "editor-error" }, page.error));
      status("");
      return;
    }
    const u = page.units === "inch" ? "inch, up to 4 decimals" : "mm, up to 3 decimals";
    body.replaceChildren(
      el("p", { class: "muted" },
        `Job file ${files.job.name}: type every value as the control shows it (${u}); the file stays in ${page.units}. ` +
        "Enter moves down. A blank cell is not zero: fill every row that has values on the control (0 where it shows 0), " +
        "and leave empty rows blank. Grey hints are the file's placeholder guesses: a row typed in removes its placeholder.",
        page.machineNote ? " " + page.machineNote : "",
        page.otherWork.length ? ` Also in the file and kept as they are: ${page.otherWork.join(", ")}.` : ""),
      el("div", { id: "offsets-notes" }),
      el("div", { class: "ofs-pages" },
        el("section", { class: "ofs-page" }, el("h3", {}, "TOOL OFFSET"), toolTable()),
        el("section", { class: "ofs-page" }, el("h3", {}, "WORK ZERO OFFSET"), workTable())));
    refreshAll();
    status("Type the TOOL OFFSET and WORK ZERO OFFSET pages, then Check, Download or Use.");
  }

  function afterPaste(r) {
    refreshAll();
    if (r.errors.length) status([el("strong", {}, "Paste: "), r.errors.map((e) => e.message).join("; ")], "bad-status");
    else status(`Pasted ${r.rows.length} row(s): ${r.rows.join(", ")}.`, "ok-status");
  }

  function highlight(cellId) {
    for (const x of dialog.querySelectorAll(".ofs-cell.focus-bad")) x.classList.remove("focus-bad");
    const target = cellId && dialog.querySelector(`[data-cell="${CSS.escape(cellId)}"]`);
    if (target) {
      target.classList.add("focus-bad");
      target.scrollIntoView({ block: "center" });
      target.focus();
    }
  }

  function build() {
    const r = buildJob(page);
    if (r.errors.length) {
      const e = r.errors[0];
      status([el("strong", {}, "Job file not written: "), e.message, r.errors.length > 1 ? ` (and ${r.errors.length - 1} more)` : ""], "bad-status");
      highlight(e.cell);
      return null;
    }
    return r;
  }

  async function check(built) {
    const files = getFiles();
    let v;
    try {
      v = await validate(files.machine ? files.machine.text : "", built.text);
    } catch (err) {
      status(`The engine could not check the file: ${err.message || err}`, "bad-status");
      return false;
    }
    if (!v.job || !v.job.ok) {
      const e = readerError(v.job ? v.job.error : "no answer");
      status([el("strong", {}, "The engine refuses the edited job file: "), e.path ? el("code", {}, e.path) : "", e.path ? ": " : "", e.message], "bad-status");
      // A reader path such as "length_offsets.2.wear" or "work_offsets.G54" points at a cell.
      const ids = cellOrder(page);
      highlight(ids.find((id) => id === e.path || id.startsWith(e.path + ".") || id.startsWith(e.path + "[")));
      return false;
    }
    return true;
  }

  function summary(r) {
    return `${r.filled.length} row(s) typed, ${r.removed.length} placeholder(s) removed` + (r.removed.length ? ` (${r.removed.join(", ")})` : "");
  }

  async function download() {
    const built = build();
    if (!built || !(await check(built))) return;
    const name = getFiles().job.name.replace(/ \(example\)$/, "");
    const url = URL.createObjectURL(new Blob([built.text], { type: "application/json" }));
    const a = el("a", { href: url, download: name });
    document.body.append(a);
    a.click();
    a.remove();
    setTimeout(() => URL.revokeObjectURL(url), 10000);
    status(`Downloaded ${name}: the engine reads it; ${summary(built)}.`, "ok-status");
  }

  async function use() {
    const built = build();
    if (!built || !(await check(built))) return;
    const files = getFiles();
    if (!files.machine) {
      status("Open a machine file to run the simulator; the job file can still be downloaded.", "bad-status");
      return;
    }
    onUse({ machine: files.machine, job: { name: files.job.name, text: built.text } });
    page = null;
    render();
    status(`Using the edited job file (not saved: download it to keep it); ${summary(built)}.`, "ok-status");
  }

  $("#offsets-check").addEventListener("click", async () => {
    const built = build();
    if (built && (await check(built))) status(`The job file reads; ${summary(built)}.`, "ok-status");
  });
  $("#offsets-download").addEventListener("click", download);
  $("#offsets-use").addEventListener("click", use);
  $("#offsets-paste-apply").addEventListener("click", () => {
    const box = $("#offsets-paste");
    afterPaste(pasteRows(page, box.value));
  });

  return {
    open() {
      render();
      dialog.showModal();
    },
    page: () => page,
  };
}
