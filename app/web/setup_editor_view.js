// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Setup editor dialog (task A4): the DOM side of setup_editor.js. Shows every placeholder of the
// loaded machine and job files as a form grouped by control screen, with each placeholder's note
// as help text and a "confirmed from the control" box; checks the edited files with the engine's
// own readers (hsim_validate_setup, in a worker) and downloads them; prints the "data to collect
// at the machine" checklist. Nothing leaves the browser: files are written with Blob URLs and
// never sent anywhere.
//
// All rules (what removes a placeholder, units, untouched values) live in setup_editor.js, which
// the Node.js tests exercise; this file only draws and wires.

import {
  buildFile,
  checklist,
  createEditor,
  fileVersion,
  findLeaf,
  groupsOf,
  isEdited,
  locatePath,
  readerError,
  setConfirmed,
  setLeafText,
} from "./setup_editor.js";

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
// `convert(text)` -> Promise of hsim_convert_setup's JSON: a version 3 file is downloaded as
//   version 4, converted by the engine (which proves it means the same) and said so in the form
//   and the status line. "Use in simulator" runs the edited file in its own version.
// `onUse({machine, job})`: the edited files ({name, text}), already read by the engine
export function createSetupEditorView({ dialog, getFiles, validate, convert, onUse }) {
  const $ = (sel) => dialog.querySelector(sel);
  let editors = { machine: null, job: null };
  let sources = { machine: null, job: null };   // texts the editors were made from

  function ensureEditors() {
    const files = getFiles();
    const jobUnits = files.job ? createEditor(files.job.text, "job").fileUnits : undefined;
    const changed = (files.machine && files.machine.text) !== sources.machine || (files.job && files.job.text) !== sources.job;
    if (!changed) return;
    sources = { machine: files.machine ? files.machine.text : null, job: files.job ? files.job.text : null };
    editors = {
      job: files.job ? createEditor(files.job.text, "job") : null,
      // Machine values are typed in the job's units (inch for the shop), else the control's.
      machine: files.machine ? createEditor(files.machine.text, "machine", { entryUnits: jobUnits }) : null,
    };
  }

  function status(text, cls = "") {
    const s = $("#editor-status");
    s.className = "editor-status " + cls;
    s.replaceChildren(...(Array.isArray(text) ? text : [text]));
  }

  function leafInput(kind, leaf) {
    const id = `ed-${kind}-${leaf.id}`;
    let input;
    if (leaf.kind === "fixed") {
      input = el("span", { class: "fixed", title: "structure of the file: not edited here" }, leaf.text);
    } else if (leaf.kind === "enum" || leaf.kind === "bool") {
      input = el("select", { id }, ...leaf.options.map((o) => el("option", { value: o }, o)));
      input.value = leaf.text;
      input.addEventListener("change", () => edited(kind, leaf, input.value));
    } else {
      input = el("input", {
        id,
        type: "text",
        value: leaf.text,
        spellcheck: "false",
        autocomplete: "off",
        inputmode: leaf.kind === "text" || leaf.kind === "stringList" ? "text" : "decimal",
        placeholder: leaf.kind === "g52" ? "read off the control" : "",
        class: leaf.kind === "text" || leaf.kind === "stringList" ? "wide" : "num",
      });
      input.addEventListener("input", () => edited(kind, leaf, input.value));
    }
    const row = el("div", { class: "leaf" + (isEdited(leaf) ? " edited" : ""), "data-leaf": leaf.id },
      el("label", { for: id }, leaf.label), input, el("span", { class: "unit" }, leaf.unit || ""));
    return row;
  }

  function edited(kind, leaf, text) {
    setLeafText(editors[kind], leaf.id, text);
    const row = dialog.querySelector(`[data-file="${kind}"] [data-leaf="${CSS.escape(leaf.id)}"]`);
    if (row) row.classList.toggle("edited", isEdited(leaf));
    const entryBox = row && row.closest(".ph-entry");
    if (entryBox) updateEntryState(kind, entryBox);
  }

  function updateEntryState(kind, box) {
    const entry = editors[kind].entries.find((e) => e.id === box.dataset.entry);
    const typed = entry.leaves.some(isEdited);
    box.classList.toggle("confirmed", entry.confirmed);
    box.querySelector(".ph-state").textContent = entry.confirmed
      ? "confirmed: leaves the placeholder list when the file is written"
      : typed ? "typed, not confirmed: stays a placeholder (cannot verify)" : "placeholder";
  }

  function entryBox(kind, entry) {
    const cb = el("input", { type: "checkbox" });
    cb.checked = entry.confirmed;
    const box = el("div", { class: "ph-entry", "data-entry": entry.id },
      el("div", { class: "ph-title" }, el("code", {}, entry.title)),
      entry.note ? el("div", { class: "ph-note" }, entry.note) : null,
      entry.missing ? el("div", { class: "ph-missing" }, "This placeholder names a key the file does not have; the engine refuses the file.") : null,
      el("div", { class: "leaves" }, ...entry.leaves.map((l) => leafInput(kind, l))),
      el("div", { class: "ph-confirm" },
        el("label", {}, cb, " confirmed from the control"),
        el("span", { class: "ph-state" })));
    cb.addEventListener("change", () => {
      setConfirmed(editors[kind], entry.id, cb.checked);
      updateEntryState(kind, box);
    });
    updateEntryState(kind, box);
    return box;
  }

  function fileSection(kind, ed, file) {
    const title = kind === "job" ? "Job file" : "Machine file";
    const sec = el("section", { class: "editor-file", "data-file": kind });
    if (!file) {
      sec.append(el("h3", {}, title), el("p", { class: "muted" }, `No ${kind} file loaded.`));
      return sec;
    }
    sec.append(el("h3", {}, `${title}: ${file.name}`));
    if (ed.error) {
      sec.append(el("p", { class: "editor-error" }, ed.error));
      return sec;
    }
    const units = kind === "job"
      ? `Values in ${ed.fileUnits === "inch" ? "inch (4 decimals, as the control shows)" : "mm"}; the file stays in ${ed.fileUnits}.`
      : `Lengths and feeds in ${ed.entryUnits === "inch" ? "inch and in/min (4 decimals, as the control shows); written to the file in mm" : "mm and mm/min"}. Other values in the unit shown.`;
    sec.append(el("p", { class: "muted" }, units));
    if (fileVersion(ed) === 3) {
      sec.append(el("p", { class: "editor-note" }, kind === "machine"
        ? "Version 3 machine file: Download writes it as version 4 (hsim.machine/4), converted by the engine. The version 4 file names its controller profile, haas_classic.controller.json: keep a copy of that file (controllers/ in hsim) next to the machine file."
        : "Version 3 job file: Download writes it as version 4 (hsim.job/4), converted by the engine; nothing else in the file changes."));
    }
    if (!ed.entries.length) sec.append(el("p", {}, "No placeholders: every value of this file is marked as read off the control."));
    for (const g of groupsOf(ed)) {
      sec.append(el("fieldset", {}, el("legend", {}, g.title), ...g.entries.map((e) => entryBox(kind, e))));
    }
    return sec;
  }

  function render() {
    ensureEditors();
    const files = getFiles();
    const body = $("#editor-body");
    body.replaceChildren(fileSection("job", editors.job, files.job), fileSection("machine", editors.machine, files.machine));
    $("#editor-download-job").disabled = !editors.job || !!editors.job.error;
    $("#editor-download-machine").disabled = !editors.machine || !!editors.machine.error;
    $("#editor-use").disabled = !editors.job || !editors.machine;
    status(files.job || files.machine
      ? "Fill in each value from the control, tick \"confirmed from the control\", then download the file. Unconfirmed values stay placeholders."
      : "Open a machine file and a job file (or an example) first.");
  }

  function highlight(kind, leafId, entryId) {
    for (const x of dialog.querySelectorAll(".bad")) x.classList.remove("bad");
    const sec = dialog.querySelector(`[data-file="${kind}"]`);
    if (!sec) return;
    const target = (leafId && sec.querySelector(`[data-leaf="${CSS.escape(leafId)}"]`)) ||
      (entryId && sec.querySelector(`[data-entry="${CSS.escape(entryId)}"]`));
    if (target) {
      target.classList.add("bad");
      target.scrollIntoView({ block: "center" });
      const input = target.querySelector("input, select");
      if (input) input.focus();
    }
  }

  // Builds both files; editor errors (not a number, ...) stop here. Returns
  // {machine, job} texts (the original text for a file without an editor) or null.
  function buildAll() {
    const out = {};
    for (const kind of ["job", "machine"]) {
      const ed = editors[kind];
      if (!ed) { out[kind] = null; continue; }
      const r = buildFile(ed);
      if (r.errors.length) {
        const e = r.errors[0];
        status([el("strong", {}, `${kind} file not written: `), e.message,
          r.errors.length > 1 ? ` (and ${r.errors.length - 1} more)` : ""], "bad-status");
        highlight(kind, e.leafId, e.entryId);
        return null;
      }
      out[kind] = r;
    }
    return out;
  }

  // Runs the engine's readers on the built files. Returns true when every file in `need` reads.
  async function check(built, need) {
    const files = getFiles();
    const m = built.machine ? built.machine.text : files.machine ? files.machine.text : "";
    const j = built.job ? built.job.text : files.job ? files.job.text : "";
    let v;
    try {
      v = await validate(m, j);
    } catch (err) {
      status(`The engine could not check the file: ${err.message || err}`, "bad-status");
      return false;
    }
    for (const kind of need) {
      const r = v[kind];
      if (!r || r.ok) continue;
      const e = readerError(r.error);
      const where = editors[kind] ? locatePath(editors[kind], e.path) : { entry: null, leaf: null };
      status([el("strong", {}, `The engine refuses the edited ${kind} file: `),
        e.path ? el("code", {}, e.path) : "", e.path ? ": " : "", e.message,
        where.entry || where.leaf ? "" : " (not a field of this form: fix it in the file)"], "bad-status");
      highlight(kind, where.leaf && where.leaf.id, where.entry && where.entry.id);
      return false;
    }
    return true;
  }

  function summary(r) {
    return `${r.removed.length} placeholder(s) confirmed, ${r.kept.length} left`;
  }

  async function download(kind) {
    const built = buildAll();
    if (!built || !built[kind]) return;
    if (!(await check(built, [kind]))) return;
    const name = getFiles()[kind].name.replace(/ \(example\)$/, "");
    // A version 3 file is written as version 4: the engine converts it (and refuses what has no
    // version 4 form, such as a machine file whose controller is not haas).
    let text = built[kind].text;
    let converted = false;
    if (fileVersion(editors[kind]) === 3) {
      let c;
      try {
        c = await convert(text);
      } catch (err) {
        status(`The engine could not convert the file to version 4: ${err.message || err}`, "bad-status");
        return;
      }
      if (!c.ok) {
        status([el("strong", {}, `${kind} file not written: `), `it has no version 4 form: ${c.error}`], "bad-status");
        return;
      }
      text = c.text;
      converted = c.converted;
    }
    const url = URL.createObjectURL(new Blob([text], { type: "application/json" }));
    const a = el("a", { href: url, download: name });
    document.body.append(a);
    a.click();
    a.remove();
    setTimeout(() => URL.revokeObjectURL(url), 10000);
    status(`Downloaded ${name}: the engine reads it; ${summary(built[kind])}.` +
      (converted ? ` Written as version 4 (converted from version 3 by the engine)${kind === "machine" ? "; keep haas_classic.controller.json next to it" : ""}.` : ""), "ok-status");
  }

  async function useInSimulator() {
    const built = buildAll();
    if (!built || !built.job || !built.machine) return;
    if (!(await check(built, ["machine", "job"]))) return;
    const files = getFiles();
    onUse({
      machine: { name: files.machine.name, text: built.machine.text },
      job: { name: files.job.name, text: built.job.text },
    });
    render();
    status(`Using the edited files (not saved: download them to keep them). Job: ${summary(built.job)}; machine: ${summary(built.machine)}.`, "ok-status");
  }

  // Printable page: one line per value with its note and a blank to write in.
  function printChecklist() {
    ensureEditors();
    const page = document.getElementById("checklist");
    const files = getFiles();
    const rows = checklist([editors.job, editors.machine]);
    page.replaceChildren(
      el("h1", {}, "Data to collect at the machine"),
      el("p", {}, `Job file: ${files.job ? files.job.name : "none"} · machine file: ${files.machine ? files.machine.name : "none"}. ` +
        "Write each value exactly as the control shows it (inch: 4 decimals). Tick the box once read off the control. " +
        "\"File now\" is the value in the file today (a template guess until confirmed)."),
    );
    if (!rows.length) page.append(el("p", {}, "No placeholders: nothing to collect."));
    for (const g of rows) {
      page.append(el("h2", {}, `${g.file === "job" ? "Job" : "Machine"} · ${g.groupTitle}`));
      for (const e of g.entries) {
        page.append(el("div", { class: "ck-entry" },
          el("div", { class: "ck-title" }, "☐ ", e.title),
          e.note ? el("div", { class: "ck-note" }, e.note) : null,
          el("table", {}, ...e.lines.map((l) => el("tr", {},
            el("td", { class: "ck-label" }, l.label),
            el("td", { class: "ck-blank" }, ""),
            el("td", { class: "ck-unit" }, l.unit || ""),
            el("td", { class: "ck-now" }, `file now: ${l.current || "unset"}` +
              (l.options ? ` · one of: ${l.options.join(" / ")}` : "")))))));
      }
    }
    document.body.classList.add("print-checklist");
    const done = () => {
      document.body.classList.remove("print-checklist");
      window.removeEventListener("afterprint", done);
    };
    window.addEventListener("afterprint", done);
    window.print();
  }

  $("#editor-download-job").addEventListener("click", () => download("job"));
  $("#editor-download-machine").addEventListener("click", () => download("machine"));
  $("#editor-use").addEventListener("click", useInSimulator);
  $("#editor-print").addEventListener("click", printChecklist);
  $("#editor-check").addEventListener("click", async () => {
    const built = buildAll();
    if (!built) return;
    const need = ["job", "machine"].filter((k) => built[k]);
    if (need.length && (await check(built, need))) {
      status(need.map((k) => `${k} file reads (${summary(built[k])})`).join("; ") + ".", "ok-status");
    }
  });

  return {
    open() {
      render();
      dialog.showModal();
    },
    printChecklist,
    // For tests and the console: the editors in use.
    editors: () => editors,
    findLeaf: (kind, id) => (editors[kind] ? findLeaf(editors[kind], id) : null),
  };
}
