// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// NC program text view: line numbers, current-line highlight, issue marks, annotations (offset
// changes, G53 moves: what the engine read on that line), click to jump.
// Virtualised (only visible rows are in the DOM) so million-line programs stay responsive.

const kRowHeight = 18; // px, must match .pv-row in style.css

export function createProgramView(container, { onLineClick }) {
  container.classList.add("pv");
  const spacer = document.createElement("div");
  spacer.className = "pv-spacer";
  const rows = document.createElement("div");
  rows.className = "pv-rows";
  spacer.appendChild(rows);
  container.appendChild(spacer);

  let lines = [];
  let current = 0;
  let marks = new Map(); // line -> severity
  let notes = new Map(); // line -> annotation text

  function render() {
    const first = Math.max(0, Math.floor(container.scrollTop / kRowHeight) - 5);
    const count = Math.ceil(container.clientHeight / kRowHeight) + 10;
    const last = Math.min(lines.length, first + count);
    rows.style.transform = `translateY(${first * kRowHeight}px)`;
    const frag = document.createDocumentFragment();
    const width = String(lines.length).length;
    for (let i = first; i < last; ++i) {
      const n = i + 1;
      const row = document.createElement("div");
      row.className = "pv-row";
      if (n === current) row.classList.add("pv-current");
      const sev = marks.get(n);
      if (sev) row.classList.add("pv-" + sev);
      row.dataset.line = String(n);
      const num = document.createElement("span");
      num.className = "pv-num";
      num.textContent = String(n).padStart(width, " ");
      const text = document.createElement("span");
      text.className = "pv-text";
      text.textContent = lines[i];
      row.append(num, text);
      const note = notes.get(n);
      if (note) {
        const tag = document.createElement("span");
        tag.className = "pv-note";
        tag.textContent = note;
        row.append(tag);
      }
      frag.appendChild(row);
    }
    rows.replaceChildren(frag);
  }

  container.addEventListener("scroll", () => requestAnimationFrame(render));
  new ResizeObserver(render).observe(container);
  rows.addEventListener("click", (e) => {
    const row = e.target.closest(".pv-row");
    if (row) onLineClick(Number(row.dataset.line));
  });

  return {
    setText(text) {
      lines = text.split(/\r?\n/);
      if (lines.length && lines[lines.length - 1] === "") lines.pop();
      spacer.style.height = `${lines.length * kRowHeight}px`;
      current = 0;
      container.scrollTop = 0;
      render();
    },
    setMarks(issues) {
      marks = new Map();
      // info: interpreter notes; an unknown severity is marked as cannot verify (fail closed).
      const rank = { error: 3, cannot_verify: 2, warning: 1, info: 0 };
      for (const i of issues) {
        if (!(i.line > 0)) continue;
        const sev = i.severity in rank ? i.severity : "cannot_verify";
        const prev = marks.get(i.line);
        if (!prev || rank[sev] > rank[prev]) marks.set(i.line, sev);
      }
      render();
    },
    // Annotations: Map line -> short text shown after the line (offset changes, G53 targets).
    setAnnotations(map) {
      notes = map instanceof Map ? map : new Map();
      render();
    },
    // Highlights `line`; scrolls it into view if `reveal` or if it is off screen while playing.
    setCurrent(line, reveal = true) {
      if (line === current) return;
      current = line;
      if (reveal && line > 0) {
        const top = (line - 1) * kRowHeight;
        if (top < container.scrollTop || top > container.scrollTop + container.clientHeight - 2 * kRowHeight)
          container.scrollTop = Math.max(0, top - container.clientHeight / 3);
      }
      render();
    },
  };
}
