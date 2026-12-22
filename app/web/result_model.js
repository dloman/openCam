// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Decodes an hsim result (C API version 3, app/core_api/web/hsim_api.h): the JSON header plus the
// binary blob of named typed arrays it describes. Pure functions, no DOM: runs in the browser
// worker, the UI, and under Node.js tests.
//
// Fail closed: a blob that does not match its table (bad type, misaligned or out-of-range array,
// overlapping arrays, wrong size) throws; the caller shows the run as "cannot verify".

export const kApiVersion = 3;

const kTypes = {
  u8: Uint8Array,
  i32: Int32Array,
  u32: Uint32Array,
  f32: Float32Array,
  f64: Float64Array,
};

// Returns {header, arrays: Map<name, TypedArray>}. Arrays are views into `data` (no copy).
export function decodeResult(header, data) {
  if (!header || typeof header !== "object") throw new Error("result: no header");
  const buffer = data instanceof ArrayBuffer ? data : data && data.buffer;
  const byteOffset = data instanceof ArrayBuffer ? 0 : (data && data.byteOffset) || 0;
  const byteLength = data instanceof ArrayBuffer ? data.byteLength : (data && data.byteLength) || 0;
  const table = header.binary || { byteLength: 0, arrays: [] };
  if (table.byteLength !== byteLength) {
    throw new Error(`result: blob is ${byteLength} bytes, header says ${table.byteLength}`);
  }
  const arrays = new Map();
  let end = 0;
  for (const a of table.arrays || []) {
    const T = kTypes[a.type];
    if (!T) throw new Error(`result: array ${a.name}: unknown type ${a.type}`);
    if (!Number.isInteger(a.offset) || !Number.isInteger(a.length) || a.offset < end || a.length < 0) {
      throw new Error(`result: array ${a.name}: bad offset or length`);
    }
    if (a.offset % 8 !== 0) throw new Error(`result: array ${a.name}: misaligned`);
    const bytes = a.length * T.BYTES_PER_ELEMENT;
    if (a.offset + bytes > byteLength) throw new Error(`result: array ${a.name}: past the end of the blob`);
    if (arrays.has(a.name)) throw new Error(`result: array ${a.name}: twice`);
    if ((byteOffset + a.offset) % T.BYTES_PER_ELEMENT !== 0) {
      // A Uint8Array view at an odd offset of its buffer: copy so the typed view is aligned.
      arrays.set(a.name, new T(buffer.slice(byteOffset + a.offset, byteOffset + a.offset + bytes)));
    } else {
      arrays.set(a.name, new T(buffer, byteOffset + a.offset, a.length));
    }
    end = a.offset + bytes;
  }
  return { header, arrays };
}

// Typed array `name`, or an empty array of `Type` if the result has none.
export function arrayOf(result, name, Type = Float32Array) {
  const a = result && result.arrays && result.arrays.get(name);
  return a || new Type(0);
}

// Mesh named in the header ("body/0", "tool/1/flutes", "stock/2"): {positions, indices}, or
// null if the result does not carry it or its indices point past its vertices.
export function meshOf(result, name) {
  const positions = result.arrays.get(name + "/positions");
  const indices = result.arrays.get(name + "/indices");
  if (!positions || !indices || positions.length % 3 !== 0 || indices.length % 3 !== 0) return null;
  const vertexCount = positions.length / 3;
  for (let i = 0; i < indices.length; ++i) if (indices[i] >= vertexCount) return null;
  return { positions, indices };
}

// Motion count of the result (0 when the interpreter did not run).
export function motionCount(result) {
  return arrayOf(result, "motion/line", Int32Array).length;
}

// A run result the UI can show when anything failed before a valid result existed.
export function failureResult(message) {
  return decodeResult(
    {
      apiVersion: kApiVersion,
      status: "cannot verify",
      summary: message,
      programs: [""],
      motionCount: 0,
      issues: [{ stage: "input", kind: "engine", severity: "cannot_verify", program: "", line: 0, message }],
      assumptions: [],
      binary: { byteLength: 0, arrays: [] },
    },
    new ArrayBuffer(0),
  );
}

// Checks the parts of a header the UI relies on. Returns an error message, or "" when usable.
export function headerProblem(header) {
  const statuses = new Set(["verified", "issues found", "cannot verify"]);
  if (!header || typeof header !== "object") return "unreadable engine result";
  if (header.apiVersion !== kApiVersion) return `engine API version ${header.apiVersion}, app expects ${kApiVersion}`;
  if (!statuses.has(header.status)) return "unreadable engine result (status)";
  if (!Array.isArray(header.issues)) return "unreadable engine result (issues)";
  return "";
}
