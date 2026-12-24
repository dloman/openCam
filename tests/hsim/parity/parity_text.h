// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Text helpers of the hsim parity baseline (RFC 0011 step 1, card C1; parity_dump.h): the
// canonical line builder, message tagging and masking, a diff-friendly JSON layout, and a
// first-difference report.
//
// Message text. Every string that is text for people (an issue message, an interpreter error,
// warning or note, an assumption, a summary) is written as a *message token* msg"..." instead of
// "...". maskMessages() replaces the content of every message token with "*", so two dumps that
// differ only in message wording compare equal after masking. That is the one exception RFC 0011
// decision 5 allows (step C8 may reword messages; verdicts, kinds, lines and positions stay).
// Everything else (kinds, codes, lines, numbers, counts, order) is outside message tokens and is
// compared byte for byte in both modes.
//
// Contract: pure functions, deterministic, no locale.
#pragma once

#include <cstdint>
#include <set>
#include <string>
#include <string_view>

namespace cam::hsim::parity {

// Builds one canonical line: tokens separated by single spaces. Doubles as %a (exact bits; "nan",
// "inf", "-inf" spelled out), strings quoted with \" \\ \n escapes.
class Line {
 public:
  explicit Line(std::string_view head) : s_(head) {}
  Line& k(std::string_view key);           // bare token
  Line& d(double v);
  Line& i(long long v);
  Line& b(bool v) { return i(v ? 1 : 0); }
  Line& t(std::string_view text);          // "text"
  Line& m(std::string_view message);       // msg"message" (masked in ignore-messages mode)
  std::string str() const { return s_ + "\n"; }

 private:
  std::string s_;
};

std::string quoted(std::string_view text);
std::string messageToken(std::string_view message);

// Replaces the content of every msg"..." token with "*" (msg"*"). Text outside tokens unchanged.
std::string maskMessages(std::string_view text);

// Tags the message strings of a sim::machine::dumpResult text (result_dump.h) as message tokens:
// the last string of an `issue` line (its message), the string of `assume` and `warning` lines,
// and the text of `event` lines of kind `noteKind` (EventKind::kNote: what the interpreter
// accepted without modelling). Every other byte is unchanged.
std::string tagMachineDump(std::string_view dump, int noteKind);

// Lays out compact JSON (as hsim_api writes it) one object member per line, indented by two
// spaces per level; arrays of scalars stay on one line, arrays holding objects or arrays put each
// element on its own line. Scalar text is copied unchanged (numbers are not re-formatted). String
// values of a member named in `messageKeys` (and the strings of an array under such a member) are
// written as message tokens. Invalid JSON gives "invalid JSON at byte N" followed by the raw text.
std::string layoutJson(std::string_view json, const std::set<std::string, std::less<>>& messageKeys);

// FNV-1a 64-bit hash, as 16 lowercase hex digits (change detection for binary data; not secure).
std::string fnv1a64(std::string_view bytes);

// "" when equal; otherwise a report of the first `maxDiffs` differing lines (line numbers in
// both texts, expected and actual line) and the line counts.
std::string firstDifferences(std::string_view expected, std::string_view actual, int maxDiffs = 5);

}  // namespace cam::hsim::parity
