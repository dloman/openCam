// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/verify/posted_program_check.h"

#include <cmath>

namespace cam::sim {
namespace {
bool known(Vec3 v) { return !std::isnan(v.x) && !std::isnan(v.y) && !std::isnan(v.z); }
}  // namespace

Result<ProgramCheck> checkPostedProgram(std::string_view program, StockModel& stock, SnapshotId initial,
                                        const ToolLookup& tools, const InterpOptions& options) {
  auto interp = interpret(program, options);
  if (!interp.ok()) return interp.error();
  ProgramCheck out;
  SnapshotId current = initial;
  int lastUnknownToolLine = -1;
  // One motion at a time keeps issue-to-line mapping exact; StockModel snapshots are cheap enough
  // for verification runs. (Batching per tool is an optimization for later.)
  for (const Motion& m : interp.value().motions) {
    if (m.kind == MotionKind::kHome) continue;  // returns go to machine home, away from stock
    if (!known(m.from) || !known(m.to)) {
      // Moves from or to an unestablished position (typically the first XY rapid before Z is set
      // above the part). Reported only if they are feed moves.
      if (m.kind != MotionKind::kRapid)
        out.issues.push_back({ProgramIssue::Kind::kUnsimulated, m.line, "feed move with unknown position"});
      continue;
    }
    auto tool = tools(m.tool);
    if (!tool) {
      if (m.line != lastUnknownToolLine)
        out.issues.push_back({ProgramIssue::Kind::kUnknownTool, m.line, "no tool data for T" + std::to_string(m.tool)});
      lastUnknownToolLine = m.line;
      continue;
    }
    Toolpath tp;
    tp.start = m.from;
    const MoveType type = m.kind == MotionKind::kRapid ? MoveType::kRapid : MoveType::kCutting;
    if (m.kind == MotionKind::kArc)
      tp.moves.push_back(ArcMove{m.to, m.center, m.plane, m.ccw, 0, m.feed, type});
    else
      tp.moves.push_back(LinearMove{m.to, m.feed, type});
    auto r = stock.remove(current, tp, *tool);
    if (!r.ok()) return makeError(r.error().code, "line " + std::to_string(m.line) + ": " + r.error().message);
    for (const auto& i : r.value().issues) {
      if (i.kind == StockIssue::Kind::kRapidIntoStock)
        out.issues.push_back({ProgramIssue::Kind::kRapidIntoStock, m.line, "rapid move into stock"});
      else
        out.issues.push_back({ProgramIssue::Kind::kHolderCollision, m.line, "holder or shank contacts stock"});
    }
    current = r.value().snapshot;
    ++out.simulatedMotions;
  }
  out.finalStock = current;
  return out;
}

}  // namespace cam::sim
