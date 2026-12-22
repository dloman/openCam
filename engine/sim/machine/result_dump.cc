// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/machine/result_dump.h"

#include <cmath>
#include <cstdio>

namespace cam::sim::machine {
namespace {

class Out {
 public:
  Out& d(double v) {
    char buf[64];
    if (std::isnan(v)) std::snprintf(buf, sizeof buf, " nan");
    else std::snprintf(buf, sizeof buf, " %a", v);
    s_ += buf;
    return *this;
  }
  Out& v(Vec3 p) { return d(p.x).d(p.y).d(p.z); }
  Out& i(long long n) {
    s_ += ' ' + std::to_string(n);
    return *this;
  }
  Out& t(const std::string& text) {
    s_ += " \"";
    for (char c : text) {
      if (c == '"' || c == '\\') s_ += '\\';
      if (c == '\n') {
        s_ += "\\n";
        continue;
      }
      s_ += c;
    }
    s_ += '"';
    return *this;
  }
  Out& k(const char* key) {
    s_ += key;
    return *this;
  }
  Out& nl() {
    s_ += '\n';
    return *this;
  }
  std::string take() { return std::move(s_); }

 private:
  std::string s_;
};

}  // namespace

std::string dumpResult(const MachineSimResult& r) {
  Out o;
  o.k("status").t(runStatusName(r.status)).k(" interpreted").i(static_cast<long long>(r.interpretedMotions))
      .k(" simulated").i(static_cast<long long>(r.simulatedMotions)).k(" toolChangeMoves")
      .i(static_cast<long long>(r.toolChangeMoves)).nl();
  for (const auto& is : r.issues) {
    o.k("issue").t(issueKindName(is.kind)).t(severityName(is.severity)).t(is.program).i(is.line).i(is.motionIndex);
    o.k(" bodies");
    for (const auto& b : is.bodies) o.t(b);
    o.k(" roles");
    for (auto role : is.roles) o.t(bodyRoleName(role));
    o.k(" distance").d(is.distance).k(" axes");
    for (const auto& a : is.axes) o.t(a.address).d(a.value);
    o.k(" axis").t(is.axis).d(is.value).d(is.limit).k(" tool").i(is.tool).k(" wcs").t(is.workOffset).v(is.workOffsetValue)
        .k(" shift").v(is.localShift).k(" contact").i(is.hasContactPoint ? 1 : 0).v(is.contactMachine).v(is.contactWork)
        .v(is.movingPointMachine).v(is.movingPointWork).k(" H").i(is.lengthOffset).d(is.lengthOffsetValue)
        .k(" snapshot").t(is.stockSnapshot).k(" message").t(is.message).nl();
  }
  for (const auto& a : r.assumptions) o.k("assume").t(a).nl();
  for (const auto& s : r.stockSnapshots)
    o.k("snapshot").i(s.index).i(s.throughMotion).t(s.reason).d(s.volume).nl();
  for (const auto& p : r.sweptPaths) {
    o.k("path").i(p.motionIndex).t(pathKindName(p.kind)).t(p.program).i(p.line).i(p.tool).i(p.fromUnknown ? 1 : 0)
        .k(" joints");
    for (const auto& q : p.joints) o.v(q);
    for (const auto& alt : p.alternates) {
      o.k(" alt");
      for (const auto& q : alt) o.v(q);
    }
    o.nl();
  }
  for (const auto& w : r.interpreterWarnings) o.k("warning").t(w).nl();
  for (const auto& e : r.events)
    o.k("event").i(static_cast<int>(e.kind)).t(e.program).i(e.line).i(static_cast<long long>(e.motionIndex))
        .i(e.tool).d(e.dwellP).d(e.dwellSeconds).t(e.text).nl();
  for (const auto& c : r.offsetChanges)
    o.k("offset").i(static_cast<int>(c.kind)).t(c.program).i(c.line).t(c.target).i(c.incremental ? 1 : 0).v(c.xyz)
        .d(c.value).i(static_cast<long long>(c.motionIndex)).nl();
  return o.take();
}

}  // namespace cam::sim::machine
