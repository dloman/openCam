// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/controller/dialect.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "engine/sim/controller/behaviour_catalogue.h"

namespace cam::sim::controller {
namespace {

using VK = SettingValue::Kind;
using PK = ParamValue::Kind;

std::string describe(const SettingValue& v) {
  switch (v.kind) {
    case VK::kUnset: return "\"unset\"";
    case VK::kBool: return v.boolean ? "true" : "false";
    case VK::kNumber: {
      char buf[32];
      std::snprintf(buf, sizeof buf, "%g", v.number);
      return buf;
    }
    case VK::kText: return "\"" + v.text + "\"";
  }
  return "?";
}

Status checkValue(const SettingDecl& d, const SettingValue& v, const std::string& path) {
  auto bad = [&](const std::string& what) { return Status(makeError(ErrorCode::kInvalidArgument, path + ": " + what)); };
  using T = SettingDecl::Type;
  if (v.kind == VK::kUnset) {
    if (d.unsetAllowed) return Status::Ok();
    return bad("\"unset\" is not allowed (the profile requires a value)");
  }
  switch (d.type) {
    case T::kEnum: {
      std::string list;
      for (const std::string& e : d.values) list += (list.empty() ? "" : ", ") + e;
      if (v.kind != VK::kText || std::find(d.values.begin(), d.values.end(), v.text) == d.values.end())
        return bad(describe(v) + " is not one of: " + list + (d.unsetAllowed ? ", unset" : ""));
      return Status::Ok();
    }
    case T::kBool:
      return v.kind == VK::kBool ? Status::Ok() : bad("expected true or false" + std::string(d.unsetAllowed ? " or \"unset\"" : ""));
    case T::kSwitch:
      return v.kind == VK::kBool || (v.kind == VK::kText && v.text == "either") ? Status::Ok()
                                                                                 : bad("expected true, false or \"either\"");
    case T::kText:
      return v.kind == VK::kText && !v.text.empty() ? Status::Ok() : bad("expected text");
    case T::kLength:
    case T::kInteger: {
      if (v.kind != VK::kNumber || !std::isfinite(v.number)) return bad("expected a number");
      if (d.type == T::kInteger && v.number != std::floor(v.number)) return bad("expected an integer");
      if (d.min && (d.minExclusive ? !(v.number > *d.min) : v.number < *d.min))
        return bad(describe(v) + (d.minExclusive ? " must be > " : " must be >= ") + describe(SettingValue::of(*d.min)));
      if (d.max && v.number > *d.max) return bad(describe(v) + " must be <= " + describe(SettingValue::of(*d.max)));
      return Status::Ok();
    }
  }
  return bad("unexpected value");
}

ParamValue toParam(const SettingValue& v) {
  ParamValue p;
  switch (v.kind) {
    case VK::kUnset: break;
    case VK::kBool:
      p.kind = PK::kBool;
      p.boolean = v.boolean;
      break;
    case VK::kNumber:
      p.kind = PK::kNumber;
      p.number = v.number;
      break;
    case VK::kText:
      p.kind = PK::kText;
      p.text = v.text;
      break;
  }
  return p;
}

}  // namespace

const DialectCode* Dialect::find(char letter, double value) const {
  const double scaled = value * 10.0;
  const long long x10 = std::llround(scaled);
  if (std::fabs(scaled - static_cast<double>(x10)) > 1e-6 || x10 < 0 || x10 > 100000) return nullptr;
  const auto& table = letter == 'G' ? gCodes : mCodes;
  auto it = table.find(static_cast<int>(x10));
  return it == table.end() ? nullptr : &it->second;
}

std::vector<std::string> Dialect::cycleCodes() const {
  std::vector<std::string> out;
  for (const auto& [x, c] : gCodes)
    if (c.family == "cycle" && c.group == "motion") out.push_back(c.code);
  return out;
}

Result<Dialect> compile(const ControllerProfile& profile, const SettingValues& settings, std::string_view settingsPath) {
  const std::string sp(settingsPath);
  Dialect d;
  d.id = profile.id;
  d.name = profile.name;
  d.placeholder = profile.placeholder;
  // Settings: every declared one has a valid value, nothing else.
  for (const SettingDecl& decl : profile.settings) {
    const std::string path = sp + "." + decl.name;
    auto it = settings.find(decl.name);
    if (it == settings.end()) return makeError(ErrorCode::kInvalidArgument, path + ": missing (declared by controller profile '" + profile.id + "')");
    if (auto st = checkValue(decl, it->second, path); !st.ok()) return st.error();
    d.settings[decl.name] = DialectSetting{decl, it->second};
    if (decl.alarm)
      d.alarms.push_back(DialectAlarm{decl.alarm->rule, decl.name, decl.label.value_or(""), it->second,
                                      decl.alarm->number, decl.alarm->text});
  }
  for (const auto& [name, v] : settings)
    if (!d.settings.count(name))
      return makeError(ErrorCode::kInvalidArgument,
                       sp + "." + name + ": unknown key (controller profile '" + profile.id + "' does not declare it)");

  auto resolve = [&](const ParamValue& v) {
    Resolved r;
    if (v.kind != PK::kSetting) {
      r.value = v;
      return r;
    }
    const DialectSetting& s = d.settings.at(v.text);  // validated: declared
    r.value = toParam(s.value);
    r.setting = v.text;
    r.label = s.declaration.label.value_or("");
    return r;
  };

  for (const CodeEntry& c : profile.codes) {
    const BehaviourSpec* b = findBehaviour(c.behaviour);
    if (!b) return makeError(ErrorCode::kInvalidArgument, "controller: codes." + c.key + ": unknown behaviour (profile not validated)");
    for (int x = c.firstX10; x <= c.lastX10; x += 10) {
      DialectCode e;
      e.letter = c.letter;
      e.x10 = x;
      e.code = codeName(c.letter, x);
      e.key = c.key;
      e.behaviour = c.behaviour;
      e.family = std::string(behaviourFamily(c.behaviour));
      e.group = b->group;
      e.nonModal = b->nonModal;
      e.words = b->words;
      e.note = c.note;
      for (const auto& [name, v] : c.params) e.params[name] = resolve(v);
      if (c.behaviour == "refuse") {
        auto g = e.params.find("group");
        if (g != e.params.end() && g->second.value.kind == PK::kText) e.group = g->second.value.text;
      }
      if (c.behaviour == "wcs.alias_range") {
        const Resolved& pattern = e.params.at("register");
        const Resolved& from = e.params.at("n_from");
        if (pattern.value.kind == PK::kText && from.value.kind == PK::kNumber) {
          std::string name = pattern.value.text;
          const long long n = static_cast<long long>(from.value.number) + (x - c.firstX10) / 10;
          name.replace(name.find("{n}"), 3, std::to_string(n));
          e.aliasRegister = name;
        }
      }
      (c.letter == 'G' ? d.gCodes : d.mCodes)[x] = std::move(e);
    }
  }
  for (const auto& [name, v] : profile.lexical) d.lexical[name] = resolve(v);
  for (const auto& [name, v] : profile.powerUp) {
    d.powerUp[name] = resolve(v);
    const Resolved& r = d.powerUp[name];
    if (r.value.kind == PK::kText)
      if (auto code = parseCode(r.value.text))
        if (const DialectCode* e = d.find(code->letter, code->x10 / 10.0)) d.powerUpBehaviours[name] = e->behaviour;
  }
  d.hRegisters.value = profile.registers.h;
  d.dRegisters.value = profile.registers.d;
  d.tRegisters.value = profile.registers.t;
  d.workOffsetsUnset = profile.registers.workOffsetsUnset;
  d.workOffsets = workOffsetNames(profile.registers);
  return d;
}

Status checkPostCycles(const Dialect& dialect, const std::vector<std::string>& cycles, std::string_view path) {
  const std::vector<std::string> have = dialect.cycleCodes();
  for (std::size_t i = 0; i < cycles.size(); ++i) {
    const auto code = parseCode(cycles[i]);
    const std::string name = code ? codeName(code->letter, code->x10) : cycles[i];
    if (std::find(have.begin(), have.end(), name) == have.end())
      return makeError(ErrorCode::kInvalidArgument, std::string(path) + "[" + std::to_string(i) + "]: " + cycles[i] +
                                                        " is not a canned cycle of controller profile '" + dialect.id +
                                                        "' (the post may write only cycles the control runs)");
  }
  return Status::Ok();
}

}  // namespace cam::sim::controller
