// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/controller/controller_profile.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <map>
#include <set>

#include "engine/sim/controller/behaviour_catalogue.h"
#include "engine/tools/json_doc.h"

namespace cam::sim::controller {
namespace {

using tools::json::Node;
using Kind = ParamValue::Kind;

constexpr double kMaxLength = 100000.0;  // mm, as the machine file's bound

std::string at(const std::string& path, std::string_view key) {
  return path.empty() ? std::string(key) : path + "." + std::string(key);
}

Error fieldError(ErrorCode code, const std::string& path, const std::string& what) {
  return makeError(code, "controller: " + (path.empty() ? "" : path + ": ") + what);
}

bool isInteger(double v) { return std::isfinite(v) && std::fabs(v) < 1e15 && v == std::floor(v); }

bool isLetters(std::string_view s) {
  if (s.empty()) return false;
  std::set<char> seen;
  for (char c : s)
    if (c < 'A' || c > 'Z' || !seen.insert(c).second) return false;
  return true;
}

bool isName(std::string_view s, bool allowDash) {
  if (s.empty()) return false;
  if (!((s[0] >= 'a' && s[0] <= 'z') || (s[0] >= '0' && s[0] <= '9'))) return false;
  for (char c : s)
    if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || (allowDash && c == '-'))) return false;
  return allowDash ? s.find('_') == std::string_view::npos : true;
}

// ---------------------------------------------------------------- reading JSON into the profile

class Reader {
 public:
  bool ok() const { return !error_.has_value(); }
  const Error& error() const { return *error_; }
  void fail(ErrorCode code, const std::string& path, const std::string& what) {
    if (!error_) error_ = fieldError(code, path, what);
  }

  const Node* member(const Node& obj, const std::string& path, std::string_view key, bool required) {
    const Node* n = obj.find(key);
    if (!n && required) fail(ErrorCode::kParse, at(path, key), "missing (required)");
    return n;
  }
  std::string string(const Node& obj, const std::string& path, std::string_view key) {
    const Node* n = member(obj, path, key, true);
    if (!n) return {};
    if (!n->isString() || n->string().empty()) {
      fail(ErrorCode::kParse, at(path, key), "expected a non-empty string");
      return {};
    }
    return n->string();
  }
  std::optional<std::string> optionalString(const Node& obj, const std::string& path, std::string_view key) {
    const Node* n = member(obj, path, key, false);
    if (!n) return std::nullopt;
    if (!n->isString() || n->string().empty()) {
      fail(ErrorCode::kParse, at(path, key), "expected a non-empty string");
      return std::nullopt;
    }
    return n->string();
  }
  std::vector<std::string> strings(const Node& n, const std::string& path) {
    std::vector<std::string> out;
    if (!n.isArray()) {
      fail(ErrorCode::kParse, path, "expected an array of strings");
      return out;
    }
    const auto& e = n.elements();
    for (std::size_t i = 0; i < e.size(); ++i) {
      if (!e[i].isString() || e[i].string().empty()) {
        fail(ErrorCode::kParse, path + "[" + std::to_string(i) + "]", "expected a non-empty string");
        return out;
      }
      out.push_back(e[i].string());
    }
    return out;
  }
  const Node* object(const Node& obj, const std::string& path, std::string_view key) {
    const Node* n = member(obj, path, key, true);
    if (n && !n->isObject()) {
      fail(ErrorCode::kParse, at(path, key), "expected an object");
      return nullptr;
    }
    return n;
  }
  void noUnknownKeys(const Node& obj, const std::string& path) {
    std::vector<std::string> unread;
    obj.unread(path, unread);
    if (!unread.empty()) fail(ErrorCode::kParse, unread.front(), "unknown key");
  }

  ParamValue value(const Node& n, const std::string& path) {
    ParamValue v;
    switch (n.kind()) {
      case Node::Kind::kString:
        if (n.string() == "unset") return v;
        if (n.string().empty()) fail(ErrorCode::kParse, path, "empty string");
        v.kind = Kind::kText;
        v.text = n.string();
        return v;
      case Node::Kind::kBool:
        v.kind = Kind::kBool;
        v.boolean = n.boolean();
        return v;
      case Node::Kind::kNumber:
        v.kind = Kind::kNumber;
        v.number = n.number();
        if (!std::isfinite(v.number)) fail(ErrorCode::kParse, path, "not a finite number");
        return v;
      case Node::Kind::kArray: {
        const auto& e = n.elements();
        if (e.size() == 2 && e[0].isNumber() && e[1].isNumber()) {
          v.kind = Kind::kIntRange;
          if (!isInteger(e[0].number()) || !isInteger(e[1].number())) {
            fail(ErrorCode::kParse, path, "expected [low, high] integers");
            return v;
          }
          v.lo = static_cast<long long>(e[0].number());
          v.hi = static_cast<long long>(e[1].number());
          return v;
        }
        v.kind = Kind::kTextList;
        v.list = strings(n, path);
        return v;
      }
      case Node::Kind::kObject: {
        const Node* s = n.find("setting");
        if (!s || !s->isString() || n.members().size() != 1) {
          fail(ErrorCode::kParse, path, "expected {\"setting\": \"<name>\"}");
          return v;
        }
        v.kind = Kind::kSetting;
        v.text = s->string();
        return v;
      }
      case Node::Kind::kNull: break;
    }
    fail(ErrorCode::kParse, path, "null is not a value (write \"unset\" for not known)");
    return v;
  }

  Params fixedObject(const Node& root, const std::string& key, const std::vector<ParamSpec>& spec) {
    Params out;
    const Node* obj = object(root, "", key);
    if (!obj) return out;
    for (const ParamSpec& p : spec) {
      const Node* n = member(*obj, key, p.name, true);
      if (!n || !ok()) return out;
      out.emplace_back(p.name, value(*n, at(key, p.name)));
    }
    noUnknownKeys(*obj, key);
    return out;
  }

  ParamValue range(const Node& obj, const std::string& path, std::string_view key) {
    const Node* n = member(obj, path, key, true);
    if (!n) return {};
    ParamValue v = value(*n, at(path, key));
    if (v.kind != Kind::kUnset && v.kind != Kind::kIntRange)
      fail(ErrorCode::kParse, at(path, key), "expected [low, high] integers or \"unset\"");
    return v;
  }

  Registers registers(const Node& root) {
    Registers r;
    const Node* obj = object(root, "", "registers");
    if (!obj) return r;
    r.h = range(*obj, "registers", "h");
    r.d = range(*obj, "registers", "d");
    r.t = range(*obj, "registers", "t");
    const std::string wp = "registers.work_offsets";
    if (const Node* w = member(*obj, "registers", "work_offsets", true)) {
      if (w->isString() && w->string() == "unset") {
        r.workOffsetsUnset = true;
      } else if (!w->isArray()) {
        fail(ErrorCode::kParse, wp, "expected an array or \"unset\"");
      } else {
        const auto& e = w->elements();
        for (std::size_t i = 0; i < e.size() && ok(); ++i) {
          const std::string ep = wp + "[" + std::to_string(i) + "]";
          WorkOffsetNames n;
          if (e[i].isString() && !e[i].string().empty()) {
            n.name = e[i].string();
          } else if (e[i].isObject()) {
            n.isPattern = true;
            n.name = string(e[i], ep, "pattern");
            ParamValue rv = range(e[i], ep, "range");
            n.from = rv.lo;
            n.to = rv.hi;
            if (ok() && rv.kind != Kind::kIntRange) fail(ErrorCode::kParse, at(ep, "range"), "expected [low, high]");
            noUnknownKeys(e[i], ep);
          } else {
            fail(ErrorCode::kParse, ep, "expected a name or {\"pattern\", \"range\"}");
          }
          r.workOffsets.push_back(std::move(n));
        }
      }
    }
    noUnknownKeys(*obj, "registers");
    return r;
  }

  SettingDecl setting(const std::string& name, const Node& n, const std::string& path) {
    SettingDecl s;
    s.name = name;
    if (!n.isObject()) {
      fail(ErrorCode::kParse, path, "expected an object");
      return s;
    }
    static const std::pair<const char*, SettingDecl::Type> kTypes[] = {
        {"enum", SettingDecl::Type::kEnum},       {"bool", SettingDecl::Type::kBool},
        {"switch", SettingDecl::Type::kSwitch},   {"length", SettingDecl::Type::kLength},
        {"integer", SettingDecl::Type::kInteger}, {"text", SettingDecl::Type::kText}};
    const std::string type = string(n, path, "type");
    bool known = false;
    for (const auto& [t, v] : kTypes)
      if (type == t) {
        s.type = v;
        known = true;
      }
    if (ok() && !known) fail(ErrorCode::kParse, at(path, "type"), "unknown type '" + type + "' (enum, bool, switch, length, integer, text)");
    if (const Node* v = member(n, path, "values", false)) s.values = strings(*v, at(path, "values"));
    if (const Node* u = member(n, path, "unset", false)) {
      if (!u->isBool()) fail(ErrorCode::kParse, at(path, "unset"), "expected true or false");
      else s.unsetAllowed = u->boolean();
    }
    for (const char* key : {"min", "max"})
      if (const Node* m = member(n, path, key, false)) {
        if (!m->isNumber() || !std::isfinite(m->number())) fail(ErrorCode::kParse, at(path, key), "expected a number");
        else (std::string_view(key) == "min" ? s.min : s.max) = m->number();
      }
    if (const Node* e = member(n, path, "min_exclusive", false)) {
      if (!e->isBool()) fail(ErrorCode::kParse, at(path, "min_exclusive"), "expected true or false");
      else s.minExclusive = e->boolean();
    }
    s.label = optionalString(n, path, "label");
    s.note = optionalString(n, path, "note");
    if (const Node* a = member(n, path, "alarm", false)) {
      const std::string ap = at(path, "alarm");
      if (!a->isObject()) {
        fail(ErrorCode::kParse, ap, "expected an object");
      } else {
        AlarmInfo info;
        info.rule = string(*a, ap, "rule");
        if (const Node* num = member(*a, ap, "number", false)) {
          if (!num->isNumber() || !isInteger(num->number()) || num->number() < 0)
            fail(ErrorCode::kParse, at(ap, "number"), "expected a non-negative integer");
          else info.number = static_cast<long long>(num->number());
        }
        info.text = optionalString(*a, ap, "text");
        noUnknownKeys(*a, ap);
        s.alarm = info;
      }
    }
    noUnknownKeys(n, path);
    return s;
  }

  CodeEntry code(const std::string& key, const Node& n, const std::string& path) {
    CodeEntry c;
    c.key = key;
    if (!n.isObject()) {
      fail(ErrorCode::kParse, path, "expected an object");
      return c;
    }
    c.behaviour = string(n, path, "behaviour");
    c.note = optionalString(n, path, "note");
    for (const auto& [name, v] : n.members()) {
      if (name == "behaviour" || name == "note") continue;
      if (!ok()) break;
      c.params.emplace_back(name, value(v, at(path, name)));
    }
    n.markAllRead();
    return c;
  }

 private:
  std::optional<Error> error_;
};

// Splits a codes key into letter and x10 range. "G110-G129": whole codes only.
bool parseKey(const std::string& key, CodeEntry& c) {
  const std::size_t dash = key.find('-');
  const auto first = parseCode(dash == std::string::npos ? key : key.substr(0, dash));
  if (!first) return false;
  c.letter = first->letter;
  c.firstX10 = c.lastX10 = first->x10;
  if (dash == std::string::npos) return true;
  const auto last = parseCode(key.substr(dash + 1));
  if (!last || last->letter != first->letter || first->x10 % 10 != 0 || last->x10 % 10 != 0 || last->x10 <= first->x10)
    return false;
  c.lastX10 = last->x10;
  return true;
}

// ---------------------------------------------------------------- validation

class Validator {
 public:
  explicit Validator(const ControllerProfile& p) : p_(p) {
    for (const SettingDecl& s : p.settings) settings_[s.name] = &s;
    names_ = workOffsetNames(p.registers);
    for (const CodeEntry& c : p.codes)
      for (int x = c.firstX10; x <= c.lastX10; x += 10) codes_[{c.letter, x}] = &c;
  }

  Status run() {
    if (p_.schema != kControllerSchema)
      return fieldError(ErrorCode::kUnsupported, "schema", "'" + p_.schema + "' is not supported (this reader knows " +
                                                               std::string(kControllerSchema) + ")");
    if (!isName(p_.id, true)) return fieldError(ErrorCode::kParse, "id", "expected lower-case letters, digits and '-'");
    if (p_.name.empty()) return fieldError(ErrorCode::kParse, "name", "must not be empty");
    if (auto st = checkRegisters(); !st.ok()) return st;
    if (auto st = checkSettings(); !st.ok()) return st;
    if (auto st = checkCodes(); !st.ok()) return st;
    if (auto st = checkFixed("lexical", p_.lexical, lexicalSpec()); !st.ok()) return st;
    if (auto st = checkFixed("power_up", p_.powerUp, powerUpSpec()); !st.ok()) return st;
    for (const SettingDecl& s : p_.settings)
      if (!used_.count(s.name) && s.type != SettingDecl::Type::kText && !s.alarm)
        return fieldError(ErrorCode::kInvalidArgument, at("settings", s.name),
                          "declared but no code, lexical rule or power-up mode uses it");
    return Status::Ok();
  }

 private:
  Status checkRegisters() {
    for (const auto& [key, v] : {std::pair<const char*, const ParamValue*>{"h", &p_.registers.h},
                                 {"d", &p_.registers.d}, {"t", &p_.registers.t}}) {
      if (v->kind == Kind::kUnset) continue;
      if (v->kind != Kind::kIntRange || v->lo < 0 || v->lo > v->hi || v->hi > 99999)
        return fieldError(ErrorCode::kInvalidArgument, at("registers", key), "expected [low, high] with 0 <= low <= high <= 99999");
    }
    std::set<std::string> seen;
    for (std::size_t i = 0; i < p_.registers.workOffsets.size(); ++i) {
      const WorkOffsetNames& w = p_.registers.workOffsets[i];
      const std::string path = "registers.work_offsets[" + std::to_string(i) + "]";
      if (w.isPattern && (!onePlaceholder(w.name) || w.from < 0 || w.from > w.to || w.to > 9999))
        return fieldError(ErrorCode::kInvalidArgument, path, "a pattern holds {n} once; range [low, high] within 0..9999");
    }
    for (const std::string& n : names_)
      if (!seen.insert(n).second)
        return fieldError(ErrorCode::kInvalidArgument, "registers.work_offsets", "'" + n + "' is listed twice");
    return Status::Ok();
  }

  static bool onePlaceholder(const std::string& s) {
    const std::size_t p = s.find("{n}");
    return p != std::string::npos && s.find("{n}", p + 1) == std::string::npos;
  }

  Status checkSettings() {
    for (const SettingDecl& s : p_.settings) {
      const std::string path = at("settings", s.name);
      using T = SettingDecl::Type;
      if (!isName(s.name, false)) return fieldError(ErrorCode::kParse, path, "setting names are lower_case_with_underscores");
      if ((s.type == T::kEnum) != !s.values.empty())
        return fieldError(ErrorCode::kInvalidArgument, path, s.type == T::kEnum ? "an enum needs values" : "values only for an enum");
      std::set<std::string> seen;
      for (const std::string& v : s.values)
        if (!isName(v, false) || v == "unset" || !seen.insert(v).second)
          return fieldError(ErrorCode::kInvalidArgument, at(path, "values"), "'" + v + "': values are distinct lower_case names, not \"unset\"");
      const bool numeric = s.type == T::kLength || s.type == T::kInteger;
      if (!numeric && (s.min || s.max)) return fieldError(ErrorCode::kInvalidArgument, path, "min/max only for length and integer");
      if (s.minExclusive && (s.type != T::kLength || !s.min))
        return fieldError(ErrorCode::kInvalidArgument, path, "min_exclusive only for a length with min");
      if (s.type == T::kInteger && (!s.min || !s.max || !isInteger(*s.min) || !isInteger(*s.max)))
        return fieldError(ErrorCode::kInvalidArgument, path, "an integer needs integer min and max");
      if (s.min && s.max && *s.min > *s.max) return fieldError(ErrorCode::kInvalidArgument, path, "min > max");
      if (s.type == T::kLength && ((s.min && (*s.min < 0 || *s.min > kMaxLength)) || (s.max && (*s.max < 0 || *s.max > kMaxLength))))
        return fieldError(ErrorCode::kInvalidArgument, path, "length bounds within 0..100000 mm");
      if (s.alarm) {
        if (s.type != T::kBool) return fieldError(ErrorCode::kInvalidArgument, at(path, "alarm"), "an alarm setting is a bool (on / off)");
        const auto& rules = alarmRules();
        if (std::find(rules.begin(), rules.end(), s.alarm->rule) == rules.end())
          return fieldError(ErrorCode::kInvalidArgument, at(at(path, "alarm"), "rule"), "unknown alarm rule '" + s.alarm->rule + "'");
      }
    }
    return Status::Ok();
  }

  Status checkCodes() {
    std::map<std::pair<char, int>, std::string> seen;
    for (const CodeEntry& c : p_.codes) {
      const std::string path = at("codes", c.key);
      CodeEntry k;
      if (!parseKey(c.key, k) || k.letter != c.letter || k.firstX10 != c.firstX10 || k.lastX10 != c.lastX10)
        return fieldError(ErrorCode::kParse, path, "not a canonical code (\"G0\", \"G43.4\", \"M30\", or a range \"G110-G129\")");
      for (int x = c.firstX10; x <= c.lastX10; x += 10) {
        auto [it, fresh] = seen.emplace(std::pair{c.letter, x}, c.key);
        if (!fresh) return fieldError(ErrorCode::kInvalidArgument, path, codeName(c.letter, x) + " is already listed as " + it->second);
      }
      const BehaviourSpec* b = findBehaviour(c.behaviour);
      if (!b) return fieldError(ErrorCode::kInvalidArgument, at(path, "behaviour"), "unknown behaviour '" + c.behaviour + "'");
      if (auto st = checkParams(path, c.params, b->params, "behaviour " + b->name); !st.ok()) return st;
      if (auto st = checkCodeRules(path, c, *b); !st.ok()) return st;
    }
    return Status::Ok();
  }

  Status checkCodeRules(const std::string& path, const CodeEntry& c, const BehaviourSpec& b) {
    auto patternCovered = [&](const ParamValue* pattern, long long lo, long long hi, const char* what) -> Status {
      if (!pattern || pattern->kind != Kind::kText) return Status::Ok();
      for (long long n = lo; n <= hi; ++n) {
        std::string name = pattern->text;
        name.replace(name.find("{n}"), 3, std::to_string(n));
        if (std::find(names_.begin(), names_.end(), name) == names_.end())
          return fieldError(ErrorCode::kInvalidArgument, at(path, what), "'" + name + "' is not in registers.work_offsets");
      }
      return Status::Ok();
    };
    if (b.name == "wcs.select_indexed") {
      const ParamValue* r = findParam(c.params, "range");
      if (r && r->kind == Kind::kIntRange) return patternCovered(findParam(c.params, "register"), r->lo, r->hi, "register");
    }
    if (b.name == "wcs.alias_range") {
      const ParamValue* from = findParam(c.params, "n_from");
      if (from && from->kind == Kind::kNumber) {
        const long long lo = static_cast<long long>(from->number);
        return patternCovered(findParam(c.params, "register"), lo, lo + (c.lastX10 - c.firstX10) / 10, "register");
      }
    }
    if (b.name == "offset.program_set") {
      const ParamValue* r = findParam(c.params, "l20_range");
      if (r && r->kind == Kind::kIntRange)
        if (auto st = patternCovered(findParam(c.params, "l20_register"), r->lo, r->hi, "l20_register"); !st.ok()) return st;
    }
    if (b.name == "call.local_label" || b.name == "call.program") {
      const ParamValue* mine = findParam(c.params, "max_nesting");
      for (const CodeEntry& o : p_.codes)
        if (&o != &c && (o.behaviour == "call.local_label" || o.behaviour == "call.program")) {
          const ParamValue* theirs = findParam(o.params, "max_nesting");
          if (mine && theirs && !(*mine == *theirs))
            return fieldError(ErrorCode::kInvalidArgument, at(path, "max_nesting"),
                              "M97-style and M98-style calls share one nesting limit; " + o.key + " gives another");
        }
    }
    return Status::Ok();
  }

  Status checkFixed(const std::string& key, const Params& params, const std::vector<ParamSpec>& spec) {
    if (auto st = checkParams(key, params, spec, key); !st.ok()) return st;
    if (key == "lexical") {
      const ParamValue* ex = findParam(params, "group_conflict_exceptions");
      if (ex && ex->kind == Kind::kTextList)
        for (const std::string& pair : ex->list) {
          const std::string path = at(key, "group_conflict_exceptions");
          const std::size_t sp = pair.find(' ');
          const CodeEntry* a = sp == std::string::npos ? nullptr : listed(pair.substr(0, sp));
          const CodeEntry* b = sp == std::string::npos ? nullptr : listed(pair.substr(sp + 1));
          if (!a || !b) return fieldError(ErrorCode::kInvalidArgument, path, "'" + pair + "': two listed codes separated by one space");
          if (groupOf(*a).empty() || groupOf(*a) != groupOf(*b))
            return fieldError(ErrorCode::kInvalidArgument, path, "'" + pair + "': the two codes are not in one modal group");
        }
    }
    return Status::Ok();
  }

  static std::string groupOf(const CodeEntry& c) {
    if (c.behaviour == "refuse") {
      const ParamValue* g = findParam(c.params, "group");
      return g && g->kind == Kind::kText ? g->text : "";
    }
    const BehaviourSpec* b = findBehaviour(c.behaviour);
    return b ? b->group : "";
  }

  const CodeEntry* listed(const std::string& code) const {
    const auto v = parseCode(code);
    if (!v) return nullptr;
    auto it = codes_.find({v->letter, v->x10});
    return it == codes_.end() ? nullptr : it->second;
  }

  Status checkParams(const std::string& path, const Params& params, const std::vector<ParamSpec>& spec,
                     const std::string& owner) {
    std::set<std::string> given;
    for (const auto& [name, value] : params) {
      const ParamSpec* s = nullptr;
      for (const ParamSpec& p : spec)
        if (p.name == name) s = &p;
      if (!s) {
        std::string names;
        for (const ParamSpec& p : spec) names += (names.empty() ? "" : ", ") + p.name;
        return fieldError(ErrorCode::kInvalidArgument, at(path, name),
                          "unknown parameter of " + owner + " (it has: " + (names.empty() ? "none" : names) + ")");
      }
      if (!given.insert(name).second) return fieldError(ErrorCode::kInvalidArgument, at(path, name), "given twice");
      if (auto st = checkValue(at(path, name), *s, value); !st.ok()) return st;
    }
    for (const ParamSpec& p : spec)
      if (p.required && !given.count(p.name))
        return fieldError(ErrorCode::kInvalidArgument, at(path, p.name), "missing parameter of " + owner);
    return Status::Ok();
  }

  Status checkValue(const std::string& path, const ParamSpec& s, const ParamValue& v) {
    auto bad = [&](const std::string& what) { return fieldError(ErrorCode::kInvalidArgument, path, what); };
    if (v.kind == Kind::kUnset) return s.unsetAllowed ? Status::Ok() : bad("\"unset\" is not allowed here");
    if (v.kind == Kind::kSetting) return checkSettingRef(path, s, v.text);
    using T = ParamType;
    switch (s.type) {
      case T::kEnum:
        if (v.kind != Kind::kText || std::find(s.values.begin(), s.values.end(), v.text) == s.values.end())
          return bad("expected one of: " + join(s.values));
        return Status::Ok();
      case T::kBool:
        return v.kind == Kind::kBool ? Status::Ok() : bad("expected true or false");
      case T::kLength:
        return v.kind == Kind::kNumber && v.number >= 0 && v.number <= kMaxLength ? Status::Ok()
                                                                                    : bad("expected a length in mm (0..100000)");
      case T::kInteger:
        return v.kind == Kind::kNumber && isInteger(v.number) && v.number >= s.min && v.number <= s.max
                   ? Status::Ok()
                   : bad("expected an integer in " + std::to_string(s.min) + ".." + std::to_string(s.max));
      case T::kIntRange:
        return v.kind == Kind::kIntRange && v.lo <= v.hi && v.lo >= s.min && v.hi <= s.max
                   ? Status::Ok()
                   : bad("expected [low, high] within " + std::to_string(s.min) + ".." + std::to_string(s.max));
      case T::kText:
        return v.kind == Kind::kText ? Status::Ok() : bad("expected text");
      case T::kLetters:
        return v.kind == Kind::kText && isLetters(v.text) ? Status::Ok() : bad("expected upper-case letters, each once");
      case T::kEnumList: {
        if (v.kind != Kind::kTextList || v.list.empty()) return bad("expected a non-empty array of names");
        std::set<std::string> seen;
        for (const std::string& e : v.list) {
          const bool known = s.values.empty() ? std::find(names_.begin(), names_.end(), e) != names_.end()
                                              : std::find(s.values.begin(), s.values.end(), e) != s.values.end();
          if (!known) return bad("'" + e + "' is not " + (s.values.empty() ? "in registers.work_offsets" : "one of: " + join(s.values)));
          if (!seen.insert(e).second) return bad("'" + e + "' is listed twice");
        }
        return Status::Ok();
      }
      case T::kCodePairs:
        return v.kind == Kind::kTextList ? Status::Ok() : bad("expected an array of \"<code> <code>\" strings");
      case T::kCode: {
        if (v.kind != Kind::kText) return bad("expected a code listed in codes");
        const CodeEntry* c = listed(v.text);
        if (!c) return bad("'" + v.text + "' is not listed in codes");
        for (const std::string& prefix : s.values)
          if (c->behaviour.rfind(prefix, 0) == 0) return Status::Ok();
        return bad("'" + v.text + "' is " + c->behaviour + "; expected " + join(s.values));
      }
      case T::kRegister:
        return v.kind == Kind::kText && std::find(names_.begin(), names_.end(), v.text) != names_.end()
                   ? Status::Ok()
                   : bad("expected a name from registers.work_offsets");
      case T::kRegisterPattern:
        return v.kind == Kind::kText && onePlaceholder(v.text) ? Status::Ok() : bad("expected a pattern holding {n} once");
      case T::kSwitch:
        return v.kind == Kind::kBool || (v.kind == Kind::kText && v.text == "either") ? Status::Ok()
                                                                                       : bad("expected true, false or \"either\"");
    }
    return bad("unexpected value");
  }

  Status checkSettingRef(const std::string& path, const ParamSpec& s, const std::string& name) {
    auto bad = [&](const std::string& what) { return fieldError(ErrorCode::kInvalidArgument, path, what); };
    if (!s.settingAllowed) return bad("cannot be a setting reference");
    auto it = settings_.find(name);
    if (it == settings_.end()) return bad("setting '" + name + "' is not declared in settings");
    const SettingDecl& d = *it->second;
    used_.insert(name);
    using T = SettingDecl::Type;
    const std::string what = "setting '" + name + "' is " + settingTypeName(d.type) + "; this parameter needs ";
    switch (s.type) {
      case ParamType::kEnum:
        if (d.type != T::kEnum) return bad(what + "an enum");
        for (const std::string& v : d.values)
          if (std::find(s.values.begin(), s.values.end(), v) == s.values.end())
            return bad("setting '" + name + "' value '" + v + "' is not one this parameter knows (" + join(s.values) + ")");
        return Status::Ok();
      case ParamType::kBool: return d.type == T::kBool && !d.alarm ? Status::Ok() : bad(what + "a bool");
      case ParamType::kLength: return d.type == T::kLength ? Status::Ok() : bad(what + "a length");
      case ParamType::kSwitch: return d.type == T::kSwitch ? Status::Ok() : bad(what + "a switch");
      case ParamType::kInteger:
        if (d.type != T::kInteger) return bad(what + "an integer");
        if (*d.min < s.min || *d.max > s.max)
          return bad("setting '" + name + "' range is wider than this parameter allows (" + std::to_string(s.min) + ".." +
                     std::to_string(s.max) + ")");
        return Status::Ok();
      default: return bad("cannot be a setting reference");
    }
  }

  static std::string join(const std::vector<std::string>& v) {
    std::string s;
    for (const std::string& e : v) s += (s.empty() ? "" : ", ") + e;
    return s;
  }

  const ControllerProfile& p_;
  std::map<std::string, const SettingDecl*> settings_;
  std::map<std::pair<char, int>, const CodeEntry*> codes_;
  std::vector<std::string> names_;
  std::set<std::string> used_;
};

// ---------------------------------------------------------------- writing

std::string quote(std::string_view s) {
  std::string o = "\"";
  for (char c : s) {
    switch (c) {
      case '"': o += "\\\""; break;
      case '\\': o += "\\\\"; break;
      case '\n': o += "\\n"; break;
      case '\t': o += "\\t"; break;
      case '\r': o += "\\r"; break;
      default:
        if (static_cast<unsigned char>(c) < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof buf, "\\u%04x", static_cast<unsigned>(c));
          o += buf;
        } else {
          o += c;
        }
    }
  }
  return o + '"';
}

std::string number(double v) {
  if (v == 0.0) return "0";
  char buf[32];
  auto [p, ec] = std::to_chars(buf, buf + sizeof buf, v);
  return std::string(buf, ec == std::errc() ? p : buf);
}

std::string list(const std::vector<std::string>& v) {
  std::string o = "[";
  for (std::size_t i = 0; i < v.size(); ++i) o += (i ? ", " : "") + quote(v[i]);
  return o + "]";
}

std::string value(const ParamValue& v) {
  switch (v.kind) {
    case Kind::kUnset: return "\"unset\"";
    case Kind::kBool: return v.boolean ? "true" : "false";
    case Kind::kNumber: return number(v.number);
    case Kind::kText: return quote(v.text);
    case Kind::kTextList: return list(v.list);
    case Kind::kIntRange: return "[" + std::to_string(v.lo) + ", " + std::to_string(v.hi) + "]";
    case Kind::kSetting: return "{\"setting\": " + quote(v.text) + "}";
  }
  return "\"unset\"";
}

void fixedObject(std::string& o, const char* key, const Params& params, bool last) {
  o += "  " + quote(key) + ": {";
  for (std::size_t i = 0; i < params.size(); ++i)
    o += std::string(i ? "," : "") + "\n    " + quote(params[i].first) + ": " + value(params[i].second);
  o += params.empty() ? "}" : "\n  }";
  o += last ? "\n" : ",\n";
}

std::string settingLine(const SettingDecl& s) {
  std::string o = "{\"type\": " + quote(settingTypeName(s.type));
  if (!s.values.empty()) o += ", \"values\": " + list(s.values);
  if (s.unsetAllowed) o += ", \"unset\": true";
  if (s.min) o += ", \"min\": " + number(*s.min);
  if (s.minExclusive) o += ", \"min_exclusive\": true";
  if (s.max) o += ", \"max\": " + number(*s.max);
  if (s.label) o += ", \"label\": " + quote(*s.label);
  if (s.note) o += ", \"note\": " + quote(*s.note);
  if (s.alarm) {
    o += ", \"alarm\": {\"rule\": " + quote(s.alarm->rule);
    if (s.alarm->number) o += ", \"number\": " + std::to_string(*s.alarm->number);
    if (s.alarm->text) o += ", \"text\": " + quote(*s.alarm->text);
    o += "}";
  }
  return o + "}";
}

std::string codeLine(const CodeEntry& c) {
  std::string o = "{\"behaviour\": " + quote(c.behaviour);
  for (const auto& [name, v] : c.params) o += ", " + quote(name) + ": " + value(v);
  if (c.note) o += ", \"note\": " + quote(*c.note);
  return o + "}";
}

}  // namespace

const ParamValue* findParam(const Params& params, std::string_view name) {
  for (const auto& [n, v] : params)
    if (n == name) return &v;
  return nullptr;
}

const char* settingTypeName(SettingDecl::Type type) {
  switch (type) {
    case SettingDecl::Type::kEnum: return "enum";
    case SettingDecl::Type::kBool: return "bool";
    case SettingDecl::Type::kSwitch: return "switch";
    case SettingDecl::Type::kLength: return "length";
    case SettingDecl::Type::kInteger: return "integer";
    case SettingDecl::Type::kText: return "text";
  }
  return "?";
}

std::optional<CodeValue> parseCode(std::string_view code) {
  if (code.size() < 2 || (code[0] != 'G' && code[0] != 'M')) return std::nullopt;
  std::string_view digits = code.substr(1);
  const std::size_t dot = digits.find('.');
  std::string_view whole = digits.substr(0, dot);
  if (whole.empty() || whole.size() > 4 || (whole.size() > 1 && whole[0] == '0')) return std::nullopt;
  int v = 0;
  for (char c : whole) {
    if (c < '0' || c > '9') return std::nullopt;
    v = v * 10 + (c - '0');
  }
  int frac = 0;
  if (dot != std::string_view::npos) {
    std::string_view f = digits.substr(dot + 1);
    if (f.size() != 1 || f[0] < '1' || f[0] > '9' || code[0] == 'M') return std::nullopt;
    frac = f[0] - '0';
  }
  return CodeValue{code[0], v * 10 + frac};
}

std::string codeName(char letter, int x10) {
  std::string s(1, letter);
  s += std::to_string(x10 / 10);
  if (x10 % 10) s += "." + std::to_string(x10 % 10);
  return s;
}

std::vector<std::string> workOffsetNames(const Registers& registers) {
  std::vector<std::string> out;
  for (const WorkOffsetNames& w : registers.workOffsets) {
    if (!w.isPattern) {
      out.push_back(w.name);
      continue;
    }
    const std::size_t p = w.name.find("{n}");
    if (p == std::string::npos) continue;
    for (long long n = w.from; n <= w.to && n - w.from < 100000; ++n) {
      std::string name = w.name;
      name.replace(p, 3, std::to_string(n));
      out.push_back(std::move(name));
    }
  }
  return out;
}

Status validateControllerProfile(const ControllerProfile& profile) { return Validator(profile).run(); }

Result<ControllerProfile> readControllerProfile(std::string_view text) {
  auto doc = tools::json::parse(text);
  if (!doc.ok()) return fieldError(ErrorCode::kParse, "", doc.error().message);
  const Node& root = doc.value();
  if (!root.isObject()) return fieldError(ErrorCode::kParse, "", "expected a JSON object");
  Reader r;
  ControllerProfile p;
  p.schema = r.string(root, "", "schema");
  if (r.ok() && p.schema != kControllerSchema)
    return fieldError(ErrorCode::kUnsupported, "schema",
                      "'" + p.schema + "' is not supported (this reader knows " + std::string(kControllerSchema) + ")");
  p.id = r.string(root, "", "id");
  p.name = r.string(root, "", "name");
  if (const Node* n = r.member(root, "", "placeholder", true)) {
    if (!n->isBool()) r.fail(ErrorCode::kParse, "placeholder", "expected true or false");
    else p.placeholder = n->boolean();
  }
  if (const Node* n = r.member(root, "", "sources", true)) p.sources = r.strings(*n, "sources");
  if (const Node* n = r.member(root, "", "notes", false)) p.notes = r.strings(*n, "notes");
  if (r.ok()) p.lexical = r.fixedObject(root, "lexical", lexicalSpec());
  if (r.ok()) p.powerUp = r.fixedObject(root, "power_up", powerUpSpec());
  if (r.ok()) p.registers = r.registers(root);
  if (r.ok())
    if (const Node* s = r.object(root, "", "settings"))
      for (const auto& [name, n] : s->members()) {
        if (!r.ok()) break;
        p.settings.push_back(r.setting(name, n, at("settings", name)));
      }
  if (r.ok())
    if (const Node* c = r.object(root, "", "codes"))
      for (const auto& [key, n] : c->members()) {
        if (!r.ok()) break;
        CodeEntry e = r.code(key, n, at("codes", key));
        if (r.ok() && !parseKey(key, e))
          r.fail(ErrorCode::kParse, at("codes", key), "not a canonical code (\"G0\", \"G43.4\", \"M30\", or a range \"G110-G129\")");
        p.codes.push_back(std::move(e));
      }
  if (r.ok()) r.noUnknownKeys(root, "");
  if (!r.ok()) return r.error();
  if (auto st = validateControllerProfile(p); !st.ok()) return st.error();
  return p;
}

std::string writeControllerProfile(const ControllerProfile& p) {
  std::string o = "{\n";
  o += "  \"schema\": " + quote(p.schema) + ",\n";
  o += "  \"id\": " + quote(p.id) + ",\n";
  o += "  \"name\": " + quote(p.name) + ",\n";
  o += std::string("  \"placeholder\": ") + (p.placeholder ? "true" : "false") + ",\n";
  auto lines = [&](const char* key, const std::vector<std::string>& v) {
    o += "  " + quote(key) + ": [";
    for (std::size_t i = 0; i < v.size(); ++i) o += std::string(i ? "," : "") + "\n    " + quote(v[i]);
    o += v.empty() ? "],\n" : "\n  ],\n";
  };
  lines("sources", p.sources);
  if (p.notes) lines("notes", *p.notes);
  fixedObject(o, "lexical", p.lexical, false);
  fixedObject(o, "power_up", p.powerUp, false);
  o += "  \"registers\": {\n";
  o += "    \"h\": " + value(p.registers.h) + ",\n";
  o += "    \"d\": " + value(p.registers.d) + ",\n";
  o += "    \"t\": " + value(p.registers.t) + ",\n";
  o += "    \"work_offsets\": ";
  if (p.registers.workOffsetsUnset) {
    o += "\"unset\"";
  } else {
    o += "[";
    for (std::size_t i = 0; i < p.registers.workOffsets.size(); ++i) {
      const WorkOffsetNames& w = p.registers.workOffsets[i];
      o += i ? ", " : "";
      o += w.isPattern ? "{\"pattern\": " + quote(w.name) + ", \"range\": [" + std::to_string(w.from) + ", " +
                             std::to_string(w.to) + "]}"
                       : quote(w.name);
    }
    o += "]";
  }
  o += "\n  },\n";
  o += "  \"settings\": {";
  for (std::size_t i = 0; i < p.settings.size(); ++i)
    o += std::string(i ? "," : "") + "\n    " + quote(p.settings[i].name) + ": " + settingLine(p.settings[i]);
  o += p.settings.empty() ? "},\n" : "\n  },\n";
  o += "  \"codes\": {";
  for (std::size_t i = 0; i < p.codes.size(); ++i)
    o += std::string(i ? "," : "") + "\n    " + quote(p.codes[i].key) + ": " + codeLine(p.codes[i]);
  o += p.codes.empty() ? "}\n" : "\n  }\n";
  o += "}\n";
  return o;
}

}  // namespace cam::sim::controller
