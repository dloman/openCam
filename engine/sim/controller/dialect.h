// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// The engine-side form of a controller profile (RFC 0011 section 4): compile() joins a profile
// (the dialect layer, controller_profile.h) with one machine's setting values (the settings layer,
// the machine file's controller settings) into a Dialect: a code table keyed by code value, each
// entry with its catalogue behaviour, modal group, non-modal flag, the words it reads and every
// parameter resolved to a value or "unset"; the lexical rules, power-up modes, registers, settings
// and alarms resolved the same way.
//
// The interpreter dispatches on a Dialect (InterpOptions::dialect, card C3) and reads every setting
// value from it (card C4). engine/sim/setup compiles one for each machine file (machineDialect:
// hsim.machine/3 from the Haas classic profile, /4 from the profile it names, card C5); the machine
// model does not read it yet (card C6).
//
// Contract:
// - compile() checks the setting values against the declarations: every declared setting must have
//   a value, no other key is allowed, the value must have the declared type and lie in range, and
//   "unset" only where the declaration allows it. Errors name the field
//   ("controller_settings.d_offset_measure: ...").
// - A parameter that references a setting whose value is "unset", or that is the literal "unset",
//   resolves to kUnset: the engine refuses what needs it ("needs machine setting"), never guesses.
// - Ordered maps only; compile() is a pure function (same inputs, same Dialect).
#pragma once

#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "engine/sim/controller/controller_profile.h"
#include "engine/types/result.h"

namespace cam::sim::controller {

// One setting value from a machine file.
struct SettingValue {
  enum class Kind { kUnset, kBool, kNumber, kText };
  Kind kind = Kind::kUnset;
  bool boolean = false;
  double number = 0.0;
  std::string text;
  bool operator==(const SettingValue&) const = default;
  static SettingValue unset() { return {}; }
  static SettingValue of(bool b) { return {Kind::kBool, b, 0.0, {}}; }
  static SettingValue of(double v) { return {Kind::kNumber, false, v, {}}; }
  static SettingValue of(std::string s) { return {Kind::kText, false, 0.0, std::move(s)}; }
};
using SettingValues = std::map<std::string, SettingValue>;

// A parameter after the settings are applied. value.kind is never kSetting.
struct Resolved {
  ParamValue value;
  std::string setting;               // the setting it came from; "" for a literal
  std::string label;                 // that setting's label ("Setting 40"); "" when none
  bool unset() const { return value.kind == ParamValue::Kind::kUnset; }
  bool operator==(const Resolved&) const = default;
};

struct DialectCode {
  char letter = 'G';
  int x10 = 0;                       // G43.4 -> 434
  std::string code;                  // canonical name, "G112" for a member of "G110-G129"
  std::string key;                   // the profile key it came from ("G110-G129")
  std::string behaviour;             // catalogue name, "refuse" or "unset"
  std::string family;                // text before the first '.': "motion", "cycle", ...
  std::string group;                 // modal group, "" none (for "refuse": its group parameter)
  bool nonModal = false;
  std::string words;                 // words the behaviour reads besides X Y Z F
  std::map<std::string, Resolved> params;
  // wcs.alias_range: the register this code selects (pattern with its n); "" otherwise.
  std::string aliasRegister;
  std::optional<std::string> note;
  bool operator==(const DialectCode&) const = default;
};

struct DialectSetting {
  SettingDecl declaration;
  SettingValue value;
  bool operator==(const DialectSetting&) const = default;
};

struct DialectAlarm {
  std::string rule;                  // alarmRules() name
  std::string setting;
  std::string label;
  SettingValue state;                // kBool (on / off) or kUnset
  std::optional<long long> number;
  std::optional<std::string> text;
  bool operator==(const DialectAlarm&) const = default;
};

struct Dialect {
  std::string id;
  std::string name;
  bool placeholder = false;
  std::map<int, DialectCode> gCodes;  // key: code x10
  std::map<int, DialectCode> mCodes;  // key: code x10 (whole codes: x10 % 10 == 0)
  std::map<std::string, Resolved> lexical;
  std::map<std::string, Resolved> powerUp;   // codes as written in the profile ("G17")
  std::map<std::string, std::string> powerUpBehaviours;  // key -> behaviour of that code ("plane.xy")
  Resolved hRegisters, dRegisters, tRegisters;  // kIntRange or kUnset
  std::vector<std::string> workOffsets;      // expanded, canonical order; empty when unset
  bool workOffsetsUnset = false;
  std::map<std::string, DialectSetting> settings;
  std::vector<DialectAlarm> alarms;          // profile order

  // The entry for a code value as read from a block (G43.4 -> 43.4); nullptr when not listed.
  const DialectCode* find(char letter, double value) const;
  // Canonical names of the codes whose behaviour is cycle.* except the return levels (G73, G81...).
  std::vector<std::string> cycleCodes() const;
  bool operator==(const Dialect&) const = default;
};

// Joins the profile and one machine's setting values. The profile must be valid
// (readControllerProfile or validateControllerProfile). `settingsPath` names the settings object
// in messages (e.g. "controller_settings").
Result<Dialect> compile(const ControllerProfile& profile, const SettingValues& settings,
                        std::string_view settingsPath = "controller_settings");

// RFC 0011 decision 3: the machine file's capabilities.cycles (the cycles the post writes) must be
// a subset of the dialect's cycles. Error names the first cycle the dialect does not have.
Status checkPostCycles(const Dialect& dialect, const std::vector<std::string>& cycles,
                       std::string_view path = "capabilities.cycles");

}  // namespace cam::sim::controller
