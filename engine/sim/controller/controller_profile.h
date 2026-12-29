// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Controller profile files, format hsim.controller/1 (RFC 0011, docs/formats/hsim-controller.md):
// the G-code dialect of one control generation as data. In-memory form, strict reader, and a
// deterministic writer.
//
// A profile maps every code the control accepts to a behaviour of the fixed catalogue
// (behaviour_catalogue.h), and holds the lexical rules, the power-up modes, the register names and
// ranges, and the DECLARATIONS of the control's settings (their values are per machine, in the
// machine file's controller settings; compile() in dialect.h joins the two).
//
// Reader contract (readControllerProfile):
// - JSON (RFC 8259), duplicate keys refused, unknown keys refused at every level, every key
//   required unless the format doc says optional. "schema" must be exactly "hsim.controller/1";
//   other versions are kUnsupported.
// - Refused (kParse / kInvalidArgument, the message names the field as "controller: <path>: ..."):
//   a behaviour not in the catalogue, a parameter the behaviour does not have or a missing one, a
//   value of the wrong type or outside its range, a code key that is not canonical ("G00", "g1",
//   "G1.25"), two keys naming the same code (also through a range such as "G110-G129"), a setting
//   reference to a setting that is not declared or whose type does not fit the parameter, a declared
//   setting nothing uses (except text and alarm settings), power-up codes that are not listed with a
//   behaviour of the right family, register names that the register list does not hold.
// - The literal "unset" means "not known: cannot verify" wherever the format allows it.
// - No file I/O: the caller reads the file and hands over its text.
//
// Writer contract (writeControllerProfile): deterministic canonical layout (fixed key order for the
// fixed objects, the profile's own order for settings and codes, one setting or code per line,
// shortest round-trip numbers). A file in that layout reads and writes back byte-identical; the
// shipped profiles under controllers/ are in it (tested).
#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "engine/types/result.h"

namespace cam::sim::controller {

inline constexpr std::string_view kControllerSchema = "hsim.controller/1";

// A parameter value as written in the profile.
struct ParamValue {
  enum class Kind {
    kUnset,     // "unset"
    kBool,
    kNumber,
    kText,      // a string (enum value, letters, code, register name, free text)
    kTextList,  // array of strings
    kIntRange,  // [lo, hi]
    kSetting,   // {"setting": "<name>"}
  };
  Kind kind = Kind::kUnset;
  bool boolean = false;
  double number = 0.0;
  std::string text;                  // kText; kSetting: the setting name
  std::vector<std::string> list;     // kTextList
  long long lo = 0, hi = 0;          // kIntRange
  bool operator==(const ParamValue&) const = default;
};

using Params = std::vector<std::pair<std::string, ParamValue>>;  // file order
const ParamValue* findParam(const Params& params, std::string_view name);

// One "codes" entry. `key` as written: "G43", "G43.4", "M30", or a range "G110-G129" (integers, same
// letter, first < last). Code values are x10 integers (G43.4 -> 434).
struct CodeEntry {
  std::string key;
  char letter = 'G';
  int firstX10 = 0, lastX10 = 0;     // equal unless a range; a range steps by 10 (whole codes)
  std::string behaviour;             // catalogue name, "refuse" or "unset"
  Params params;                     // every key but "behaviour" and "note", file order
  std::optional<std::string> note;   // free text for people (an assumption, a source)
  bool operator==(const CodeEntry&) const = default;
};

// An alarm the control raises, switched by a setting (RFC 0011 decision 2).
struct AlarmInfo {
  std::string rule;                  // alarmRules() name, e.g. "h_must_match_t"
  std::optional<long long> number;   // the control's alarm number, when known
  std::optional<std::string> text;   // the control's alarm text, when known
  bool operator==(const AlarmInfo&) const = default;
};

// One "settings" entry: the declaration of a setting whose value each machine file gives.
struct SettingDecl {
  enum class Type { kEnum, kBool, kSwitch, kLength, kInteger, kText };
  std::string name;
  Type type = Type::kEnum;
  std::vector<std::string> values;   // kEnum
  bool unsetAllowed = false;         // the machine file may say "unset" (cannot verify what needs it)
  std::optional<double> min, max;    // kLength (mm) / kInteger bounds, inclusive
  bool minExclusive = false;         // kLength: value must be > min
  std::optional<std::string> label;  // how the control names it ("Setting 40"); messages use it
  std::optional<std::string> note;
  std::optional<AlarmInfo> alarm;    // kBool only: true = the alarm is on
  bool operator==(const SettingDecl&) const = default;
};
const char* settingTypeName(SettingDecl::Type type);

// registers.work_offsets entries: a fixed name, or a pattern over a range ("G154 P{n}", 1..99).
struct WorkOffsetNames {
  std::string name;                  // fixed name, or the pattern when isPattern
  bool isPattern = false;
  long long from = 0, to = 0;
  bool operator==(const WorkOffsetNames&) const = default;
};

struct Registers {
  ParamValue h, d, t;                // kIntRange or kUnset
  bool workOffsetsUnset = false;
  std::vector<WorkOffsetNames> workOffsets;  // canonical order
  bool operator==(const Registers&) const = default;
};

struct ControllerProfile {
  std::string schema = std::string(kControllerSchema);
  std::string id;                    // [a-z0-9][a-z0-9-]*
  std::string name;
  bool placeholder = false;          // true: a skeleton, nothing in it is confirmed
  std::vector<std::string> sources;
  std::optional<std::vector<std::string>> notes;
  Params lexical;                    // lexicalSpec() keys, in spec order
  Params powerUp;                    // powerUpSpec() keys, in spec order
  Registers registers;
  std::vector<SettingDecl> settings; // file order
  std::vector<CodeEntry> codes;      // file order
  bool operator==(const ControllerProfile&) const = default;
};

Result<ControllerProfile> readControllerProfile(std::string_view text);
std::string writeControllerProfile(const ControllerProfile& profile);

// Checks the semantic rules (catalogue, parameters, setting references, registers, power-up codes).
// readControllerProfile runs it; exposed for profiles built in memory.
Status validateControllerProfile(const ControllerProfile& profile);

// Register names of registers.work_offsets, expanded, in canonical order ({} when unset).
std::vector<std::string> workOffsetNames(const Registers& registers);

// Parses a canonical code key ("G43.4", "M30", not "G00"); nullopt otherwise. Value x10.
struct CodeValue {
  char letter = 'G';
  int x10 = 0;
};
std::optional<CodeValue> parseCode(std::string_view code);
std::string codeName(char letter, int x10);  // canonical: "G43.4", "M30"

}  // namespace cam::sim::controller
