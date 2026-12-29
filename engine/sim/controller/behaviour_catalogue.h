// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// The fixed behaviour catalogue of RFC 0011 section 2: every behaviour the engine implements, the
// modal group and block rules it brings, the block words it reads, and the parameters a controller
// profile (hsim.controller/1, docs/formats/hsim-controller.md) must give for it. A profile maps
// codes to these names; a name that is not here is refused when the profile is read, so a profile
// can never ask for a meaning the engine does not implement.
//
// Also here: the parameter specs of the profile's "lexical" and "power_up" objects, and the alarm
// rules a setting may switch.
//
// Contract: static, ordered tables (deterministic iteration). Adding a behaviour or a parameter
// value changes what a hsim.controller/1 file may say, so it needs a new format version
// (docs/formats/hsim-controller.md "Version rules").
#pragma once

#include <string>
#include <string_view>
#include <vector>

namespace cam::sim::controller {

enum class ParamType {
  kEnum,             // one of `values` (a string)
  kBool,             // true / false
  kLength,           // mm, finite, >= 0
  kInteger,          // integer in [min, max]
  kIntRange,         // [lo, hi], integers in [min, max], lo <= hi
  kText,             // free text, not empty
  kLetters,          // upper-case letters A-Z, each once, not empty
  kEnumList,         // array of distinct `values`
  kCodePairs,        // array of "G80 G0": two codes, each listed in the profile's codes
  kCode,             // a code listed in the profile whose behaviour starts with one of `values`
  kRegister,         // a work offset name the profile's registers.work_offsets list
  kRegisterPattern,  // a register name pattern holding "{n}" once ("G154 P{n}")
  kSwitch,           // true, false, or "either" (an operator switch: both positions are checked)
};

const char* paramTypeName(ParamType type);

struct ParamSpec {
  std::string name;
  ParamType type = ParamType::kEnum;
  std::vector<std::string> values;  // kEnum / kEnumList: allowed values; kCode: behaviour prefixes
  bool settingAllowed = false;      // the value may be {"setting": "<name>"}
  bool unsetAllowed = true;         // the literal "unset" (not known: the code refuses at run time)
  bool required = true;
  long long min = 0, max = 0;       // kInteger, kIntRange bounds
};

struct BehaviourSpec {
  std::string name;                 // "motion.arc"; family = text before the first '.'
  std::string group;                // modal group ("" none): two codes of one group in a block conflict
  bool nonModal = false;            // counts against "one non-modal code per block" (G04, G10, G28, ...)
  std::string words;                // words it reads besides X Y Z F (e.g. "PQIJK"), a catalogue fact
  std::vector<ParamSpec> params;
  std::string summary;              // one line for people
};

// Every behaviour, in catalogue order. Includes the two special entries:
//   "refuse": the control has the code but hsim does not model it; params reason (text),
//             applies ("all" | "rotary_machines": on a machine without rotary axes the code is
//             treated as not listed), group (optional: the modal group the code belongs to, so a
//             same-group conflict in a block is found first, as on the control).
//   "unset":  the control has the code, its meaning is not confirmed (cannot verify).
const std::vector<BehaviourSpec>& behaviourCatalogue();
const BehaviourSpec* findBehaviour(std::string_view name);
std::string_view behaviourFamily(std::string_view name);  // "motion" for "motion.arc"

// The keys of the profile's "lexical" and "power_up" objects.
const std::vector<ParamSpec>& lexicalSpec();
const std::vector<ParamSpec>& powerUpSpec();

// Alarm rules a setting may switch on or off (settings.<name>.alarm.rule). Each is implemented by
// the engine; its on/off value is the setting's value in the machine file.
//   "h_must_match_t": the H word of G43 must equal the tool in the spindle (Haas Setting 15).
const std::vector<std::string>& alarmRules();

}  // namespace cam::sim::controller
