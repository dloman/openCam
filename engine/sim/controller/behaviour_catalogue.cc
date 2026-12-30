// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/controller/behaviour_catalogue.h"

namespace cam::sim::controller {
namespace {

using P = ParamSpec;
using T = ParamType;

P enumP(std::string name, std::vector<std::string> values, bool setting = false, bool unset = true) {
  P p;
  p.name = std::move(name);
  p.type = T::kEnum;
  p.values = std::move(values);
  p.settingAllowed = setting;
  p.unsetAllowed = unset;
  return p;
}
P boolP(std::string name, bool setting = false, bool unset = true) {
  P p;
  p.name = std::move(name);
  p.type = T::kBool;
  p.settingAllowed = setting;
  p.unsetAllowed = unset;
  return p;
}
P lengthP(std::string name) {
  P p;
  p.name = std::move(name);
  p.type = T::kLength;
  p.settingAllowed = true;
  return p;
}
P intP(std::string name, long long lo, long long hi, bool setting = false) {
  P p;
  p.name = std::move(name);
  p.type = T::kInteger;
  p.min = lo;
  p.max = hi;
  p.settingAllowed = setting;
  return p;
}
P rangeP(std::string name, long long lo, long long hi, bool unset = false) {
  P p;
  p.name = std::move(name);
  p.type = T::kIntRange;
  p.min = lo;
  p.max = hi;
  p.unsetAllowed = unset;
  return p;
}
P textP(std::string name, bool required = true) {
  P p;
  p.name = std::move(name);
  p.type = T::kText;
  p.unsetAllowed = false;
  p.required = required;
  return p;
}
P typed(std::string name, T type, std::vector<std::string> values = {}, bool unset = true) {
  P p;
  p.name = std::move(name);
  p.type = type;
  p.values = std::move(values);
  p.unsetAllowed = unset;
  return p;
}
P optional(P p) {
  p.required = false;
  return p;
}

// Shared parameter sets.
P dwellPUnits() { return enumP("p_without_decimal", {"milliseconds", "seconds"}, true); }
P blockWithoutXY() { return enumP("block_without_xy", {"drills"}); }
P shiftDirection() { return enumP("shift_direction", {"x_plus", "x_minus", "y_plus", "y_minus"}, true); }
P offsetStyle() { return enumP("style", {"persistent_through_reset", "fanuc", "yasnac"}, true); }
P stops() { return boolP("stops_spindle_and_coolant", false, false); }
P maxNesting() { return intP("max_nesting", 1, 20, true); }

BehaviourSpec B(std::string name, std::string group, bool nonModal, std::string words, std::vector<P> params,
                std::string summary) {
  return BehaviourSpec{std::move(name), std::move(group), nonModal, std::move(words), std::move(params),
                       std::move(summary)};
}

std::vector<BehaviourSpec> makeCatalogue() {
  std::vector<BehaviourSpec> c;
  // Motion.
  c.push_back(B("motion.rapid", "motion", false, "", {}, "rapid positioning (G0)"));
  c.push_back(B("motion.linear", "motion", false, "", {}, "linear feed move (G1)"));
  c.push_back(B("motion.arc", "motion", false, "IJKR",
                {enumP("direction", {"cw", "ccw"}, false, false), lengthP("tolerance")},
                "circular move: IJK incremental from the start, or R (negative R above 180 deg); the word along "
                "the plane normal is refused; end radius mismatch above `tolerance` is an alarm"));
  c.push_back(B("motion.cycle_cancel", "motion", false, "", {}, "cancels the canned cycle (G80)"));
  c.push_back(B("dwell", "", true, "P", {dwellPUnits()}, "dwell for P (G4)"));
  // Plane, units, distance, feed mode.
  c.push_back(B("plane.xy", "plane", false, "", {}, "XY plane (G17)"));
  c.push_back(B("plane.xz", "plane", false, "", {}, "XZ plane (G18)"));
  c.push_back(B("plane.yz", "plane", false, "", {}, "YZ plane (G19)"));
  c.push_back(B("units.inch", "units", false, "", {}, "inch input (G20); refused when the power-up units differ"));
  c.push_back(B("units.mm", "units", false, "", {}, "mm input (G21); refused when the power-up units differ"));
  c.push_back(B("distance.absolute", "distance", false, "", {}, "absolute positions (G90)"));
  c.push_back(B("distance.incremental", "distance", false, "", {}, "incremental positions, modal (G91)"));
  c.push_back(B("feed.per_minute", "feed_mode", false, "", {}, "feed per minute (G94)"));
  // Work offsets and coordinates.
  c.push_back(B("wcs.select", "work_offset", false, "", {typed("register", T::kRegister, {}, false)},
                "selects the named work offset (G54)"));
  c.push_back(B("wcs.select_indexed", "work_offset", false, "P",
                {enumP("word", {"P"}, false, false), rangeP("range", 1, 999),
                 typed("register", T::kRegisterPattern, {}, false), boolP("enabled", true)},
                "selects work offset `register` with n = the word's value in `range` (G154 P1..P99); refused "
                "unless `enabled`"));
  c.push_back(B("wcs.alias_range", "work_offset", false, "",
                {typed("register", T::kRegisterPattern, {}, false), intP("n_from", 0, 999)},
                "a code range naming work offsets: the first code of the range is n = `n_from` (G110-G129 = "
                "G154 P1..P20)"));
  c.push_back(B("machine_coords", "", true, "", {boolP("ignores_length_offset", true)},
                "non-modal rapid in machine coordinates (G53); refused in G91 and with other motion codes"));
  c.push_back(B("home.reference_return", "", true, "", {boolP("cancels_length_offset", true)},
                "reference return through the intermediate point to machine zero (G28)"));
  c.push_back(B("offset.program_set", "", true, "LP",
                {typed("l2_registers", T::kEnumList, {}, false), typed("l20_register", T::kRegisterPattern, {}, false),
                 rangeP("l20_range", 1, 999)},
                "sets offsets from the program (G10): L2 P1..Pn the work offsets `l2_registers`, L20 the indexed "
                "bank, L10/L11/L12/L13 H geometry/wear and D geometry/wear"));
  c.push_back(B("offset.local_shift", "", true, "", {offsetStyle()}, "local coordinate shift (G52)"));
  c.push_back(B("offset.coordinate_set", "", true, "", {offsetStyle()}, "coordinate system set (G92)"));
  // Tool length and cutter compensation.
  c.push_back(B("length.positive", "length", false, "H", {}, "tool length compensation + (G43, H required)"));
  c.push_back(B("length.cancel", "length", false, "", {}, "tool length compensation cancel (G49)"));
  c.push_back(B("comp.cancel", "comp", false, "", {}, "cutter compensation cancel (G40)"));
  for (const char* side : {"left", "right"})
    c.push_back(B(std::string("comp.") + side, "comp", false, "D",
                  {enumP("d_measure", {"radius", "diameter"}, true), enumP("startup", {"type_a", "type_b"}, true),
                   enumP("style", {"fanuc", "yasnac"}, true), intP("max_non_plane_blocks", 0, 10, true)},
                  std::string("cutter compensation ") + side + " (G17 only; Fanuc-style geometry)"));
  // Canned cycles (shared: cycle state, R and Z, L0/L1, G17 only, refused in G91).
  c.push_back(B("cycle.drill", "motion", false, "RL", {blockWithoutXY()}, "drill (G81)"));
  c.push_back(B("cycle.drill_dwell", "motion", false, "RLP", {blockWithoutXY(), dwellPUnits()},
                "drill with dwell at the bottom (G82)"));
  c.push_back(B("cycle.peck_chip_break", "motion", false, "RLPQIJK", {blockWithoutXY(), lengthP("retract"), dwellPUnits()},
                "high-speed peck: Q or I/J/K, retract `retract` after each peck (G73)"));
  c.push_back(B("cycle.peck_full_retract", "motion", false, "RLPQIJK",
                {blockWithoutXY(), lengthP("reapproach_clearance"), lengthP("retract_above_r"), dwellPUnits()},
                "peck to R after each peck: Q or I/J/K (G83)"));
  c.push_back(B("cycle.tap_rigid", "motion", false, "RL", {blockWithoutXY(), enumP("hand", {"right", "left"}, false, false)},
                "rigid tap: reverses the spindle at the bottom (G84 right, G74 left)"));
  c.push_back(B("cycle.fine_bore", "motion", false, "RLPQIJ", {blockWithoutXY(), shiftDirection(), dwellPUnits()},
                "fine bore: oriented stop, shift by Q in `shift_direction` or by I/J, rapid out (G76)"));
  c.push_back(B("cycle.back_bore", "motion", false, "RLQIJ", {blockWithoutXY(), shiftDirection()},
                "back bore: R is the bottom, Z above it, G98 only (G77)"));
  c.push_back(B("cycle.ream", "motion", false, "RL", {blockWithoutXY()}, "bore in and feed out (G85)"));
  c.push_back(B("cycle.bore_stop", "motion", false, "RL", {blockWithoutXY()},
                "bore, spindle stop, rapid out (G86)"));
  c.push_back(B("cycle.bore_dwell", "motion", false, "RLP", {blockWithoutXY(), dwellPUnits()},
                "bore, dwell, feed out (G89)"));
  c.push_back(B("cycle.return_initial", "cycle_return", false, "", {}, "cycle returns to the initial level (G98)"));
  c.push_back(B("cycle.return_r", "cycle_return", false, "", {}, "cycle returns to R (G99)"));
  // Patterns and pockets.
  c.push_back(B("pattern.bolt_circle", "", true, "IJKL", {}, "bolt hole circle with the active cycle (G70)"));
  c.push_back(B("pattern.bolt_arc", "", true, "IJKL", {}, "bolt hole arc with the active cycle (G71)"));
  c.push_back(B("pattern.bolt_line", "", true, "IJKL",
                {enumP("first_hole", {"at_start_point", "one_spacing_from_start"}, true)},
                "bolt holes along a line with the active cycle (G72)"));
  c.push_back(B("pocket.circular", "", true, "IKQDL",
                {enumP("direction", {"cw", "ccw"}, false, false), enumP("path", {"semicircle_lead_in"}, true),
                 // How the D word's register is measured; absent = unset (D other than D0 refused).
                 optional(enumP("d_measure", {"radius", "diameter"}, true))},
                "circular pocket, I-only form (G12 cw, G13 ccw); D<n> other than D0 reduces the radius by the "
                "tool radius"));
  // Program flow and subprograms.
  c.push_back(B("program.stop", "", false, "", {stops()}, "program stop (M0)"));
  c.push_back(B("program.optional_stop", "", false, "", {enumP("switch", {"off", "on"}, true), stops()},
                "optional stop: acts as program.stop with the switch on (M1)"));
  c.push_back(B("program.end", "", false, "", {}, "program end (M2, M30)"));
  c.push_back(B("call.local_label", "", false, "PL",
                {enumP("label_word", {"P"}, false, false), enumP("repeat_word", {"L"}, false, false), maxNesting()},
                "calls the block labelled N<P> of the running program, L times (M97)"));
  c.push_back(B("call.program", "", false, "PL",
                {enumP("label_word", {"P"}, false, false), enumP("repeat_word", {"L"}, false, false), maxNesting()},
                "calls program O<P>, L times; its O header must match (M98)"));
  c.push_back(B("call.return", "", false, "", {}, "returns from a call (M99); M99 P and M99 in the main program refused"));
  // Spindle, coolant, tool.
  c.push_back(B("spindle.cw", "", false, "", {}, "spindle clockwise (M3)"));
  c.push_back(B("spindle.ccw", "", false, "", {}, "spindle counter-clockwise (M4)"));
  c.push_back(B("spindle.stop", "", false, "", {}, "spindle stop (M5); the orientation is not kept"));
  c.push_back(B("spindle.orient", "", false, "", {}, "spindle orient: stopped at its oriented position (M19)"));
  c.push_back(B("coolant.flood_on", "", false, "", {textP("event_text")}, "flood coolant on (M8)"));
  c.push_back(B("coolant.flood_off", "", false, "",
                {textP("event_text"), typed("off_stops", T::kEnumList, {"flood", "through_spindle"}, false)},
                "flood coolant off (M9): stops the coolants listed in `off_stops`"));
  c.push_back(B("coolant.through_spindle_on", "", false, "", {textP("event_text")}, "through-spindle coolant on (M88)"));
  c.push_back(B("coolant.through_spindle_off", "", false, "",
                {textP("event_text"), typed("off_stops", T::kEnumList, {"flood", "through_spindle"}, false)},
                "through-spindle coolant off (M89)"));
  c.push_back(B("tool.change", "", false, "",
                {boolP("alone_in_block", false, false), enumP("skip_same_tool", {"off", "on"}, true),
                 enumP("xy_move", {"stay", "tool_change_position"}, true), stops()},
                "tool change to the selected T (M6)"));
  // Notes that do not change the path.
  c.push_back(B("lookahead.limit", "", false, "P", {rangeP("p_range", 0, 999)}, "look-ahead limit, a note (G103)"));
  c.push_back(B("smoothing.note", "", false, "P", {rangeP("p_range", 0, 999)},
                "smoothing level, a note; P required; corner rounding not modelled (G187)"));
  // Special entries.
  c.push_back(B("refuse", "", false, "",
                {textP("reason"), optional(enumP("applies", {"all", "rotary_machines"}, false, false)),
                 optional(enumP("group", {"motion", "plane", "units", "distance", "feed_mode", "work_offset", "length",
                                          "comp", "cycle_return"},
                                false, false))},
                "the control has the code; hsim does not model it (cannot verify, with `reason`)"));
  c.push_back(B("unset", "", false, "", {}, "the control has the code; its meaning is not confirmed (cannot verify)"));
  return c;
}

}  // namespace

const char* paramTypeName(ParamType type) {
  switch (type) {
    case T::kEnum: return "one of the listed values";
    case T::kBool: return "true or false";
    case T::kLength: return "a length in mm";
    case T::kInteger: return "an integer";
    case T::kIntRange: return "[low, high] integers";
    case T::kText: return "text";
    case T::kLetters: return "upper-case letters";
    case T::kEnumList: return "an array of names";
    case T::kCodePairs: return "an array of \"<code> <code>\" strings";
    case T::kCode: return "a code listed in codes";
    case T::kRegister: return "a work offset name from registers.work_offsets";
    case T::kRegisterPattern: return "a register pattern with {n}";
    case T::kSwitch: return "true, false or \"either\"";
  }
  return "?";
}

const std::vector<BehaviourSpec>& behaviourCatalogue() {
  static const std::vector<BehaviourSpec> c = makeCatalogue();
  return c;
}

const BehaviourSpec* findBehaviour(std::string_view name) {
  for (const BehaviourSpec& b : behaviourCatalogue())
    if (b.name == name) return &b;
  return nullptr;
}

std::string_view behaviourFamily(std::string_view name) { return name.substr(0, name.find('.')); }

const std::vector<ParamSpec>& lexicalSpec() {
  static const std::vector<ParamSpec> s = [] {
    std::vector<ParamSpec> v;
    v.push_back(typed("comments", T::kEnumList, {"parentheses", "semicolon_to_end"}));
    v.push_back(enumP("program_delimiter", {"percent_line"}));
    v.push_back(enumP("block_delete", {"leading_slash"}));
    P sw = typed("block_delete_switch", T::kSwitch);
    sw.settingAllowed = true;
    v.push_back(sw);
    v.push_back(typed("letters", T::kLetters));
    v.push_back(enumP("rotary_letters", {"machine_rotary_axes", "none"}));
    v.push_back(typed("length_letters", T::kLetters));
    v.push_back(enumP("length_word_without_decimal", {"refuse"}));
    v.push_back(enumP("rotary_word_without_decimal", {"refuse"}));
    v.push_back(intP("m_codes_per_block", 1, 10));
    v.push_back(enumP("m_code_timing", {"after_motion"}));
    v.push_back(enumP("group_conflict", {"refuse"}));
    v.push_back(typed("group_conflict_exceptions", T::kCodePairs));
    v.push_back(typed("serial_output_keyword", T::kLetters));
    v.push_back(enumP("serial_output_form", {"plain_text_only"}));
    v.push_back(enumP("feed_word_without_decimal", {"warn_once"}));
    P label = textP("feed_word_without_decimal_label");
    label.unsetAllowed = true;
    v.push_back(label);
    return v;
  }();
  return s;
}

const std::vector<ParamSpec>& powerUpSpec() {
  static const std::vector<ParamSpec> s = [] {
    std::vector<ParamSpec> v;
    v.push_back(typed("motion", T::kCode, {"motion.rapid", "motion.linear"}));
    v.push_back(typed("plane", T::kCode, {"plane."}));
    v.push_back(typed("distance", T::kCode, {"distance."}));
    v.push_back(typed("feed_mode", T::kCode, {"feed."}));
    v.push_back(typed("cycle_return", T::kCode, {"cycle.return_"}));
    v.push_back(typed("comp", T::kCode, {"comp.cancel"}));
    v.push_back(typed("length", T::kCode, {"length.cancel"}));
    v.push_back(typed("work_offset", T::kRegister));
    v.push_back(enumP("units", {"mm", "inch"}, true));
    return v;
  }();
  return s;
}

const std::vector<std::string>& alarmRules() {
  static const std::vector<std::string> r = {"h_must_match_t"};
  return r;
}

}  // namespace cam::sim::controller
