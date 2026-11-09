// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/cldata/jsonl_codec.h"

#include <istream>
#include <ostream>
#include <string>

#include "engine/cldata/json.h"

namespace cam::cldata {
namespace {

using json::Array;
using json::Object;
using json::Value;

template <class... Ts> struct Overloaded : Ts... { using Ts::operator()...; };
template <class... Ts> Overloaded(Ts...) -> Overloaded<Ts...>;

// --- enum <-> string tables ---------------------------------------------------------
template <class E> struct EnumName { E value; const char* name; };

constexpr EnumName<Plane> kPlanes[] = {{Plane::kXY, "xy"}, {Plane::kXZ, "xz"}, {Plane::kYZ, "yz"}};
constexpr EnumName<MoveType> kMoveTypes[] = {
    {MoveType::kRapid, "rapid"},   {MoveType::kCutting, "cutting"}, {MoveType::kLeadIn, "lead_in"},
    {MoveType::kLeadOut, "lead_out"}, {MoveType::kRamp, "ramp"},   {MoveType::kPlunge, "plunge"},
    {MoveType::kLink, "link"},     {MoveType::kRetract, "retract"}};
constexpr EnumName<Coolant> kCoolants[] = {{Coolant::kOff, "off"},   {Coolant::kFlood, "flood"},
                                           {Coolant::kMist, "mist"}, {Coolant::kAir, "air"},
                                           {Coolant::kThroughTool, "through_tool"}};
constexpr EnumName<CutterShape> kShapes[] = {
    {CutterShape::kFlat, "flat"},           {CutterShape::kBall, "ball"},
    {CutterShape::kBull, "bull"},           {CutterShape::kChamfer, "chamfer"},
    {CutterShape::kSpotDrill, "spot_drill"}, {CutterShape::kDrill, "drill"},
    {CutterShape::kTap, "tap"},             {CutterShape::kThreadMill, "thread_mill"},
    {CutterShape::kFaceMill, "face_mill"}};
constexpr EnumName<CycleType> kCycles[] = {
    {CycleType::kDrill, "drill"},           {CycleType::kDrillDwell, "drill_dwell"},
    {CycleType::kPeckFull, "peck_full"},     {CycleType::kPeckChipBreak, "peck_chip_break"},
    {CycleType::kTapRight, "tap_right"},     {CycleType::kTapLeft, "tap_left"},
    {CycleType::kBoreFeedOut, "bore_feed_out"}};

template <class E, std::size_t N>
const char* nameOf(const EnumName<E> (&table)[N], E v) {
  for (const auto& e : table)
    if (e.value == v) return e.name;
  return "unknown";
}

// --- writing -------------------------------------------------------------------------
Value vec(Vec3 p) { return Array{p.x, p.y, p.z}; }
Value vec(Vec2 p) { return Array{p.x, p.y}; }

Value cutterJson(const Cutter& c) {
  return Object{{"shape", nameOf(kShapes, c.shape)}, {"diameter", c.diameter},
                {"corner_radius", c.cornerRadius},   {"tip_diameter", c.tipDiameter},
                {"tip_angle", c.tipAngle},           {"flute_length", c.fluteLength},
                {"shoulder_length", c.shoulderLength}, {"shank_diameter", c.shankDiameter},
                {"overall_length", c.overallLength}, {"flutes", c.flutes},
                {"thread_pitch", c.threadPitch}};
}

Value toJson(const Record& r) {
  return std::visit(
      Overloaded{
          [](const ProgramStart& p) -> Value {
            return Object{{"t", "program_start"}, {"name", p.programName}, {"comment", p.comment}, {"metric", p.metric}};
          },
          [](const SectionStart& s) -> Value {
            return Object{{"t", "section_start"}, {"op_id", s.operationId}, {"op_name", s.operationName},
                          {"wcs", s.workOffset}, {"plane", nameOf(kPlanes, s.plane)}};
          },
          [](const ToolChange& t) -> Value {
            return Object{{"t", "tool_change"}, {"number", t.toolNumber}, {"h", t.lengthOffset},
                          {"d", t.diameterOffset}, {"desc", t.description}, {"cutter", cutterJson(t.cutter)}};
          },
          [](const Spindle& s) -> Value { return Object{{"t", "spindle"}, {"rpm", s.rpm}, {"cw", s.clockwise}}; },
          [](const CoolantRecord& c) -> Value { return Object{{"t", "coolant"}, {"mode", nameOf(kCoolants, c.mode)}}; },
          [](const Rapid& m) -> Value { return Object{{"t", "rapid"}, {"to", vec(m.to)}}; },
          [](const Linear& m) -> Value {
            return Object{{"t", "linear"}, {"to", vec(m.to)}, {"f", m.feed}, {"type", nameOf(kMoveTypes, m.type)}};
          },
          [](const Circular& m) -> Value {
            return Object{{"t", "circular"}, {"to", vec(m.to)}, {"center", vec(m.center)},
                          {"plane", nameOf(kPlanes, m.plane)}, {"ccw", m.ccw}, {"turns", m.turns},
                          {"f", m.feed}, {"type", nameOf(kMoveTypes, m.type)}};
          },
          [](const Cycle& c) -> Value {
            Array pts;
            for (const auto& p : c.points) pts.push_back(vec(p));
            return Object{{"t", "cycle"}, {"type", nameOf(kCycles, c.type)}, {"clearance_z", c.clearanceZ},
                          {"retract_z", c.retractZ}, {"bottom_z", c.bottomZ}, {"peck", c.peck},
                          {"dwell", c.dwell}, {"f", c.feed}, {"return_to_clearance", c.returnToClearance},
                          {"points", pts}};
          },
          [](const Dwell& d) -> Value { return Object{{"t", "dwell"}, {"s", d.seconds}}; },
          [](const Comment& c) -> Value { return Object{{"t", "comment"}, {"text", c.text}}; },
          [](const SectionEnd&) -> Value { return Object{{"t", "section_end"}}; },
          [](const ProgramEnd&) -> Value { return Object{{"t", "program_end"}}; },
      },
      r);
}

// --- reading -------------------------------------------------------------------------
// Field accessors report the missing or mistyped field; `line` is set by the caller.
class Fields {
 public:
  explicit Fields(const Object& o) : o_(o) {}
  const Error* error() const { return err_.code == ErrorCode::kInternal && err_.message.empty() ? nullptr : &err_; }

  double num(const char* k) {
    const Value* v = get(k);
    if (v && v->isNumber()) return v->number();
    bad(k, "number");
    return 0.0;
  }
  int integer(const char* k) { return static_cast<int>(num(k)); }
  bool boolean(const char* k) {
    const Value* v = get(k);
    if (v && v->isBool()) return v->boolean();
    bad(k, "boolean");
    return false;
  }
  std::string str(const char* k) {
    const Value* v = get(k);
    if (v && v->isString()) return v->string();
    bad(k, "string");
    return {};
  }
  Vec3 vec3(const char* k) {
    const Value* v = get(k);
    if (v && v->isArray() && v->array().size() == 3 && v->array()[0].isNumber() &&
        v->array()[1].isNumber() && v->array()[2].isNumber())
      return {v->array()[0].number(), v->array()[1].number(), v->array()[2].number()};
    bad(k, "[x,y,z]");
    return {};
  }
  template <class E, std::size_t N>
  E enumeration(const char* k, const EnumName<E> (&table)[N]) {
    const std::string s = str(k);
    for (const auto& e : table)
      if (s == e.name) return e.value;
    if (!error()) bad(k, "known name");
    return table[0].value;
  }
  const Value* get(const char* k) const {
    auto it = o_.find(k);
    return it == o_.end() ? nullptr : &it->second;
  }

 private:
  void bad(const char* k, const char* type) {
    if (!error()) err_ = makeError(ErrorCode::kParse, std::string("field '") + k + "' must be " + type);
  }
  const Object& o_;
  Error err_{ErrorCode::kInternal, ""};
};

Result<Cutter> cutterFrom(const Object& o) {
  Fields f(o);
  Cutter c;
  c.shape = f.enumeration("shape", kShapes);
  c.diameter = f.num("diameter");
  c.cornerRadius = f.num("corner_radius");
  c.tipDiameter = f.num("tip_diameter");
  c.tipAngle = f.num("tip_angle");
  c.fluteLength = f.num("flute_length");
  c.shoulderLength = f.num("shoulder_length");
  c.shankDiameter = f.num("shank_diameter");
  c.overallLength = f.num("overall_length");
  c.flutes = f.integer("flutes");
  c.threadPitch = f.num("thread_pitch");
  if (const Error* e = f.error()) return makeError(ErrorCode::kParse, "cutter: " + e->message);
  return c;
}

Result<Record> fromJson(const Object& o) {
  Fields f(o);
  const std::string t = f.str("t");
  Record r;
  if (t == "program_start") r = ProgramStart{f.str("name"), f.str("comment"), f.boolean("metric")};
  else if (t == "section_start")
    r = SectionStart{f.str("op_id"), f.str("op_name"), f.str("wcs"), f.enumeration("plane", kPlanes)};
  else if (t == "tool_change") {
    ToolChange tc{f.integer("number"), f.integer("h"), f.integer("d"), f.str("desc"), {}};
    const Value* cv = f.get("cutter");
    if (!cv || !cv->isObject()) return makeError(ErrorCode::kParse, "field 'cutter' must be an object");
    auto cutter = cutterFrom(cv->object());
    if (!cutter.ok()) return cutter.error();
    tc.cutter = cutter.value();
    r = tc;
  } else if (t == "spindle") r = Spindle{f.num("rpm"), f.boolean("cw")};
  else if (t == "coolant") r = CoolantRecord{f.enumeration("mode", kCoolants)};
  else if (t == "rapid") r = Rapid{f.vec3("to")};
  else if (t == "linear") r = Linear{f.vec3("to"), f.num("f"), f.enumeration("type", kMoveTypes)};
  else if (t == "circular")
    r = Circular{f.vec3("to"), f.vec3("center"), f.enumeration("plane", kPlanes), f.boolean("ccw"),
                 f.integer("turns"), f.num("f"), f.enumeration("type", kMoveTypes)};
  else if (t == "cycle") {
    Cycle c;
    c.type = f.enumeration("type", kCycles);
    c.clearanceZ = f.num("clearance_z");
    c.retractZ = f.num("retract_z");
    c.bottomZ = f.num("bottom_z");
    c.peck = f.num("peck");
    c.dwell = f.num("dwell");
    c.feed = f.num("f");
    c.returnToClearance = f.boolean("return_to_clearance");
    const Value* pts = f.get("points");
    if (!pts || !pts->isArray()) return makeError(ErrorCode::kParse, "field 'points' must be an array");
    for (const auto& p : pts->array()) {
      if (!p.isArray() || p.array().size() != 2 || !p.array()[0].isNumber() || !p.array()[1].isNumber())
        return makeError(ErrorCode::kParse, "cycle point must be [x,y]");
      c.points.push_back({p.array()[0].number(), p.array()[1].number()});
    }
    r = c;
  } else if (t == "dwell") r = Dwell{f.num("s")};
  else if (t == "comment") r = Comment{f.str("text")};
  else if (t == "section_end") r = SectionEnd{};
  else if (t == "program_end") r = ProgramEnd{};
  else if (!f.error()) return makeError(ErrorCode::kParse, "unknown record type '" + t + "'");
  if (const Error* e = f.error()) return *e;
  return r;
}

}  // namespace

Status JsonLinesCodec::write(const Stream& stream, std::ostream& out) const {
  out << json::write(Object{{"t", "cldata"}, {"version", kCLDataVersion}}) << '\n';
  for (const auto& r : stream) out << json::write(toJson(r)) << '\n';
  if (!out) return makeError(ErrorCode::kIo, "cldata: write failed");
  return Status::Ok();
}

Result<Stream> JsonLinesCodec::read(std::istream& in) const {
  Stream s;
  std::string line;
  int lineNo = 0;
  bool header = false;
  while (std::getline(in, line)) {
    ++lineNo;
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty()) continue;
    auto v = json::parse(line);
    if (!v.ok() || !v.value().isObject())
      return makeError(ErrorCode::kParse, "cldata line " + std::to_string(lineNo) + ": " +
                                              (v.ok() ? std::string("not an object") : v.error().message));
    const Object& o = v.value().object();
    if (!header) {
      auto t = o.find("t");
      auto ver = o.find("version");
      if (t == o.end() || !t->second.isString() || t->second.string() != "cldata" || ver == o.end() ||
          !ver->second.isNumber())
        return makeError(ErrorCode::kParse, "cldata line 1: missing header");
      if (static_cast<int>(ver->second.number()) != kCLDataVersion)
        return makeError(ErrorCode::kUnsupported, "cldata: unsupported version " +
                                                      json::formatNumber(ver->second.number()));
      header = true;
      continue;
    }
    auto rec = fromJson(o);
    if (!rec.ok())
      return makeError(ErrorCode::kParse, "cldata line " + std::to_string(lineNo) + ": " + rec.error().message);
    s.push_back(std::move(rec).value());
  }
  if (!header) return makeError(ErrorCode::kParse, "cldata: empty input");
  return s;
}

}  // namespace cam::cldata
