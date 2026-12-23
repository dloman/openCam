// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Validation of MachineDefinition (RFC 0007). Rules are checked in the order listed in
// machine.h; the first broken rule is returned.
#include "engine/types/machine.h"

#include <cmath>
#include <cstddef>
#include <string_view>

namespace cam {
namespace {

constexpr double kUnitTol = 1e-9;
constexpr std::string_view kAddresses = "XYZABCUVW";

Status invalid(const std::string& message) {
  return makeError(ErrorCode::kInvalidArgument, "machine: " + message);
}

bool isUnit(Vec3 v) { return std::isfinite(norm(v)) && std::abs(norm(v) - 1.0) <= kUnitTol; }

const char* jointTypeName(JointType t) {
  switch (t) {
    case JointType::kFixed: return "fixed";
    case JointType::kLinear: return "linear";
    case JointType::kRotary: return "rotary";
  }
  return "?";
}

// Index of the link named `name`, or -1.
int findLink(const std::vector<Link>& links, const std::string& name) {
  for (std::size_t i = 0; i < links.size(); ++i)
    if (links[i].name == name) return static_cast<int>(i);
  return -1;
}

// Indices from link `i` up to the root, `i` first. Requires a valid, acyclic tree.
std::vector<int> pathToRoot(const std::vector<Link>& links, int i) {
  std::vector<int> path;
  while (i >= 0) {
    path.push_back(i);
    i = links[static_cast<std::size_t>(i)].parent.empty() ? -1 : findLink(links, links[static_cast<std::size_t>(i)].parent);
  }
  return path;
}

bool contains(const std::vector<int>& v, int x) {
  for (int e : v)
    if (e == x) return true;
  return false;
}

Status checkAxisAgrees(const MachineDefinition& m, char address, const LinearAxisLimits& limits) {
  for (const Link& l : m.links) {
    if (l.address != std::string(1, address)) continue;
    if (l.joint.type != JointType::kLinear)
      return invalid(std::string("joint addressed ") + address + " (link \"" + l.name + "\") must be linear");
    const Joint& j = l.joint;
    if (j.min != limits.min || j.max != limits.max || j.maxFeed != limits.maxFeed ||
        j.rapidRate != limits.rapidRate)
      return invalid(std::string("joint addressed ") + address + " (link \"" + l.name +
                     "\") disagrees with the machine's " + static_cast<char>(address - 'A' + 'a') +
                     " limits and rates");
  }
  return Status::Ok();
}

struct SideCounts {
  int toolRotaries = 0;
  int workpieceRotaries = 0;
  std::vector<int> path;  // links on the chain from spindle.link to workpieceLink (no common ancestor)
};

SideCounts sides(const MachineDefinition& m) {
  const std::vector<int> toolUp = pathToRoot(m.links, findLink(m.links, m.spindle.link));
  const std::vector<int> workUp = pathToRoot(m.links, findLink(m.links, m.workpieceLink));
  SideCounts c;
  for (int i : toolUp) {
    if (contains(workUp, i)) break;  // common ancestor: neither side
    c.path.push_back(i);
    if (m.links[static_cast<std::size_t>(i)].joint.type == JointType::kRotary) ++c.toolRotaries;
  }
  for (int i : workUp) {
    if (contains(toolUp, i)) break;
    c.path.push_back(i);
    if (m.links[static_cast<std::size_t>(i)].joint.type == JointType::kRotary) ++c.workpieceRotaries;
  }
  return c;
}

const char* kinematicTypeName(KinematicType t) {
  switch (t) {
    case KinematicType::kUnspecified: return "unspecified";
    case KinematicType::kThreeAxis: return "three-axis";
    case KinematicType::kFourAxisTable: return "four-axis table";
    case KinematicType::kTableTable: return "table-table";
    case KinematicType::kHeadHead: return "head-head";
    case KinematicType::kHeadTable: return "head-table";
  }
  return "?";
}

Status checkKinematicType(const MachineDefinition& m) {
  if (m.kinematicType == KinematicType::kUnspecified) return Status::Ok();
  int wantTool = 0, wantWork = 0;
  switch (m.kinematicType) {
    case KinematicType::kUnspecified: break;
    case KinematicType::kThreeAxis: break;
    case KinematicType::kFourAxisTable: wantWork = 1; break;
    case KinematicType::kTableTable: wantWork = 2; break;
    case KinematicType::kHeadHead: wantTool = 2; break;
    case KinematicType::kHeadTable: wantTool = 1; wantWork = 1; break;
  }
  const SideCounts c = sides(m);
  const std::string type = kinematicTypeName(m.kinematicType);
  if (c.toolRotaries != wantTool || c.workpieceRotaries != wantWork)
    return invalid("kinematic type " + type + " needs " + std::to_string(wantTool) +
                   " rotary joint(s) on the tool side and " + std::to_string(wantWork) +
                   " on the workpiece side; the tree has " + std::to_string(c.toolRotaries) + " and " +
                   std::to_string(c.workpieceRotaries));
  for (char a : std::string_view("XYZ")) {
    bool found = false;
    for (int i : c.path)
      if (m.links[static_cast<std::size_t>(i)].address == std::string(1, a)) found = true;
    if (!found)
      return invalid("kinematic type " + type + " needs a joint addressed " + std::string(1, a) +
                     " on the path from the spindle link to the workpiece link");
  }
  return Status::Ok();
}

}  // namespace

Status validate(const MachineDefinition& m) {
  if (m.links.empty()) return Status::Ok();
  const std::vector<Link>& links = m.links;

  // Names unique (and non-empty, so they can be referenced).
  for (std::size_t i = 0; i < links.size(); ++i) {
    if (links[i].name.empty()) return invalid("link " + std::to_string(i) + " has an empty name");
    for (std::size_t k = 0; k < i; ++k)
      if (links[k].name == links[i].name) return invalid("duplicate link name \"" + links[i].name + "\"");
  }

  // Exactly one root, named "base", with a fixed joint.
  int roots = 0;
  for (const Link& l : links)
    if (l.parent.empty()) ++roots;
  if (roots != 1) return invalid("the tree needs exactly one root link, found " + std::to_string(roots));
  const int base = findLink(links, "base");
  if (base < 0 || !links[static_cast<std::size_t>(base)].parent.empty())
    return invalid("the root link must be named \"base\"");
  if (links[static_cast<std::size_t>(base)].joint.type != JointType::kFixed)
    return invalid("the root link \"base\" must have a fixed joint");

  // Every parent exists.
  for (const Link& l : links)
    if (!l.parent.empty() && findLink(links, l.parent) < 0)
      return invalid("link \"" + l.name + "\" has a missing parent \"" + l.parent + "\"");

  // No cycles: every link reaches the root within links.size() steps.
  for (std::size_t i = 0; i < links.size(); ++i) {
    int at = static_cast<int>(i);
    std::size_t steps = 0;
    while (!links[static_cast<std::size_t>(at)].parent.empty()) {
      at = findLink(links, links[static_cast<std::size_t>(at)].parent);
      if (++steps > links.size()) return invalid("link \"" + links[i].name + "\" is in a cycle");
    }
  }

  // Addresses: valid letter, only on non-fixed joints, unique.
  for (std::size_t i = 0; i < links.size(); ++i) {
    const Link& l = links[i];
    if (l.address.empty()) continue;
    if (l.joint.type == JointType::kFixed)
      return invalid("link \"" + l.name + "\" has address " + l.address + " on a fixed joint");
    if (l.address.size() != 1 || kAddresses.find(l.address[0]) == std::string_view::npos)
      return invalid("link \"" + l.name + "\" has address \"" + l.address + "\"; expected one of X Y Z A B C U V W");
    for (std::size_t k = 0; k < i; ++k)
      if (links[k].address == l.address) return invalid("duplicate address " + l.address);
  }

  // Joints: unit axes, min <= max when limited, `continuous` only on rotary joints.
  for (const Link& l : links) {
    const Joint& j = l.joint;
    if (j.continuous && j.type != JointType::kRotary)
      return invalid("link \"" + l.name + "\": continuous is only allowed on rotary joints, not " +
                     jointTypeName(j.type));
    if (j.type == JointType::kFixed) continue;
    if (!isUnit(j.axis)) return invalid("link \"" + l.name + "\": joint axis is not a unit vector");
    if (!j.continuous && !(j.min <= j.max))
      return invalid("link \"" + l.name + "\": joint min must not exceed max");
  }

  // Spindle and workpiece links.
  if (findLink(links, m.spindle.link) < 0)
    return invalid("spindle link \"" + m.spindle.link + "\" does not exist");
  if (findLink(links, m.workpieceLink) < 0)
    return invalid("workpiece link \"" + m.workpieceLink + "\" does not exist");
  if (m.spindle.link == m.workpieceLink) return invalid("spindle link and workpiece link must differ");
  if (!isUnit(m.spindle.toolDirection)) return invalid("spindle tool direction is not a unit vector");

  // X/Y/Z joints agree with the linear limits posts read.
  if (Status s = checkAxisAgrees(m, 'X', m.x); !s.ok()) return s;
  if (Status s = checkAxisAgrees(m, 'Y', m.y); !s.ok()) return s;
  if (Status s = checkAxisAgrees(m, 'Z', m.z); !s.ok()) return s;

  // Bodies.
  for (std::size_t i = 0; i < m.bodies.size(); ++i) {
    const MachineBody& b = m.bodies[i];
    for (std::size_t k = 0; k < i; ++k)
      if (m.bodies[k].name == b.name) return invalid("duplicate body name \"" + b.name + "\"");
    if (findLink(links, b.link) < 0)
      return invalid("body \"" + b.name + "\" is carried by a missing link \"" + b.link + "\"");
    if (!isStructurallyValid(b.mesh)) return invalid("body \"" + b.name + "\" has a structurally invalid mesh");
    if (!b.placement.isValid()) return invalid("body \"" + b.name + "\" has an invalid placement frame");
  }

  return checkKinematicType(m);
}

bool hasKinematics(const MachineDefinition& machine) {
  return !machine.links.empty() && validate(machine).ok();
}

}  // namespace cam
