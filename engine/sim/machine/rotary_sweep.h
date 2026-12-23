// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Card V11 (RFC 0010 sections 2.1 and 2.2): contact check of a joint-space motion that may turn
// rotary joints, by sampling with a proven bound. Safety-critical: decides that a rotating
// motion cannot make contact.
//
// The CollisionWorld port sweeps translations only (RFC 0008: "callers sample rotations
// themselves"). This file samples, and proves that the samples miss nothing.
//
// 2.1 Displacement bound. Body b is carried by link L; the joints j_1..j_k on the path from the
// root to L move from q to q' along a path that is monotone in every joint (a straight
// joint-space segment, which is what a JointLeg is). For every point x of b and every
// configuration q(t) on the path:
//     |P(q(t)) x - P(q) x| <= sum_i rho_i |q_i(t) - q_i|
// with rho_i = |axis_i| (= 1) for a linear joint, and for a rotary joint an upper bound on the
// distance from axis i to any point of b over every configuration of the joints between i and L
// (downstream of i) in the leg's joint box. Proof (RFC 0010 2.1): move one joint at a time;
// every mixed configuration is in the joint box; turning joint i by a moves a point along a
// circle of radius <= rho_i (a chord <= rho_i |a|); moving a linear joint by a moves it |a|; the
// triangle inequality adds them. Joint i and the joints upstream of it carry axis i with the
// body, so only downstream joints change the distance from axis i to b.
//   displacementCoefficients() computes rho_i conservatively: b is enclosed in a ball (its local
//   box's circumscribed ball, placed by its link frame); each downstream joint, innermost first,
//   replaces the ball by a ball containing every image of it over the joint's range in the box
//   (linear: centre moved to the middle, radius + half the travel; rotary: the smaller of the
//   ball about the foot of the centre on the axis with radius dist + r, and the ball about the
//   centre turned to mid-range with radius r + dist * half the range, an arc-length bound);
//   rho_i = dist(centre, axis_i) + radius. The result is enlarged by 1e-9 relative + 1e-9 mm
//   for rounding.
//
// 2.2 Sampling rule. For a pair (a, b) on one step of a leg, delta = delta_a + delta_b, each the
// bound above over the step (linear in the step's parameter length, since the leg is a
// straight joint-space segment). Distance between solids is 1-Lipschitz in each body's
// displacement, and along a monotone path the bounds of two sub-steps add up to the step's, so
// for every t in [s_i, s_{i+1}]:
//     d(t) >= (d(s_i) + d(s_{i+1}) - delta) / 2.
// The leg is cut into n equal steps so that the largest pair delta per step is <= stepBound.
// At both ends of a step a CollisionWorld query runs at C = nearClearance + deltaStep / 2 +
// 2e-6 mm (port distance accuracy 1e-6 mm, so a reported distance d is used as d - 1e-6 and an
// unreported pair, distance > C by the port contract, as C). For each pair:
//   - a sample distance <= contactClearance is a contact (kContact) at that sample;
//   - a sample distance <= nearClearance is a near miss (kNearMiss) at that sample;
//   - if the lower bound between the samples is > nearClearance the step is clear for the pair;
//   - otherwise the step is halved (a query at its middle; the halves have delta / 2) until the
//     pair is resolved or delta < floor. At the floor: lower bound > contactClearance (contact
//     excluded) is a near miss reported with the lower bound as its distance; otherwise
//     "cannot verify" (kCannotVerify). Nothing is passed on an unresolved bound.
//   A pair never reported at either end of a step is farther than nearClearance on the whole
//   step (both lower bounds are C).
//
// Level 1 (skipping, never deciding a contact). Over a step every point of body b stays within
// delta_b of where it is at the step's start, so b stays inside its posed box at the start grown
// by delta_b (the box contains the body: localBox contains the geometry as the world holds it,
// up to the 0.1 mm margin below). If for every reportable pair the two grown boxes are separated
// on some axis by more than nearClearance + 0.1 mm, no pair can come within nearClearance on the
// step, so the step needs no query and is skipped. With SweepOptions::levelOne false nothing is
// skipped; the result is the same (tests compare the two).
//
// Pairs: two bodies with the same nonzero group, and pairs listed in `ignored`, are never
// reported (the caller added them to the world that way); every other pair is checked.
//
// Determinism: fixed sample parameters (k / n and midpoints), poses from KinematicModel (V10
// trig), pairs in id order, findings sorted by (leg, t, first id, second id). No unordered
// containers.
#pragma once

#include <string>
#include <utility>
#include <vector>

#include "engine/ports/collision_world.h"
#include "engine/sim/machine/kinematics.h"
#include "engine/types/frame.h"
#include "engine/types/ids.h"
#include "engine/types/mesh.h"
#include "engine/types/result.h"

namespace cam::sim::machine {

// A body of the world, as the sweep needs it.
struct SweepBody {
  CollisionBodyId id;
  int link = -1;           // KinematicModel link index that carries it
  Frame local;             // body coordinates -> link coordinates at the home pose
  Box3 localBox;           // body coordinates; contains the geometry given to the world
  int group = 0;           // group the body was added with
};

// One straight joint-space segment. Both ends give every address of the model.
struct JointLeg {
  JointValues from, to;
};

struct SweepOptions {
  double contactClearance = 0.0;   // mm: at or below is a contact (add any chord bound here)
  double nearClearance = 0.5;      // mm, >= contactClearance: at or below is a near miss
  double stepBound = 0.5;          // mm: largest pair delta per step (delta_max)
  double floor = 1e-3;             // mm: halving stops below this pair delta
  long long maxSamples = 2000000;  // queries per call; more: the call reports exhausted
  bool levelOne = true;            // grown-box skipping (see above)
};

enum class SweepOutcome { kNearMiss, kCannotVerify, kContact };

struct PairFinding {
  SweepOutcome outcome = SweepOutcome::kContact;
  CollisionBodyId first, second;   // first < second
  double distance = 0.0;           // at the sample; kCannotVerify / floor near miss: the lower bound
  bool measured = true;            // false: distance is the lower bound between two samples
  std::size_t leg = 0;
  double t = 0.0;                  // leg parameter of the sample (start of the unresolved step)
  JointValues at;                  // joint values there
  Vec3 pointFirst, pointSecond;    // closest points, machine frame (measured findings)
};

struct SweepStats {
  long long samples = 0;           // CollisionWorld queries
  long long steps = 0;             // steps of the legs (before halving)
  long long level1Skipped = 0;     // steps skipped by level 1
  long long refinements = 0;       // halvings
};

struct SweepResult {
  // Per pair the most severe outcome (contact, then cannot verify, then near miss), at its
  // first occurrence; sorted by (leg, t, first, second).
  std::vector<PairFinding> findings;
  bool exhausted = false;          // maxSamples reached: nothing after it was checked
  SweepStats stats;
};

// rho_i (2.1) for every address of the model (model.addresses() order) for a body on its link,
// over the joint box [lo, hi] (per address; lo <= hi). 0 for joints not on the body's root path.
Result<std::vector<double>> displacementCoefficients(const KinematicModel& model, const SweepBody& body,
                                                     const JointValues& lo, const JointValues& hi);

// Checks the legs in order (2.2). Poses every body (setPose) at each sample; the world is left
// at the last sample's poses. Errors: a port or kinematics error, or invalid input.
Result<SweepResult> sweepJointPath(const KinematicModel& model, CollisionWorld& world,
                                   const std::vector<SweepBody>& bodies,
                                   const std::vector<std::pair<CollisionBodyId, CollisionBodyId>>& ignored,
                                   const std::vector<JointLeg>& legs, const SweepOptions& options);

}  // namespace cam::sim::machine
