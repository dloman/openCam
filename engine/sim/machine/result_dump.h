// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V4: canonical text form of a MachineSimResult, for comparing whole results (tests of
// the fast paths against the reference path, before/after dumps of benchmarks). Every field is
// written; doubles as %a (exact bits, NaN and infinity spelled out), so two dumps are equal if
// and only if the results are equal field by field. Not a file format: no stability promise.
#pragma once

#include <string>

#include "engine/sim/machine/machine_sim.h"

namespace cam::sim::machine {

std::string dumpResult(const MachineSimResult& result);

}  // namespace cam::sim::machine
