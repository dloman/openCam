// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Test helpers for engine/sim/setup: fixture texts from fixtures/hsim and exact text edits.
#pragma once

#include <string>

#include "engine/sim/setup/prerun_check.h"

namespace cam::sim::setup::testdata {

std::string testMachineText();     // fixtures/hsim/v3/test_vmc.machine.json (the /3 original)
std::string shopMachineText();     // fixtures/hsim/v3/shop_haas_vmc.machine.json (the /3 original)
std::string jobText(const std::string& name);  // fixtures/hsim/v3/<name>.job.json (the /3 original)

// `text` with the single occurrence of `from` replaced by `to`. Reports a test failure (and
// returns `text` unchanged) unless `from` occurs exactly once.
std::string replaceOnce(const std::string& text, const std::string& from, const std::string& to, int line);
#define REPLACE(text, from, to) ::cam::sim::setup::testdata::replaceOnce((text), (from), (to), __LINE__)

// test_vmc + vise_basic, parsed (test failure if either does not load).
Setup viseBasicSetup();

}  // namespace cam::sim::setup::testdata
