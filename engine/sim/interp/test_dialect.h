// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Test only. The Haas classic profile (haas_profile.h) compiled with setting values, for tests that
// build InterpOptions by hand. The interpreter has no setting defaults (RFC 0011 card C4), so each
// test states the settings it runs with: haasTestSettings() below, changed per test.
//
//   InterpOptions opt = haasTestOptions({{"d_offset_measure", setting("diameter")}});
//
// A setting name or value the profile does not accept fails the calling test (compile's message)
// and returns options without a dialect, which the interpreter refuses.
#pragma once

#include <memory>

#include "engine/sim/controller/dialect.h"
#include "engine/sim/interp/gcode_interpreter.h"

namespace cam::sim::testdialect {

// Setting values (SettingValue::of(const char*) would pick the bool overload).
controller::SettingValue setting(const char* text);
controller::SettingValue setting(double number);
controller::SettingValue setting(int number);
controller::SettingValue setting(bool value);
controller::SettingValue unsetSetting();

// The values the interpreter tests run with unless they change one: the meaning InterpOptions'
// former defaults had. Power-up units mm, G73 retract 0.5 mm, G83 clearance 1.0 mm, G83 retract
// above R 0, arc radius tolerance 0.002 mm, block delete switch on, subprogram nesting 4, one block
// without XY motion in cutter compensation, H must match T off; every setting that may be "unset"
// is unset.
controller::SettingValues haasTestSettings();

// haasTestSettings() with `changes` applied (a name not in the profile is a compile error).
std::shared_ptr<const controller::Dialect> haasTestDialect(const controller::SettingValues& changes = {});

// InterpOptions whose dialect is haasTestDialect(changes); every other field default.
InterpOptions haasTestOptions(const controller::SettingValues& changes = {});

// Recompiles `options.dialect` (the Haas profile) with its current setting values and `changes`
// (haasTestSettings() when it has no dialect). Other fields are kept.
void changeSettings(InterpOptions& options, const controller::SettingValues& changes);

}  // namespace cam::sim::testdialect
