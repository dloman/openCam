// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/setup/setup_test_data.h"

#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"

namespace cam::sim::setup::testdata {

std::string testMachineText() { return testing::readDataFile("fixtures/hsim/machines/test_vmc.machine.json"); }
std::string shopMachineText() { return testing::readDataFile("fixtures/hsim/machines/shop_haas_vmc.machine.json"); }
std::string jobText(const std::string& name) { return testing::readDataFile("fixtures/hsim/jobs/" + name + ".job.json"); }

std::string replaceOnce(const std::string& text, const std::string& from, const std::string& to, int line) {
  const std::size_t at = text.find(from);
  if (at == std::string::npos || text.find(from, at + 1) != std::string::npos) {
    testing::reportFailure(__FILE__, line, "test edit: '" + from + "' must occur exactly once");
    return text;
  }
  return text.substr(0, at) + to + text.substr(at + from.size());
}

Setup viseBasicSetup() {
  Setup s;
  auto m = parseMachineFile(testMachineText());
  auto j = parseJobFile(jobText("vise_basic"));
  if (!m.ok()) testing::reportFailure(__FILE__, __LINE__, m.error().message);
  if (!j.ok()) testing::reportFailure(__FILE__, __LINE__, j.error().message);
  if (m.ok()) s.machine = m.value();
  if (j.ok()) s.job = j.value();
  return s;
}

}  // namespace cam::sim::setup::testdata
