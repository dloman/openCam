// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// RFC 0011 card C5a: converts hsim setup files from version 3 to version 4, in place.
//
//   convert_v3_to_v4 [--profile PATH] [--check] FILE...
//
// FILE: *.machine.json or *.job.json (decided by the file's "schema"). Machine files name the
// profile at PATH (default controllers/haas_classic.controller.json, from the working directory),
// written into the file relative to the machine file. Each conversion is proved before anything is
// written (engine/sim/setup/convert_v3.h): the same dialect, the same job. A file already at
// version 4 is left alone. --check writes nothing and fails if any file would change.
//
// Run from the workspace root:
//   bazel run //tools/hsim:convert_v3_to_v4 -- fixtures/hsim/machines/test_vmc.machine.json
// (bazel run starts in the workspace root through BUILD_WORKSPACE_DIRECTORY.)
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "engine/sim/setup/convert_v3.h"

namespace fs = std::filesystem;
namespace su = ::cam::sim::setup;

namespace {

bool readText(const fs::path& path, std::string& out) {
  std::ifstream in(path, std::ios::binary);
  if (!in) return false;
  std::ostringstream s;
  s << in.rdbuf();
  out = s.str();
  return true;
}

bool writeText(const fs::path& path, const std::string& text) {
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  out << text;
  return static_cast<bool>(out);
}

int usage() {
  std::fprintf(stderr, "usage: convert_v3_to_v4 [--profile PATH] [--check] FILE...\n");
  return 2;
}

}  // namespace

int main(int argc, char** argv) {
  if (const char* ws = std::getenv("BUILD_WORKSPACE_DIRECTORY")) fs::current_path(ws);
  fs::path profile = "controllers/haas_classic.controller.json";
  bool check = false;
  std::vector<fs::path> files;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--profile" && i + 1 < argc) profile = argv[++i];
    else if (a == "--check") check = true;
    else if (!a.empty() && a[0] == '-') return usage();
    else files.emplace_back(a);
  }
  if (files.empty()) return usage();
  std::string profileText;
  if (!readText(profile, profileText)) {
    std::fprintf(stderr, "cannot read the controller profile %s\n", profile.string().c_str());
    return 1;
  }
  const fs::path profileAbs = fs::absolute(profile).lexically_normal();
  int failures = 0, changed = 0;
  for (const fs::path& file : files) {
    std::string text;
    if (!readText(file, text)) {
      std::fprintf(stderr, "%s: cannot read\n", file.string().c_str());
      ++failures;
      continue;
    }
    const bool machine = text.find("\"hsim.machine/") != std::string::npos;
    cam::Result<std::string> out = std::string();
    if (machine) {
      const fs::path dir = fs::absolute(file).lexically_normal().parent_path();
      const std::string rel = profileAbs.lexically_relative(dir).generic_string();
      out = su::convertMachineText(text, rel, profileText);
    } else {
      out = su::convertJobText(text);
    }
    if (!out.ok()) {
      std::fprintf(stderr, "%s: %s\n", file.string().c_str(), out.error().message.c_str());
      ++failures;
      continue;
    }
    if (out.value() == text) {
      std::printf("%s: already version 4\n", file.string().c_str());
      continue;
    }
    ++changed;
    if (check) {
      std::printf("%s: would be converted\n", file.string().c_str());
    } else if (!writeText(file, out.value())) {
      std::fprintf(stderr, "%s: cannot write\n", file.string().c_str());
      ++failures;
    } else {
      std::printf("%s: converted to version 4\n", file.string().c_str());
    }
  }
  return failures ? 1 : (check && changed ? 3 : 0);
}
