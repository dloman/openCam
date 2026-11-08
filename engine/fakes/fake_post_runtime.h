// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// FakePostRuntime: prints one line per CLData record. For packages that need "some G-code-like
// text" before the real post runtime (O2) exists. Not a valid NC program.
#pragma once

#include "engine/ports/post_runtime.h"

namespace cam::fakes {

class FakePostRuntime final : public PostRuntime {
 public:
  Status load(const std::string& postPath) override;
  Result<PostOutput> run(const cldata::Stream& stream, const MachineDefinition& machine,
                         const PostProperties& properties) const override;

 private:
  bool loaded_ = false;
};

}  // namespace cam::fakes
