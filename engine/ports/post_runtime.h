// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Port: post-processor runtime (runs a post script over a CLData stream).
//
// Backend: embedded CPython (package O2, decision 0004). Posts are Python and live in
// post/posts/<name>.
//
// Contract
//   Output: complete NC program text, '\n' line endings (the writer converts for the control).
//   Determinism: same stream + post + properties + machine -> byte-identical output.
//   Errors: kParse for script errors, kUnsupported when the post rejects a record
//           (for example an arc plane the control cannot do), with record index in the message.
//   Guardrail: post scripts get no file, network, or process access and may import only
//           approved modules. Posts are trusted code; this is not a security boundary
//           (decision 0004).
#pragma once

#include <map>
#include <string>
#include <vector>

#include "engine/ports/cldata.h"
#include "engine/types/machine.h"
#include "engine/types/result.h"

namespace cam {

using PostProperties = std::map<std::string, std::string>;  // user-editable post options

struct PostOutput {
  std::string program;
  std::vector<std::string> warnings;
};

class PostRuntime {
 public:
  virtual ~PostRuntime() = default;
  // Load a post script by path; a runtime holds one post at a time.
  virtual Status load(const std::string& postPath) = 0;
  virtual Result<PostOutput> run(const cldata::Stream& stream, const MachineDefinition& machine,
                                 const PostProperties& properties) const = 0;
};

}  // namespace cam
