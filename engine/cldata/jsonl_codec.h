// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// CLData codec: JSON Lines, one record per line, preceded by a header line
//   {"t":"cldata","version":1}
// Contract (engine/ports/cldata.h): write -> read is lossless for every field; output is
// deterministic (sorted keys, shortest round-trip numbers, '\n' line endings).
#pragma once

#include "engine/ports/cldata.h"

namespace cam::cldata {

class JsonLinesCodec final : public Codec {
 public:
  Status write(const Stream& stream, std::ostream& out) const override;
  Result<Stream> read(std::istream& in) const override;
};

}  // namespace cam::cldata
