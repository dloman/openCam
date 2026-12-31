// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// RFC 0011 card C5a: version 3 setup files to version 4, text in, text out (no I/O; the command
// line tool tools/hsim:convert_v3_to_v4 reads and writes the files).
//
// Machine files: read as version 3, converted with toVersion4 (the Haas classic profile at
// `profilePath`, relative to the machine file), written with writeMachineFile (its canonical
// layout). The conversion is proved, not trusted: the /4 text is read back, `profileText` (the
// profile file at profilePath) is attached, and its dialect must equal the /3 file's (block delete
// "either" included), and the /4 text must write back to itself. A /3 file whose controller is not
// "haas" has no /4 form (kUnsupported, toVersion4's message).
//
// Job files: a version 4 job file is a version 3 one with more allowed (other register names,
// work_offset_pose_deg), so the conversion changes only the schema line and keeps the file's
// layout and units (an inch job stays inch). Proved the same way: the /4 text reads, and writes
// the same bytes as the /3 text.
//
// A file that is already version 4 comes back unchanged. Errors name the file kind ("machine:",
// "job:") as the readers do.
#pragma once

#include <string>
#include <string_view>

#include "engine/types/result.h"

namespace cam::sim::setup {

Result<std::string> convertMachineText(std::string_view v3Text, const std::string& profilePath,
                                       std::string_view profileText);

Result<std::string> convertJobText(std::string_view v3Text);

}  // namespace cam::sim::setup
