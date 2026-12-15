# 0001 Spine decisions

Status: accepted. Date: 2026-11-06.

1. **C++20, no std::expected.** (Build moved to C++23 by 0003; `Result<T>` stays.) `Result<T>`/`Status` in `engine/types/result.h` stand in until
   the toolchains on all platforms are moved to C++23.
2. **Own test wrapper.** `engine/testing/cam_test.h` provides the macros; it can be re-pointed at
   GoogleTest later without touching tests (dependency isolation policy).
3. **ParamSet instead of JSON in ports.** Operation parameters use `cam::ParamSet` so no JSON
   library type crosses an interface; the project file codec converts.
4. **Core C API returns JSON text in v1.** Simple for the Flutter prototype; a binary channel for
   large toolpaths and meshes is added with viewport integration (M2), as API version 2.
5. **Fakes are exact and narrow.** Each fake supports a documented subset and returns
   `kUnsupported` outside it, so tests never silently pass on unsupported input.
6. **Material is half-open in Z** for sections: a section exactly at a top face is empty.
7. **Region orientation:** outer loops CCW, holes CW; all backends must follow it.
