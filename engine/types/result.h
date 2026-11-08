// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Error handling across ports: no exceptions cross a port boundary.
// Adapters catch library exceptions and return Result / Status.
#pragma once

#include <cassert>
#include <optional>
#include <string>
#include <utility>
#include <variant>

namespace cam {

enum class ErrorCode {
  kInvalidArgument,  // caller passed something outside the contract
  kUnsupported,      // valid request this backend cannot do (check capabilities)
  kNotFound,         // file, model, face, tool... does not exist
  kGeometry,         // geometric operation failed (degenerate, non-manifold, ...)
  kIo,               // file or stream error
  kParse,            // malformed input file
  kCancelled,        // cooperative cancellation
  kInternal,         // bug: invariant violated inside the backend
};

const char* toString(ErrorCode code);

struct Error {
  ErrorCode code = ErrorCode::kInternal;
  std::string message;
};

inline Error makeError(ErrorCode code, std::string message) { return Error{code, std::move(message)}; }

// Result<T>: either a value or an Error. Small, dependency-free stand-in for
// std::expected (C++23) so the engine can stay on C++20.
template <class T>
class [[nodiscard]] Result {
 public:
  Result(T value) : data_(std::move(value)) {}            // NOLINT(implicit)
  Result(Error error) : data_(std::move(error)) {}        // NOLINT(implicit)

  bool ok() const { return std::holds_alternative<T>(data_); }
  explicit operator bool() const { return ok(); }

  const T& value() const& { assert(ok()); return std::get<T>(data_); }
  T& value() & { assert(ok()); return std::get<T>(data_); }
  T&& value() && { assert(ok()); return std::get<T>(std::move(data_)); }
  const Error& error() const { assert(!ok()); return std::get<Error>(data_); }

  const T* operator->() const { return &value(); }
  const T& operator*() const& { return value(); }

 private:
  std::variant<T, Error> data_;
};

// Status: success or an Error, for operations without a return value.
class [[nodiscard]] Status {
 public:
  Status() = default;                                     // success
  Status(Error error) : error_(std::move(error)) {}       // NOLINT(implicit)
  static Status Ok() { return Status(); }

  bool ok() const { return !error_.has_value(); }
  explicit operator bool() const { return ok(); }
  const Error& error() const { assert(!ok()); return *error_; }

 private:
  std::optional<Error> error_;
};

}  // namespace cam
