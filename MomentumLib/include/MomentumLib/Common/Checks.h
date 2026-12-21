#pragma once

#include <MomentumLib/Common/Error.h>

#include <cmath>
#include <sstream>
#include <string>
#include <type_traits>

namespace Momentum {

namespace detail {

inline void appendMessagePart(std::ostringstream& out, const char* value) {
  out << value;
}

inline void appendMessagePart(std::ostringstream& out, const std::string& value) {
  out << value;
}

inline void appendMessagePart(std::ostringstream& out, const std::string_view& value) {
  out << value;
}

template <typename T>
inline void appendMessagePart(std::ostringstream& out, const T& value) {
  out << value;
}

inline void buildMessage(std::ostringstream&) {}

template <typename First, typename... Rest>
inline void buildMessage(std::ostringstream& out, const First& first, const Rest&... rest) {
  appendMessagePart(out, first);
  buildMessage(out, rest...);
}

template <typename... Args>
[[noreturn]] inline void throwFormatted(bool invalidArgument,
                                         const char* expression,
                                         const char* file,
                                         int line,
                                         const Args&... args) {
  std::ostringstream out;
  out << file << ":" << line << ": check failed (" << expression << "): ";
  buildMessage(out, args...);
  if (invalidArgument) {
    throwInvalidArgument(out.str());
  }
  throwError(out.str());
}

}  // namespace detail

/// Throws std::invalid_argument-derived Momentum::Error with a readable message.
template <typename... Args>
inline void checkValidArgument(bool condition,
                               const char* expression,
                               const char* file,
                               int line,
                               const Args&... args) {
  if (!condition) {
    detail::throwFormatted(true, expression, file, line, args...);
  }
}

/// Throws std::runtime_error-derived Momentum::Error with a readable message.
template <typename... Args>
inline void ensure(bool condition,
                   const char* expression,
                   const char* file,
                   int line,
                   const Args&... args) {
  if (!condition) {
    detail::throwFormatted(false, expression, file, line, args...);
  }
}

/// Throws if a floating-point value is not finite.
template <typename T, typename... Args>
inline void ensureFinite(T value,
                         const char* expression,
                         const char* file,
                         int line,
                         const Args&... args) {
  if (!std::isfinite(static_cast<double>(value))) {
    detail::throwFormatted(false, expression, file, line, "non-finite value: ", args...);
  }
}

}  // namespace Momentum

#define MOMENTUM_REQUIRE(condition, ...) \
  ::Momentum::ensure(static_cast<bool>(condition), #condition, __FILE__, __LINE__ __VA_OPT__(, ) __VA_ARGS__)

#define MOMENTUM_VALID_ARGUMENT(condition, ...)                                 \
  ::Momentum::checkValidArgument(                                                \
      static_cast<bool>(condition), #condition, __FILE__, __LINE__ __VA_OPT__(, ) __VA_ARGS__)

#define MOMENTUM_REQUIRE_FINITE(value, ...) \
  ::Momentum::ensureFinite((value), #value, __FILE__, __LINE__ __VA_OPT__(, ) __VA_ARGS__)
