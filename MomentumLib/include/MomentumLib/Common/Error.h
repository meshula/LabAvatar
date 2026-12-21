#pragma once

#include <stdexcept>
#include <string>

namespace Momentum {

/// Base exception for MomentumLib invalid-argument/runtime errors.
class Error : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

[[noreturn]] void throwError(const std::string& message);
[[noreturn]] void throwInvalidArgument(const std::string& message);

}  // namespace Momentum
