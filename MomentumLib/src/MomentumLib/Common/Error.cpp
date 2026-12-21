#include <MomentumLib/Common/Error.h>

#include <stdexcept>
#include <string>

namespace Momentum {

void throwError(const std::string& message) {
  throw std::runtime_error(message.empty() ? "MomentumLib error" : message);
}

void throwInvalidArgument(const std::string& message) {
  throw std::invalid_argument(message.empty() ? "MomentumLib invalid argument" : message);
}

}  // namespace Momentum
