#include "TestHarness.h"

#include <MomentumLib/Common/Error.h>

#include <stdexcept>
#include <string>

using namespace Momentum;

MOMENTUM_TEST_CASE(ErrorTypesAreCatchable) {
  bool caught = false;
  try {
    throwInvalidArgument("bad argument");
  } catch (const std::invalid_argument& ex) {
    caught = std::string(ex.what()) == "bad argument";
  }
  TEST_CHECK(caught);

  caught = false;
  try {
    throwError("bad runtime");
  } catch (const std::runtime_error& ex) {
    caught = std::string(ex.what()) == "bad runtime";
  }
  TEST_CHECK(caught);
}

int main() {
  return momentum_test::runAll("test_smoke");
}
