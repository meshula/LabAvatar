#pragma once

#include <cmath>
#include <cstdio>
#include <functional>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace momentum_test {

struct TestCase {
  std::string name;
  std::function<void()> fn;
};

inline std::vector<TestCase>& registry() {
  static std::vector<TestCase> tests;
  return tests;
}

struct Registrar {
  Registrar(const char* name, std::function<void()> fn) {
    registry().push_back({name, std::move(fn)});
  }
};

inline int& failureCount() {
  static int failures = 0;
  return failures;
}

inline void fail(const char* file, int line, const std::string& message) {
  ++failureCount();
  std::cerr << file << ":" << line << ": FAIL: " << message << "\n";
}

template <typename A, typename B>
inline void checkNear(const A& a,
                      const B& b,
                      double tolerance,
                      const char* aExpr,
                      const char* bExpr,
                      const char* file,
                      int line) {
  const double av = static_cast<double>(a);
  const double bv = static_cast<double>(b);
  if (!std::isfinite(av) || !std::isfinite(bv) || std::abs(av - bv) > tolerance) {
    std::ostringstream out;
    out << aExpr << " (" << std::setprecision(12) << av << ") != " << bExpr << " ("
        << bv << ") within " << tolerance;
    fail(file, line, out.str());
  }
}

inline int runAll(const char* suite) {
  int passed = 0;
  int failed = 0;
  for (const auto& test : registry()) {
    const int before = failureCount();
    try {
      test.fn();
    } catch (const std::exception& ex) {
      fail(__FILE__, __LINE__, std::string("uncaught exception in ") + test.name + ": " + ex.what());
    } catch (...) {
      fail(__FILE__, __LINE__, std::string("uncaught non-standard exception in ") + test.name);
    }
    if (failureCount() == before) {
      ++passed;
    } else {
      ++failed;
      std::cerr << "  [FAILED] " << test.name << "\n";
    }
  }
  std::cout << suite << ": " << passed << " passed, " << failed << " failed\n";
  return failed == 0 ? 0 : 1;
}

}  // namespace momentum_test

#define MOMENTUM_TEST_CASE(name)                                                \
  static void name();                                                           \
  static ::momentum_test::Registrar name##_registrar(#name, name);              \
  static void name()

#define TEST_REQUIRE(condition)                                                 \
  do {                                                                          \
    if (!(condition)) {                                                         \
      ::momentum_test::fail(__FILE__, __LINE__, "require failed: " #condition);  \
      return;                                                                   \
    }                                                                           \
  } while (false)

#define TEST_CHECK(condition)                                                   \
  do {                                                                          \
    if (!(condition)) {                                                         \
      ::momentum_test::fail(__FILE__, __LINE__, "check failed: " #condition);    \
    }                                                                           \
  } while (false)

#define TEST_CHECK_NEAR(a, b, tol) \
  ::momentum_test::checkNear((a), (b), (tol), #a, #b, __FILE__, __LINE__)
