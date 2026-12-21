#pragma once

#include <cmath>
#include <cstdio>

namespace kawaii_test {

inline int gChecks = 0;
inline int gFailures = 0;

inline int summary(const char* name) {
    if (gFailures == 0) {
        std::printf("%s: %d checks passed\n", name, gChecks);
        return 0;
    }
    std::fprintf(stderr, "%s: %d/%d checks FAILED\n", name, gFailures, gChecks);
    return 1;
}

} // namespace kawaii_test

#define CHECK(condition)                                                          \
    do {                                                                          \
        ++kawaii_test::gChecks;                                                   \
        if (!(condition)) {                                                       \
            ++kawaii_test::gFailures;                                             \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
        }                                                                         \
    } while (0)

#define CHECK_NEAR(actual, expected, tolerance)                                   \
    do {                                                                          \
        ++kawaii_test::gChecks;                                                   \
        const double kawaiiActual = static_cast<double>(actual);                  \
        const double kawaiiExpected = static_cast<double>(expected);              \
        if (!(std::fabs(kawaiiActual - kawaiiExpected) <= (tolerance))) {         \
            ++kawaii_test::gFailures;                                             \
            std::fprintf(stderr, "FAIL %s:%d: %s ~= %s (got %.9f, expected %.9f)\n", \
                         __FILE__, __LINE__, #actual, #expected, kawaiiActual,    \
                         kawaiiExpected);                                         \
        }                                                                         \
    } while (0)
