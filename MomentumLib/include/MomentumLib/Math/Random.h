#pragma once

#include <MomentumLib/Math/Types.h>

#include <algorithm>
#include <cstdint>

namespace Momentum {

/// Deterministic small PRNG for fixtures/tests/scenarios (splitmix64-based).
class Random {
 public:
  explicit Random(uint64_t seed = 12345) : state_(seed + 0x9E3779B97F4A7C15ULL) { nextU64(); }

  uint64_t nextU64() {
    state_ += 0x9E3779B97F4A7C15ULL;
    uint64_t z = state_;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
  }

  /// Uniform double in [0, 1).
  Scalar uniform01() {
    return static_cast<Scalar>(nextU64() >> 11) * (Scalar(1) / Scalar(9007199254740992.0));
  }

  Scalar range(Scalar low, Scalar high) { return low + (high - low) * uniform01(); }

  Vec3 unitVector() {
    const Scalar z = range(Scalar(-1), Scalar(1));
    const Scalar angle = range(Scalar(0), kTwoPi);
    const Scalar r = std::sqrt(std::max(Scalar(0), Scalar(1) - z * z));
    return {r * std::cos(angle), r * std::sin(angle), z};
  }

 private:
  uint64_t state_ = 0;
};

}  // namespace Momentum
