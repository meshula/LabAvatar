#pragma once

#include <MomentumLib/Model/Joint.h>
#include <MomentumLib/Math/Types.h>

#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

namespace Momentum {

/// Skeleton hierarchy. Every joint's parent must appear earlier in the joint list
/// (parent < child index), or be kInvalidJoint for a root.
struct Skeleton {
  JointList joints;

  /// Validates parent indices and hierarchy ordering; throws on invalid hierarchy.
  void validate() const;

  /// Returns joint index by name, or kInvalidJoint when absent.
  int findJoint(std::string_view name) const;
  int findJointOrThrow(std::string_view name) const;
  std::vector<std::string> jointNames() const;
  std::vector<int> childrenOf(int jointIndex, bool recursive = false) const;
  bool isAncestor(int jointIndex, int ancestorIndex) const;
  int commonAncestor(int jointA, int jointB) const;
  size_t jointParameterCount() const { return joints.size() * kParametersPerJoint; }
};

}  // namespace Momentum
