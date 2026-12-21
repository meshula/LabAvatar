#pragma once

#include <MomentumLib/Math/Types.h>

#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace Momentum {

inline constexpr int kInvalidJoint = -1;
inline constexpr size_t kParametersPerJoint = 7;

enum JointParameterNames : size_t { TX = 0, TY, TZ, RX, RY, RZ, SC };

inline constexpr std::array<const char*, kParametersPerJoint> kJointParameterNames{
    "tx", "ty", "tz", "rx", "ry", "rz", "sc"};

/// A joint in a Momentum-style skeleton with pre-rotation and parent-local offset.
struct Joint {
  std::string name{"uninitialized"};
  int parent = kInvalidJoint;
  Quat preRotation{0, 0, 0, 1};
  Vec3 translationOffset{};
};

using JointList = std::vector<Joint>;

/// Optional physical mass properties attached to one skeleton joint (demo/ragdoll use).
struct JointPhysicalProperties {
  std::string jointName;
  int jointIndex = kInvalidJoint;
  Scalar mass = 0;
  /// Local center-of-mass offset from the joint frame.
  Vec3 centerOfMassOffset{};
  /// Inertia tensor about the center of mass in the local inertia frame.
  Mat3 inertia{};
  /// Rotation from the inertia frame to the joint frame.
  Quat inertiaRotation{0, 0, 0, 1};
};

using PhysicalProperties = std::vector<JointPhysicalProperties>;

inline Vec3 transformLocalVector(const Transform& transform, const Vec3& direction) {
  return transform.rotation.rotate(transform.scale * direction);
}

}  // namespace Momentum
