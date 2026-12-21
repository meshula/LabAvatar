#pragma once

#include <MomentumLib/Math/Types.h>
#include <MomentumLib/Model/Joint.h>
#include <MomentumLib/Model/ParameterTransform.h>
#include <MomentumLib/Model/Skeleton.h>

#include <vector>

namespace Momentum {

/// Local and global state of one joint plus derivative axes for IK Jacobians.
///
/// Transform hierarchy matches Momentum:
///   World = ParentWorld * Tz * Ty * Tx * Rpre * Rz * Ry * Rx * S
/// with local scale S = exp2(sc) and local rotation product Rpre * Rz * Ry * Rx.
struct JointState {
  Transform localTransform;
  Transform transform;
  Mat3 translationAxis{};
  Mat3 rotationAxis{};
  bool derivDirty = true;

  void set(const Joint& joint,
           const Scalar* parameters7,
           const JointState* parentState = nullptr,
           bool computeDerivatives = true);

  /// Derivative of a point offset (or direction) wrt a rotation axis.
  /// `ref` is the point relative to this joint's origin for a point, or the world
  /// direction vector for a direction quantity.
  [[nodiscard]] Vec3 getRotationDerivative(int axis, const Vec3& ref) const;
  [[nodiscard]] Vec3 getTranslationDerivative(int axis) const;
  [[nodiscard]] Vec3 getScaleDerivative(const Vec3& ref) const;
};

/// Complete skeleton state: joint parameters plus evaluated JointState list.
struct SkeletonState {
  JointParameters jointParameters;
  std::vector<JointState> jointStates;

  SkeletonState() = default;
  SkeletonState(const JointParameters& parameters,
                const Skeleton& skeleton,
                bool computeDerivatives = true);

  void set(const JointParameters& parameters,
           const Skeleton& skeleton,
           bool computeDerivatives = true);

  [[nodiscard]] std::vector<Transform> toTransforms() const;
  [[nodiscard]] bool allFinite() const;
};

/// Relative transform mapping points from jointA local space to jointB local space.
[[nodiscard]] Transform transformAtoB(int jointA,
                                       int jointB,
                                       const Skeleton& skeleton,
                                       const SkeletonState& state);

}  // namespace Momentum
