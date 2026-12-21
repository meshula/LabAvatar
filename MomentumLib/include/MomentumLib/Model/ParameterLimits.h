#pragma once

#include <MomentumLib/Math/Types.h>
#include <MomentumLib/Model/ParameterTransform.h>

#include <string_view>
#include <vector>

namespace Momentum {

enum class LimitType {
  MinMax,
  MinMaxJoint,
  MinMaxJointPassive,
  Linear,
  LinearJoint,
  Ellipsoid,
  HalfPlane,
};

[[nodiscard]] std::string_view toString(LimitType type);

/// One parameter limit/constraint with weight. This concrete struct carries the fields
/// for all supported limit kinds (matching the upstream LimitData variants).
struct ParameterLimit {
  LimitType type = LimitType::MinMax;
  Scalar weight = 1;

  // MinMax / Linear model-parameter indices and range.
  size_t parameterIndex = 0;   ///< MinMax parameter index
  Vec2 limits{0, 0};           ///< MinMax [min, max]
  size_t referenceIndex = 0;   ///< Linear p0 index
  size_t targetIndex = 0;      ///< Linear p1 index
  Scalar scale = 1;            ///< Linear p0 = scale * p1 - offset
  Scalar offset = 0;
  Scalar rangeMin = 0;
  Scalar rangeMax = 0;

  // MinMaxJoint / LinearJoint joint-parameter addressing.
  size_t jointIndex = 0;
  size_t jointParameter = 0;
  size_t referenceJointIndex = 0;
  size_t referenceJointParameter = 0;
  size_t targetJointIndex = 0;
  size_t targetJointParameter = 0;

  // HalfPlane: (p1, p2) dot normal - offset >= 0.
  size_t param1 = 0;
  size_t param2 = 0;
  Vec2 normal{0, 0};
  Scalar planeOffset = 0;

  // Ellipsoid: point offset in parent frame constrained to ellipsoid surface.
  Transform ellipsoid;
  Transform ellipsoidInv;
  Vec3 ellipsoidOffset{};
  size_t ellipsoidParent = 0;
  size_t ellipsoidPointParent = 0;

  static ParameterLimit minMax(size_t parameterIndexIn,
                               Scalar minValue,
                               Scalar maxValue,
                               Scalar weightIn = 1);
  static ParameterLimit minMaxJoint(size_t jointIndexIn,
                                    size_t jointParameterIn,
                                    Scalar minValue,
                                    Scalar maxValue,
                                    bool passive = false,
                                    Scalar weightIn = 1);
  static ParameterLimit linear(size_t referenceIndexIn,
                               size_t targetIndexIn,
                               Scalar scaleIn,
                               Scalar offsetIn,
                               Scalar rangeMinIn = 0,
                               Scalar rangeMaxIn = 0,
                               Scalar weightIn = 1);
  static ParameterLimit linearJoint(size_t referenceJointIndexIn,
                                    size_t referenceJointParameterIn,
                                    size_t targetJointIndexIn,
                                    size_t targetJointParameterIn,
                                    Scalar scaleIn,
                                    Scalar offsetIn,
                                    Scalar rangeMinIn = 0,
                                    Scalar rangeMaxIn = 0,
                                    Scalar weightIn = 1);
  static ParameterLimit halfPlane(size_t param1In,
                                  size_t param2In,
                                  const Vec2& normalIn,
                                  Scalar offsetIn,
                                  Scalar weightIn = 1);
  static ParameterLimit ellipsoidConstraint(const Transform& ellipsoidIn,
                                            const Vec3& pointOffset,
                                            size_t ellipsoidParentIn,
                                            size_t pointParentIn,
                                            Scalar weightIn = 1);
};

using ParameterLimits = std::vector<ParameterLimit>;

[[nodiscard]] bool isInRange(const ParameterLimit& limit, Scalar value);

/// Clamps joint parameters for MinMaxJointPassive limits.
JointParameters applyPassiveJointParameterLimits(const ParameterLimits& limits,
                                                 const JointParameters& jointParams);

}  // namespace Momentum
