#include <MomentumLib/Model/ParameterLimits.h>

#include <MomentumLib/Common/Checks.h>
#include <MomentumLib/Model/Joint.h>

#include <algorithm>

namespace Momentum {

std::string_view toString(LimitType type) {
  switch (type) {
    case LimitType::MinMax: return "MinMax";
    case LimitType::MinMaxJoint: return "MinMaxJoint";
    case LimitType::MinMaxJointPassive: return "MinMaxJointPassive";
    case LimitType::Linear: return "Linear";
    case LimitType::LinearJoint: return "LinearJoint";
    case LimitType::Ellipsoid: return "Ellipsoid";
    case LimitType::HalfPlane: return "HalfPlane";
  }
  return "Unknown";
}

ParameterLimit ParameterLimit::minMax(size_t parameterIndexIn,
                                      Scalar minValue,
                                      Scalar maxValue,
                                      Scalar weightIn) {
  ParameterLimit limit;
  limit.type = LimitType::MinMax;
  limit.parameterIndex = parameterIndexIn;
  limit.limits = {minValue, maxValue};
  limit.weight = weightIn;
  return limit;
}

ParameterLimit ParameterLimit::minMaxJoint(size_t jointIndexIn,
                                           size_t jointParameterIn,
                                           Scalar minValue,
                                           Scalar maxValue,
                                           bool passive,
                                           Scalar weightIn) {
  ParameterLimit limit;
  limit.type = passive ? LimitType::MinMaxJointPassive : LimitType::MinMaxJoint;
  limit.jointIndex = jointIndexIn;
  limit.jointParameter = jointParameterIn;
  limit.limits = {minValue, maxValue};
  limit.weight = weightIn;
  return limit;
}

ParameterLimit ParameterLimit::linear(size_t referenceIndexIn,
                                      size_t targetIndexIn,
                                      Scalar scaleIn,
                                      Scalar offsetIn,
                                      Scalar rangeMinIn,
                                      Scalar rangeMaxIn,
                                      Scalar weightIn) {
  ParameterLimit limit;
  limit.type = LimitType::Linear;
  limit.referenceIndex = referenceIndexIn;
  limit.targetIndex = targetIndexIn;
  limit.scale = scaleIn;
  limit.offset = offsetIn;
  limit.rangeMin = rangeMinIn;
  limit.rangeMax = rangeMaxIn;
  limit.weight = weightIn;
  return limit;
}

ParameterLimit ParameterLimit::linearJoint(size_t referenceJointIndexIn,
                                           size_t referenceJointParameterIn,
                                           size_t targetJointIndexIn,
                                           size_t targetJointParameterIn,
                                           Scalar scaleIn,
                                           Scalar offsetIn,
                                           Scalar rangeMinIn,
                                           Scalar rangeMaxIn,
                                           Scalar weightIn) {
  ParameterLimit limit;
  limit.type = LimitType::LinearJoint;
  limit.referenceJointIndex = referenceJointIndexIn;
  limit.referenceJointParameter = referenceJointParameterIn;
  limit.targetJointIndex = targetJointIndexIn;
  limit.targetJointParameter = targetJointParameterIn;
  limit.scale = scaleIn;
  limit.offset = offsetIn;
  limit.rangeMin = rangeMinIn;
  limit.rangeMax = rangeMaxIn;
  limit.weight = weightIn;
  return limit;
}

ParameterLimit ParameterLimit::halfPlane(size_t param1In,
                                         size_t param2In,
                                         const Vec2& normalIn,
                                         Scalar offsetIn,
                                         Scalar weightIn) {
  ParameterLimit limit;
  limit.type = LimitType::HalfPlane;
  limit.param1 = param1In;
  limit.param2 = param2In;
  limit.normal = normalIn;
  limit.planeOffset = offsetIn;
  limit.weight = weightIn;
  return limit;
}

ParameterLimit ParameterLimit::ellipsoidConstraint(const Transform& ellipsoidIn,
                                                   const Vec3& pointOffset,
                                                   size_t ellipsoidParentIn,
                                                   size_t pointParentIn,
                                                   Scalar weightIn) {
  ParameterLimit limit;
  limit.type = LimitType::Ellipsoid;
  limit.ellipsoid = ellipsoidIn;
  limit.ellipsoidInv = ellipsoidIn.inverse();
  limit.ellipsoidOffset = pointOffset;
  limit.ellipsoidParent = ellipsoidParentIn;
  limit.ellipsoidPointParent = pointParentIn;
  limit.weight = weightIn;
  return limit;
}

bool isInRange(const ParameterLimit& limit, Scalar value) {
  if (limit.rangeMin == 0 && limit.rangeMax == 0) {
    return true;
  }
  return value >= limit.rangeMin && value < limit.rangeMax;
}

JointParameters applyPassiveJointParameterLimits(const ParameterLimits& limits,
                                                 const JointParameters& jointParams) {
  JointParameters result = jointParams;
  for (const ParameterLimit& limit : limits) {
    if (limit.type != LimitType::MinMaxJointPassive) {
      continue;
    }
    const size_t index = limit.jointIndex * kParametersPerJoint + limit.jointParameter;
    MOMENTUM_VALID_ARGUMENT(index < result.size(), "passive limit joint parameter index out of range");
    const Scalar minValue = std::min(limit.limits.x, limit.limits.y);
    const Scalar maxValue = std::max(limit.limits.x, limit.limits.y);
    result[index] = clampValue(result[index], minValue, maxValue);
  }
  return result;
}

}  // namespace Momentum
