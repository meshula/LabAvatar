#include <MomentumLib/Pose/Constraints.h>

#include "ConstraintUtils.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace Momentum {

using detail::addJointParameterDerivative;
using detail::pointJacobian;
using detail::residualScale;
using detail::validateConstraintOutput;
using detail::validateJoint;

namespace {

void validateModelParameterIndex(int index, int numModelParameters, const char* label) {
  MOMENTUM_VALID_ARGUMENT(index >= 0 && index < numModelParameters, label,
                          ": model parameter index out of range");
}

}  // namespace

// ---------------------------------------------------------------------------
// Parameter prior/regularization
// ---------------------------------------------------------------------------

void ParameterPriorErrorFunction::addConstraint(size_t parameterIndex,
                                                Scalar targetValue,
                                                Scalar weight,
                                                std::string name) {
  constraints_.push_back(
      ParameterPriorConstraint{parameterIndex, targetValue, weight, std::move(name)});
}

void ParameterPriorErrorFunction::setTargets(const std::vector<Scalar>& targets, Scalar weight) {
  constraints_.clear();
  constraints_.reserve(targets.size());
  for (size_t i = 0; i < targets.size(); ++i) {
    constraints_.push_back(ParameterPriorConstraint{i, targets[i], weight, {}});
  }
}

void ParameterPriorErrorFunction::clearConstraints() { constraints_.clear(); }

void ParameterPriorErrorFunction::evaluate(const ModelParameters& parameters,
                                           const SkeletonState& state,
                                           const Character& character,
                                           int rowOffset,
                                           std::vector<Scalar>& residuals,
                                           DenseMatrix* jacobian) const {
  (void)state;
  const int rows = jacobianSize();
  const int nParams = character.parameterTransform.numModelParameters();
  validateConstraintOutput(rowOffset, rows, nParams, residuals, jacobian,
                           "ParameterPriorErrorFunction");
  for (size_t i = 0; i < constraints_.size(); ++i) {
    const ParameterPriorConstraint& constraint = constraints_[i];
    validateModelParameterIndex(static_cast<int>(constraint.parameterIndex), nParams,
                                "ParameterPriorConstraint");
    const Scalar scale = residualScale(weight_, constraint.weight);
    const int row = rowOffset + static_cast<int>(i);
    residuals[static_cast<size_t>(row)] =
        scale * (parameters[constraint.parameterIndex] - constraint.targetValue);
    if (jacobian != nullptr) {
      (*jacobian)(row, static_cast<int>(constraint.parameterIndex)) += scale;
    }
  }
}

// ---------------------------------------------------------------------------
// Parameter limits
// ---------------------------------------------------------------------------

int LimitErrorFunction::jacobianSize() const {
  int rows = 0;
  for (const ParameterLimit& limit : limits_) {
    if (limit.type != LimitType::Ellipsoid) {
      ++rows;
    }
  }
  return rows;
}

void LimitErrorFunction::evaluate(const ModelParameters& parameters,
                                  const SkeletonState& state,
                                  const Character& character,
                                  int rowOffset,
                                  std::vector<Scalar>& residuals,
                                  DenseMatrix* jacobian) const {
  const int rows = jacobianSize();
  const int nParams = character.parameterTransform.numModelParameters();
  validateConstraintOutput(rowOffset, rows, nParams, residuals, jacobian, "LimitErrorFunction");
  const int nJoints = static_cast<int>(character.skeleton.joints.size());
  const ParameterTransform& pt = character.parameterTransform;

  auto validateJointRow = [&](size_t jointIndex, size_t jointParameter) {
    MOMENTUM_VALID_ARGUMENT(jointIndex < static_cast<size_t>(nJoints),
                            "limit joint index out of range");
    MOMENTUM_VALID_ARGUMENT(jointParameter < kParametersPerJoint,
                            "limit joint parameter index out of range");
    return static_cast<int>(jointIndex * kParametersPerJoint + jointParameter);
  };

  int row = rowOffset;
  for (const ParameterLimit& limit : limits_) {
    if (limit.type == LimitType::Ellipsoid) {
      continue;
    }
    const Scalar resScale = residualScale(weight_, limit.weight);
    switch (limit.type) {
      case LimitType::MinMax: {
        validateModelParameterIndex(static_cast<int>(limit.parameterIndex), nParams,
                                    "MinMax limit");
        const Scalar value = parameters[limit.parameterIndex];
        const Scalar low = std::min(limit.limits.x, limit.limits.y);
        const Scalar high = std::max(limit.limits.x, limit.limits.y);
        const Scalar diff = value - clampValue(value, low, high);
        residuals[static_cast<size_t>(row)] = resScale * diff;
        if (jacobian != nullptr && diff != 0) {
          (*jacobian)(row, static_cast<int>(limit.parameterIndex)) += resScale;
        }
        break;
      }
      case LimitType::MinMaxJoint:
      case LimitType::MinMaxJointPassive: {
        const int jpRow = validateJointRow(limit.jointIndex, limit.jointParameter);
        const Scalar value = state.jointParameters[static_cast<size_t>(jpRow)];
        const Scalar low = std::min(limit.limits.x, limit.limits.y);
        const Scalar high = std::max(limit.limits.x, limit.limits.y);
        const Scalar diff = value - clampValue(value, low, high);
        residuals[static_cast<size_t>(row)] = resScale * diff;
        if (jacobian != nullptr && diff != 0) {
          addJointParameterDerivative(*jacobian, row, jpRow, resScale, pt);
        }
        break;
      }
      case LimitType::Linear: {
        validateModelParameterIndex(static_cast<int>(limit.referenceIndex), nParams,
                                    "Linear limit reference");
        validateModelParameterIndex(static_cast<int>(limit.targetIndex), nParams,
                                    "Linear limit target");
        const Scalar targetValue = parameters[limit.targetIndex];
        if (isInRange(limit, targetValue)) {
          const Scalar refValue = parameters[limit.referenceIndex];
          residuals[static_cast<size_t>(row)] =
              resScale * (limit.scale * targetValue - limit.offset - refValue);
          if (jacobian != nullptr) {
            (*jacobian)(row, static_cast<int>(limit.targetIndex)) += resScale * limit.scale;
            (*jacobian)(row, static_cast<int>(limit.referenceIndex)) -= resScale;
          }
        } else {
          residuals[static_cast<size_t>(row)] = 0;
        }
        break;
      }
      case LimitType::LinearJoint: {
        const int refRow =
            validateJointRow(limit.referenceJointIndex, limit.referenceJointParameter);
        const int targetRow =
            validateJointRow(limit.targetJointIndex, limit.targetJointParameter);
        const Scalar targetValue = state.jointParameters[static_cast<size_t>(targetRow)];
        if (isInRange(limit, targetValue)) {
          const Scalar refValue = state.jointParameters[static_cast<size_t>(refRow)];
          residuals[static_cast<size_t>(row)] =
              resScale * (limit.scale * targetValue - limit.offset - refValue);
          if (jacobian != nullptr) {
            addJointParameterDerivative(*jacobian, row, targetRow, resScale * limit.scale, pt);
            addJointParameterDerivative(*jacobian, row, refRow, -resScale, pt);
          }
        } else {
          residuals[static_cast<size_t>(row)] = 0;
        }
        break;
      }
      case LimitType::HalfPlane: {
        validateModelParameterIndex(static_cast<int>(limit.param1), nParams, "HalfPlane param1");
        validateModelParameterIndex(static_cast<int>(limit.param2), nParams, "HalfPlane param2");
        const Scalar p1 = parameters[limit.param1];
        const Scalar p2 = parameters[limit.param2];
        const Scalar value = p1 * limit.normal.x + p2 * limit.normal.y - limit.planeOffset;
        if (value < 0) {
          residuals[static_cast<size_t>(row)] = resScale * value;
          if (jacobian != nullptr) {
            (*jacobian)(row, static_cast<int>(limit.param1)) += resScale * limit.normal.x;
            (*jacobian)(row, static_cast<int>(limit.param2)) += resScale * limit.normal.y;
          }
        } else {
          residuals[static_cast<size_t>(row)] = 0;
        }
        break;
      }
      case LimitType::Ellipsoid:
        break;
    }
    ++row;
  }
  MOMENTUM_REQUIRE(row == rowOffset + rows, "LimitErrorFunction row count mismatch");
  (void)nJoints;
}

// ---------------------------------------------------------------------------
// Center of mass
// ---------------------------------------------------------------------------

Scalar CenterOfMassConstraint::totalMass() const {
  Scalar total = 0;
  for (Scalar mass : masses) total += mass;
  return total;
}

void CenterOfMassErrorFunction::addConstraint(const CenterOfMassConstraint& constraint) {
  constraints_.push_back(constraint);
}

void CenterOfMassErrorFunction::setConstraints(std::vector<CenterOfMassConstraint> constraints) {
  constraints_ = std::move(constraints);
}

void CenterOfMassErrorFunction::clearConstraints() { constraints_.clear(); }

void CenterOfMassErrorFunction::evaluate(const ModelParameters& parameters,
                                         const SkeletonState& state,
                                         const Character& character,
                                         int rowOffset,
                                         std::vector<Scalar>& residuals,
                                         DenseMatrix* jacobian) const {
  (void)parameters;
  const int rows = jacobianSize();
  const int nParams = character.parameterTransform.numModelParameters();
  validateConstraintOutput(rowOffset, rows, nParams, residuals, jacobian,
                           "CenterOfMassErrorFunction");
  const int nJoints = static_cast<int>(character.skeleton.joints.size());
  for (size_t ci = 0; ci < constraints_.size(); ++ci) {
    const CenterOfMassConstraint& constraint = constraints_[ci];
    MOMENTUM_VALID_ARGUMENT(!constraint.jointIndices.empty(),
                            "CenterOfMassConstraint must have at least one joint");
    MOMENTUM_VALID_ARGUMENT(constraint.jointIndices.size() == constraint.masses.size(),
                            "CenterOfMassConstraint joint/mass count mismatch");
    MOMENTUM_VALID_ARGUMENT(constraint.offsets.empty() ||
                                constraint.offsets.size() == constraint.jointIndices.size(),
                            "CenterOfMassConstraint offsets size mismatch");
    const Scalar totalMass = constraint.totalMass();
    MOMENTUM_VALID_ARGUMENT(isFinite(totalMass) && totalMass > Scalar(1e-12),
                            "CenterOfMassConstraint total mass must be positive and finite");
    const Scalar invTotal = Scalar(1) / totalMass;

    Vec3 com{};
    DenseMatrix comJ;
    if (jacobian != nullptr) {
      comJ.resize(3, nParams, Scalar(0));
    }
    for (size_t i = 0; i < constraint.jointIndices.size(); ++i) {
      const int joint = constraint.jointIndices[i];
      validateJoint(joint, nJoints, "CenterOfMassConstraint");
      const Scalar mass = constraint.masses[i];
      MOMENTUM_VALID_ARGUMENT(isFinite(mass) && mass >= 0,
                              "CenterOfMassConstraint mass must be finite and non-negative");
      const Vec3 localOffset = constraint.offsets.empty() ? Vec3{} : constraint.offsets[i];
      const Vec3 point =
          state.jointStates[static_cast<size_t>(joint)].transform.transformPoint(localOffset);
      const Scalar coeff = mass * invTotal;
      com += point * coeff;
      if (jacobian != nullptr) {
        const DenseMatrix pJ = pointJacobian(joint, point, state, character);
        for (int r = 0; r < 3; ++r) {
          for (int c = 0; c < nParams; ++c) comJ(r, c) += coeff * pJ(r, c);
        }
      }
    }

    Vec3 comOut = com;
    if (constraint.projectToPlane) {
      const Scalar normalNorm = constraint.projectionNormal.norm();
      MOMENTUM_VALID_ARGUMENT(normalNorm > Scalar(1e-12),
                              "CenterOfMassConstraint projection normal must be non-zero");
      const Vec3 n = constraint.projectionNormal / normalNorm;
      const Scalar d = constraint.projectionOffset / normalNorm;
      const Scalar signedDistance = n.dot(com) - d;
      comOut = com - n * signedDistance;
      if (jacobian != nullptr) {
        Mat3 projection = Mat3::zero();
        for (int r = 0; r < 3; ++r) {
          for (int c = 0; c < 3; ++c) {
            projection.m[r][c] = (r == c ? Scalar(1) : Scalar(0)) - n[r] * n[c];
          }
        }
        DenseMatrix projected(3, nParams, Scalar(0));
        for (int r = 0; r < 3; ++r) {
          for (int c = 0; c < nParams; ++c) {
            Scalar sum = 0;
            for (int k = 0; k < 3; ++k) sum += projection.m[r][k] * comJ(k, c);
            projected(r, c) = sum;
          }
        }
        comJ = std::move(projected);
      }
    }

    const Scalar scale = residualScale(weight_, constraint.weight);
    const Vec3 raw = comOut - constraint.target;
    const int row = rowOffset + static_cast<int>(ci) * 3;
    for (int comp = 0; comp < 3; ++comp) {
      residuals[static_cast<size_t>(row + comp)] = scale * raw[comp];
    }
    if (jacobian != nullptr) {
      for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < nParams; ++c) {
          (*jacobian)(row + r, c) += scale * comJ(r, c);
        }
      }
    }
  }
}

// ---------------------------------------------------------------------------
// Plane / floor clearance
// ---------------------------------------------------------------------------

void PlaneErrorFunction::setPlane(const Vec3& normal, Scalar offset) {
  const Scalar norm = normal.norm();
  MOMENTUM_VALID_ARGUMENT(norm > Scalar(1e-12), "plane normal must be non-zero");
  normal_ = normal / norm;
  offset_ = offset / norm;
}

void PlaneErrorFunction::addConstraint(int parent,
                                       const Vec3& offset,
                                       Scalar weight,
                                       std::string name) {
  constraints_.push_back(PlanePointConstraint{parent, offset, weight, std::move(name)});
}

void PlaneErrorFunction::addConstraint(const PlanePointConstraint& constraint) {
  constraints_.push_back(constraint);
}

void PlaneErrorFunction::clearConstraints() { constraints_.clear(); }

void PlaneErrorFunction::evaluate(const ModelParameters& parameters,
                                  const SkeletonState& state,
                                  const Character& character,
                                  int rowOffset,
                                  std::vector<Scalar>& residuals,
                                  DenseMatrix* jacobian) const {
  (void)parameters;
  const int rows = jacobianSize();
  const int nParams = character.parameterTransform.numModelParameters();
  validateConstraintOutput(rowOffset, rows, nParams, residuals, jacobian,
                           "PlaneErrorFunction");
  const int nJoints = static_cast<int>(character.skeleton.joints.size());
  for (size_t i = 0; i < constraints_.size(); ++i) {
    const PlanePointConstraint& constraint = constraints_[i];
    validateJoint(constraint.parent, nJoints, "PlanePointConstraint");
    const Vec3 point = state.jointStates[static_cast<size_t>(constraint.parent)]
                           .transform.transformPoint(constraint.offset);
    const Scalar signedDistance = normal_.dot(point) - offset_;
    const Scalar scale = residualScale(weight_, constraint.weight);
    const int row = rowOffset + static_cast<int>(i);
    if (signedDistance < 0) {
      residuals[static_cast<size_t>(row)] = scale * signedDistance;
      if (jacobian != nullptr) {
        const DenseMatrix pJ = pointJacobian(constraint.parent, point, state, character);
        for (int c = 0; c < nParams; ++c) {
          const Scalar deriv =
              normal_.x * pJ(0, c) + normal_.y * pJ(1, c) + normal_.z * pJ(2, c);
          (*jacobian)(row, c) += scale * deriv;
        }
      }
    } else {
      residuals[static_cast<size_t>(row)] = 0;
    }
  }
}

}  // namespace Momentum
