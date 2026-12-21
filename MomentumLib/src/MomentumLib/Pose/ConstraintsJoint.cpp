#include <MomentumLib/Pose/Constraints.h>

#include "ConstraintUtils.h"

#include <algorithm>
#include <utility>

namespace Momentum {

using detail::addJointParameterDerivative;
using detail::addLinearCombination3;
using detail::addScaledMatrix3;
using detail::directionJacobian;
using detail::pointJacobian;
using detail::residualScale;
using detail::validateConstraintOutput;
using detail::validateJoint;

// ---------------------------------------------------------------------------
// Position
// ---------------------------------------------------------------------------

void PositionErrorFunction::addConstraint(int parent,
                                          const Vec3& offset,
                                          const Vec3& target,
                                          Scalar weight,
                                          std::string name) {
  constraints_.push_back(PositionConstraint{parent, offset, target, weight, std::move(name)});
}

void PositionErrorFunction::addConstraint(const PositionConstraint& constraint) {
  constraints_.push_back(constraint);
}

void PositionErrorFunction::setConstraints(std::vector<PositionConstraint> constraints) {
  constraints_ = std::move(constraints);
}

void PositionErrorFunction::clearConstraints() { constraints_.clear(); }

void PositionErrorFunction::evaluate(const ModelParameters& parameters,
                                     const SkeletonState& state,
                                     const Character& character,
                                     int rowOffset,
                                     std::vector<Scalar>& residuals,
                                     DenseMatrix* jacobian) const {
  (void)parameters;
  const int rows = jacobianSize();
  const int nParams = character.parameterTransform.numModelParameters();
  validateConstraintOutput(rowOffset, rows, nParams, residuals, jacobian, "PositionErrorFunction");
  const int nJoints = static_cast<int>(character.skeleton.joints.size());
  for (size_t i = 0; i < constraints_.size(); ++i) {
    const PositionConstraint& constraint = constraints_[i];
    validateJoint(constraint.parent, nJoints, "PositionConstraint");
    const Transform& jointTransform = state.jointStates[static_cast<size_t>(constraint.parent)].transform;
    const Vec3 point = jointTransform.transformPoint(constraint.offset);
    const Scalar scale = residualScale(weight_, constraint.weight);
    const int row = rowOffset + static_cast<int>(i) * 3;
    const Vec3 diff = point - constraint.target;
    residuals[static_cast<size_t>(row + 0)] = scale * diff.x;
    residuals[static_cast<size_t>(row + 1)] = scale * diff.y;
    residuals[static_cast<size_t>(row + 2)] = scale * diff.z;
    if (jacobian != nullptr) {
      const DenseMatrix pointJ = pointJacobian(constraint.parent, point, state, character);
      addScaledMatrix3(*jacobian, row, pointJ, scale);
    }
  }
}

// ---------------------------------------------------------------------------
// Orientation
// ---------------------------------------------------------------------------

void OrientationErrorFunction::addConstraint(int parent,
                                             const Quat& offset,
                                             const Quat& target,
                                             Scalar weight,
                                             std::string name) {
  constraints_.push_back(
      OrientationConstraint{parent, offset.normalized(), target.normalized(), weight, std::move(name)});
}

void OrientationErrorFunction::addConstraint(const OrientationConstraint& constraint) {
  constraints_.push_back(constraint);
}

void OrientationErrorFunction::setConstraints(std::vector<OrientationConstraint> constraints) {
  constraints_ = std::move(constraints);
}

void OrientationErrorFunction::clearConstraints() { constraints_.clear(); }

void OrientationErrorFunction::evaluate(const ModelParameters& parameters,
                                        const SkeletonState& state,
                                        const Character& character,
                                        int rowOffset,
                                        std::vector<Scalar>& residuals,
                                        DenseMatrix* jacobian) const {
  (void)parameters;
  const int rows = jacobianSize();
  const int nParams = character.parameterTransform.numModelParameters();
  validateConstraintOutput(rowOffset, rows, nParams, residuals, jacobian,
                           "OrientationErrorFunction");
  const int nJoints = static_cast<int>(character.skeleton.joints.size());
  for (size_t i = 0; i < constraints_.size(); ++i) {
    const OrientationConstraint& constraint = constraints_[i];
    validateJoint(constraint.parent, nJoints, "OrientationConstraint");
    const Quat& jointRotation =
        state.jointStates[static_cast<size_t>(constraint.parent)].transform.rotation;
    const Mat3 worldMatrix = jointRotation.toMat3() * constraint.offset.normalized().toMat3();
    const Mat3 targetMatrix = constraint.target.normalized().toMat3();
    const Scalar scale = residualScale(weight_, constraint.weight);
    const int baseRow = rowOffset + static_cast<int>(i) * 9;
    for (int col = 0; col < 3; ++col) {
      const Vec3 worldVec = worldMatrix.col(col);
      const Vec3 targetVec = targetMatrix.col(col);
      const Vec3 diff = worldVec - targetVec;
      for (int comp = 0; comp < 3; ++comp) {
        residuals[static_cast<size_t>(baseRow + col * 3 + comp)] = scale * diff[comp];
      }
      if (jacobian != nullptr) {
        const DenseMatrix dirJ = directionJacobian(constraint.parent, worldVec, state, character);
        const int row = baseRow + col * 3;
        for (int comp = 0; comp < 3; ++comp) {
          for (int c = 0; c < dirJ.cols; ++c) {
            (*jacobian)(row + comp, c) += scale * dirJ(comp, c);
          }
        }
      }
    }
  }
}

// ---------------------------------------------------------------------------
// Aim
// ---------------------------------------------------------------------------

void AimErrorFunction::addConstraint(int parent,
                                     const Vec3& localPoint,
                                     const Vec3& localDir,
                                     const Vec3& globalTarget,
                                     Scalar weight,
                                     std::string name) {
  constraints_.push_back(
      AimConstraint{parent, localPoint, localDir.normalized(), globalTarget, weight, std::move(name)});
}

void AimErrorFunction::addConstraint(const AimConstraint& constraint) {
  constraints_.push_back(constraint);
}

void AimErrorFunction::setConstraints(std::vector<AimConstraint> constraints) {
  constraints_ = std::move(constraints);
}

void AimErrorFunction::clearConstraints() { constraints_.clear(); }

void AimErrorFunction::evaluate(const ModelParameters& parameters,
                                const SkeletonState& state,
                                const Character& character,
                                int rowOffset,
                                std::vector<Scalar>& residuals,
                                DenseMatrix* jacobian) const {
  (void)parameters;
  const int rows = jacobianSize();
  const int nParams = character.parameterTransform.numModelParameters();
  validateConstraintOutput(rowOffset, rows, nParams, residuals, jacobian, "AimErrorFunction");
  const int nJoints = static_cast<int>(character.skeleton.joints.size());
  for (size_t i = 0; i < constraints_.size(); ++i) {
    const AimConstraint& constraint = constraints_[i];
    validateJoint(constraint.parent, nJoints, "AimConstraint");
    const Transform& jointTransform =
        state.jointStates[static_cast<size_t>(constraint.parent)].transform;
    const Vec3 point = jointTransform.transformPoint(constraint.localPoint);
    const Vec3 localDir = constraint.localDir.normalized();
    const Vec3 dir = jointTransform.rotation.rotate(localDir);
    const Vec3 targetVec = constraint.globalTarget - point;
    const Scalar targetNorm = targetVec.norm();
    Vec3 targetDir{};
    if (targetNorm > Scalar(1e-16)) targetDir = targetVec / targetNorm;
    const Vec3 raw = dir - targetDir;
    const Scalar scale = residualScale(weight_, constraint.weight);
    const int row = rowOffset + static_cast<int>(i) * 3;
    for (int comp = 0; comp < 3; ++comp) {
      residuals[static_cast<size_t>(row + comp)] = scale * raw[comp];
    }
    if (jacobian != nullptr) {
      Mat3 dfdv0 = Mat3::zero();
      if (targetNorm > Scalar(1e-16)) {
        for (int r = 0; r < 3; ++r) {
          for (int c = 0; c < 3; ++c) {
            dfdv0.m[r][c] = ((r == c ? Scalar(1) : Scalar(0)) - targetDir[r] * targetDir[c]) /
                            targetNorm;
          }
        }
      }
      const Mat3 dfdv1 = Mat3::identity();
      const DenseMatrix pJ = pointJacobian(constraint.parent, point, state, character);
      const DenseMatrix dJ = directionJacobian(constraint.parent, dir, state, character);
      addLinearCombination3(*jacobian, row, dfdv0, pJ, scale);
      addLinearCombination3(*jacobian, row, dfdv1, dJ, scale);
    }
  }
}

// ---------------------------------------------------------------------------
// Fixed axis
// ---------------------------------------------------------------------------

void FixedAxisErrorFunction::addConstraint(int parent,
                                           const Vec3& localAxis,
                                           const Vec3& globalAxis,
                                           Scalar weight,
                                           std::string name) {
  constraints_.push_back(
      FixedAxisConstraint{parent, localAxis.normalized(), globalAxis.normalized(), weight, std::move(name)});
}

void FixedAxisErrorFunction::addConstraint(const FixedAxisConstraint& constraint) {
  constraints_.push_back(constraint);
}

void FixedAxisErrorFunction::setConstraints(std::vector<FixedAxisConstraint> constraints) {
  constraints_ = std::move(constraints);
}

void FixedAxisErrorFunction::clearConstraints() { constraints_.clear(); }

void FixedAxisErrorFunction::evaluate(const ModelParameters& parameters,
                                      const SkeletonState& state,
                                      const Character& character,
                                      int rowOffset,
                                      std::vector<Scalar>& residuals,
                                      DenseMatrix* jacobian) const {
  (void)parameters;
  const int rows = jacobianSize();
  const int nParams = character.parameterTransform.numModelParameters();
  validateConstraintOutput(rowOffset, rows, nParams, residuals, jacobian,
                           "FixedAxisErrorFunction");
  const int nJoints = static_cast<int>(character.skeleton.joints.size());
  for (size_t i = 0; i < constraints_.size(); ++i) {
    const FixedAxisConstraint& constraint = constraints_[i];
    validateJoint(constraint.parent, nJoints, "FixedAxisConstraint");
    const Quat& jointRotation =
        state.jointStates[static_cast<size_t>(constraint.parent)].transform.rotation;
    const Vec3 worldAxis = jointRotation.rotate(constraint.localAxis.normalized());
    const Vec3 targetAxis = constraint.globalAxis.normalized();
    const Vec3 diff = worldAxis - targetAxis;
    const Scalar scale = residualScale(weight_, constraint.weight);
    const int row = rowOffset + static_cast<int>(i) * 3;
    for (int comp = 0; comp < 3; ++comp) {
      residuals[static_cast<size_t>(row + comp)] = scale * diff[comp];
    }
    if (jacobian != nullptr) {
      const DenseMatrix dJ = directionJacobian(constraint.parent, worldAxis, state, character);
      addScaledMatrix3(*jacobian, row, dJ, scale);
    }
  }
}

// ---------------------------------------------------------------------------
// Joint-to-joint distance
// ---------------------------------------------------------------------------

void JointToJointDistanceErrorFunction::addConstraint(int joint1,
                                                      const Vec3& offset1,
                                                      int joint2,
                                                      const Vec3& offset2,
                                                      Scalar targetDistance,
                                                      Scalar weight,
                                                      std::string name) {
  constraints_.push_back(JointToJointDistanceConstraint{
      joint1, offset1, joint2, offset2, targetDistance, weight, std::move(name)});
}

void JointToJointDistanceErrorFunction::addConstraint(
    const JointToJointDistanceConstraint& constraint) {
  constraints_.push_back(constraint);
}

void JointToJointDistanceErrorFunction::clearConstraints() { constraints_.clear(); }

void JointToJointDistanceErrorFunction::evaluate(const ModelParameters& parameters,
                                                 const SkeletonState& state,
                                                 const Character& character,
                                                 int rowOffset,
                                                 std::vector<Scalar>& residuals,
                                                 DenseMatrix* jacobian) const {
  (void)parameters;
  const int rows = jacobianSize();
  const int nParams = character.parameterTransform.numModelParameters();
  validateConstraintOutput(rowOffset, rows, nParams, residuals, jacobian,
                           "JointToJointDistanceErrorFunction");
  const int nJoints = static_cast<int>(character.skeleton.joints.size());
  for (size_t i = 0; i < constraints_.size(); ++i) {
    const JointToJointDistanceConstraint& constraint = constraints_[i];
    validateJoint(constraint.joint1, nJoints, "JointToJointDistanceConstraint joint1");
    validateJoint(constraint.joint2, nJoints, "JointToJointDistanceConstraint joint2");
    const Vec3 p1 = state.jointStates[static_cast<size_t>(constraint.joint1)]
                        .transform.transformPoint(constraint.offset1);
    const Vec3 p2 = state.jointStates[static_cast<size_t>(constraint.joint2)]
                        .transform.transformPoint(constraint.offset2);
    const Vec3 diff = p1 - p2;
    const Scalar norm = diff.norm();
    const Vec3 dir = norm > Scalar(1e-12) ? diff / norm : Vec3::zero();
    const Scalar scale = residualScale(weight_, constraint.weight);
    const int row = rowOffset + static_cast<int>(i);
    residuals[static_cast<size_t>(row)] = scale * (norm - constraint.targetDistance);
    if (jacobian != nullptr) {
      const DenseMatrix pJ1 = pointJacobian(constraint.joint1, p1, state, character);
      const DenseMatrix pJ2 = pointJacobian(constraint.joint2, p2, state, character);
      for (int c = 0; c < pJ1.cols; ++c) {
        const Scalar d1 = dir.x * pJ1(0, c) + dir.y * pJ1(1, c) + dir.z * pJ1(2, c);
        const Scalar d2 = dir.x * pJ2(0, c) + dir.y * pJ2(1, c) + dir.z * pJ2(2, c);
        (*jacobian)(row, c) += scale * (d1 - d2);
      }
    }
  }
}

// ---------------------------------------------------------------------------
// Point-to-world-origin distance
// ---------------------------------------------------------------------------

void DistanceErrorFunction::addConstraint(int joint,
                                          const Vec3& offset,
                                          const Vec3& origin,
                                          Scalar targetDistance,
                                          Scalar weight,
                                          std::string name) {
  constraints_.push_back(DistanceConstraint{joint, offset, origin, targetDistance, weight,
                                            std::move(name)});
}

void DistanceErrorFunction::addConstraint(const DistanceConstraint& constraint) {
  constraints_.push_back(constraint);
}

void DistanceErrorFunction::clearConstraints() { constraints_.clear(); }

void DistanceErrorFunction::evaluate(const ModelParameters& parameters,
                                     const SkeletonState& state,
                                     const Character& character,
                                     int rowOffset,
                                     std::vector<Scalar>& residuals,
                                     DenseMatrix* jacobian) const {
  (void)parameters;
  const int rows = jacobianSize();
  const int nParams = character.parameterTransform.numModelParameters();
  validateConstraintOutput(rowOffset, rows, nParams, residuals, jacobian,
                           "DistanceErrorFunction");
  const int nJoints = static_cast<int>(character.skeleton.joints.size());
  for (size_t i = 0; i < constraints_.size(); ++i) {
    const DistanceConstraint& constraint = constraints_[i];
    validateJoint(constraint.joint, nJoints, "DistanceConstraint");
    const Vec3 point = state.jointStates[static_cast<size_t>(constraint.joint)]
                           .transform.transformPoint(constraint.offset);
    const Vec3 diff = point - constraint.origin;
    const Scalar norm = diff.norm();
    const Vec3 dir = norm > Scalar(1e-12) ? diff / norm : Vec3::zero();
    const Scalar scale = residualScale(weight_, constraint.weight);
    const int row = rowOffset + static_cast<int>(i);
    residuals[static_cast<size_t>(row)] = scale * (norm - constraint.targetDistance);
    if (jacobian != nullptr) {
      const DenseMatrix pJ = pointJacobian(constraint.joint, point, state, character);
      for (int c = 0; c < pJ.cols; ++c) {
        (*jacobian)(row, c) +=
            scale * (dir.x * pJ(0, c) + dir.y * pJ(1, c) + dir.z * pJ(2, c));
      }
    }
  }
}

}  // namespace Momentum
