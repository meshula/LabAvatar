#pragma once

#include <MomentumLib/Common/Checks.h>
#include <MomentumLib/Math/LinearAlgebra.h>
#include <MomentumLib/Math/Types.h>
#include <MomentumLib/Model/Character.h>
#include <MomentumLib/Model/SkeletonState.h>

#include <algorithm>
#include <cmath>
#include <string_view>

namespace Momentum::detail {

inline void validateConstraintOutput(int rowOffset,
                                     int rows,
                                     int numModelParameters,
                                     const std::vector<Scalar>& residuals,
                                     const DenseMatrix* jacobian,
                                     std::string_view label) {
  MOMENTUM_VALID_ARGUMENT(rowOffset >= 0 && rows >= 0, label, ": negative row range");
  MOMENTUM_VALID_ARGUMENT(rowOffset + rows <= static_cast<int>(residuals.size()),
                          label, ": residual output row range exceeds residual buffer");
  if (jacobian != nullptr) {
    MOMENTUM_VALID_ARGUMENT(jacobian->rows >= rowOffset + rows,
                            label, ": jacobian row count too small");
    MOMENTUM_VALID_ARGUMENT(jacobian->cols >= numModelParameters,
                            label, ": jacobian column count too small");
  }
}

inline Scalar residualScale(Scalar errorWeight, Scalar constraintWeight) {
  MOMENTUM_VALID_ARGUMENT(constraintWeight >= 0, "constraint weight must be non-negative");
  return std::sqrt(std::max(Scalar(0), errorWeight * constraintWeight));
}

inline void validateJoint(int joint, int jointCount, std::string_view label) {
  MOMENTUM_VALID_ARGUMENT(joint >= 0 && joint < jointCount, label, ": joint index out of range");
}

/// Jacobian d(worldPoint)/d(modelParams), shape 3 x numModelParameters.
inline DenseMatrix pointJacobian(int attachedJoint,
                                 const Vec3& worldPoint,
                                 const SkeletonState& state,
                                 const Character& character) {
  const int nJoints = static_cast<int>(character.skeleton.joints.size());
  validateJoint(attachedJoint, nJoints, "pointJacobian");
  const int nParams = character.parameterTransform.numModelParameters();
  DenseMatrix out(3, nParams, Scalar(0));
  const SparseRowMatrix& transform = character.parameterTransform.transform;

  int joint = attachedJoint;
  while (joint != kInvalidJoint) {
    const JointState& js = state.jointStates[static_cast<size_t>(joint)];
    const int jointParamBase = joint * static_cast<int>(kParametersPerJoint);
    const Vec3 offset = worldPoint - js.transform.translation;
    Vec3 derivatives[kParametersPerJoint];
    for (int d = 0; d < 3; ++d) derivatives[TX + d] = js.getTranslationDerivative(d);
    for (int d = 0; d < 3; ++d) derivatives[RX + d] = js.getRotationDerivative(d, offset);
    derivatives[SC] = js.getScaleDerivative(offset);

    for (int p = 0; p < static_cast<int>(kParametersPerJoint); ++p) {
      const Vec3& deriv = derivatives[p];
      const auto& entries = transform.row(jointParamBase + p);
      for (const auto& entry : entries) {
        out(0, entry.first) += deriv.x * entry.second;
        out(1, entry.first) += deriv.y * entry.second;
        out(2, entry.first) += deriv.z * entry.second;
      }
    }
    joint = character.skeleton.joints[static_cast<size_t>(joint)].parent;
  }
  return out;
}

/// Jacobian d(worldDirection)/d(modelParams), shape 3 x numModelParameters.
/// Directions receive rotation derivatives only (no translation or scale).
inline DenseMatrix directionJacobian(int attachedJoint,
                                     const Vec3& worldDirection,
                                     const SkeletonState& state,
                                     const Character& character) {
  const int nJoints = static_cast<int>(character.skeleton.joints.size());
  validateJoint(attachedJoint, nJoints, "directionJacobian");
  const int nParams = character.parameterTransform.numModelParameters();
  DenseMatrix out(3, nParams, Scalar(0));
  const SparseRowMatrix& transform = character.parameterTransform.transform;

  int joint = attachedJoint;
  while (joint != kInvalidJoint) {
    const JointState& js = state.jointStates[static_cast<size_t>(joint)];
    const int jointParamBase = joint * static_cast<int>(kParametersPerJoint);
    for (int d = 0; d < 3; ++d) {
      const Vec3 deriv = js.getRotationDerivative(d, worldDirection);
      const auto& entries = transform.row(jointParamBase + static_cast<int>(RX) + d);
      for (const auto& entry : entries) {
        out(0, entry.first) += deriv.x * entry.second;
        out(1, entry.first) += deriv.y * entry.second;
        out(2, entry.first) += deriv.z * entry.second;
      }
    }
    joint = character.skeleton.joints[static_cast<size_t>(joint)].parent;
  }
  return out;
}

inline void addScaledMatrix3(DenseMatrix& jacobian,
                             int rowStart,
                             const DenseMatrix& block3,
                             Scalar scale) {
  const int cols = block3.cols;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < cols; ++c) {
      jacobian(rowStart + r, c) += scale * block3(r, c);
    }
  }
}

inline void addLinearCombination3(DenseMatrix& jacobian,
                                  int rowStart,
                                  const Mat3& left,
                                  const DenseMatrix& block3,
                                  Scalar scale) {
  const int cols = block3.cols;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < cols; ++c) {
      Scalar sum = 0;
      for (int k = 0; k < 3; ++k) sum += left.m[r][k] * block3(k, c);
      jacobian(rowStart + r, c) += scale * sum;
    }
  }
}

inline void addJointParameterDerivative(DenseMatrix& jacobian,
                                        int residualRow,
                                        int jointParameterRow,
                                        Scalar coefficient,
                                        const ParameterTransform& transform) {
  if (coefficient == 0) return;
  for (const auto& entry : transform.transform.row(jointParameterRow)) {
    jacobian(residualRow, entry.first) += coefficient * entry.second;
  }
}

}  // namespace Momentum::detail
