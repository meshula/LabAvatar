#pragma once

#include <MomentumLib/Common/Checks.h>
#include <MomentumLib/Pose/Constraints.h>
#include <MomentumLib/Pose/PoseSolver.h>
#include <MomentumLib/Solver/SkeletonSolverFunction.h>

#include <cmath>
#include <memory>
#include <span>
#include <vector>

namespace Momentum::detail {

inline SkeletonState evaluateCharacterState(const Character& character,
                                            const ModelParameters& parameters,
                                            JointParameters* outJointParameters = nullptr) {
  JointParameters jointParameters = character.parameterTransform.apply(parameters);
  jointParameters = applyPassiveJointParameterLimits(character.parameterLimits, jointParameters);
  if (outJointParameters != nullptr) *outJointParameters = jointParameters;
  SkeletonState state;
  state.set(jointParameters, character.skeleton, true);
  return state;
}

inline void addPoseTargetsToFunction(SkeletonSolverFunction& function,
                                     std::span<const PoseTarget> targets) {
  auto position = std::make_shared<PositionErrorFunction>();
  auto orientation = std::make_shared<OrientationErrorFunction>();
  auto aim = std::make_shared<AimErrorFunction>();
  auto fixedAxis = std::make_shared<FixedAxisErrorFunction>();

  size_t positionCount = 0;
  size_t orientationCount = 0;
  size_t aimCount = 0;
  size_t fixedAxisCount = 0;
  for (const PoseTarget& target : targets) {
    switch (target.kind) {
      case PoseTargetKind::Position:
        position->addConstraint(target.joint, target.localOffset, target.targetPosition,
                                target.weight, target.name);
        ++positionCount;
        break;
      case PoseTargetKind::Orientation:
        orientation->addConstraint(target.joint, Quat::identity(), target.targetRotation,
                                   target.weight, target.name);
        ++orientationCount;
        break;
      case PoseTargetKind::Aim:
        aim->addConstraint(target.joint, target.localOffset, target.localDirection,
                           target.targetPosition, target.weight, target.name);
        ++aimCount;
        break;
      case PoseTargetKind::FixedAxis:
        fixedAxis->addConstraint(target.joint, target.localDirection, target.targetDirection,
                                 target.weight, target.name);
        ++fixedAxisCount;
        break;
    }
  }
  if (positionCount > 0) function.addErrorFunction(position);
  if (orientationCount > 0) function.addErrorFunction(orientation);
  if (aimCount > 0) function.addErrorFunction(aim);
  if (fixedAxisCount > 0) function.addErrorFunction(fixedAxis);
}

inline void addPosePriorToFunction(SkeletonSolverFunction& function,
                                   const Character& character,
                                   const PoseSolveOptions& options) {
  if (options.priorWeight <= 0 || options.priorTargets.empty()) return;
  MOMENTUM_VALID_ARGUMENT(
      static_cast<int>(options.priorTargets.size()) ==
          character.parameterTransform.numModelParameters(),
      "pose prior target size does not match model parameter count");
  auto prior = std::make_shared<ParameterPriorErrorFunction>();
  prior->setWeight(1.0);
  prior->setTargets(options.priorTargets, options.priorWeight);
  function.addErrorFunction(prior);
}

inline std::vector<Scalar> computePoseTargetErrors(const Character& character,
                                                   const SkeletonState& state,
                                                   std::span<const PoseTarget> targets) {
  std::vector<Scalar> errors;
  errors.reserve(targets.size());
  for (const PoseTarget& target : targets) {
    MOMENTUM_VALID_ARGUMENT(target.joint >= 0 &&
                                static_cast<size_t>(target.joint) < state.jointStates.size(),
                            "PoseTarget joint index out of range");
    const JointState& js = state.jointStates[static_cast<size_t>(target.joint)];
    Scalar error = 0;
    switch (target.kind) {
      case PoseTargetKind::Position: {
        const Vec3 point = js.transform.transformPoint(target.localOffset);
        error = (point - target.targetPosition).norm();
        break;
      }
      case PoseTargetKind::Orientation: {
        const Mat3 world = js.transform.rotation.toMat3();
        const Mat3 targetMat = target.targetRotation.normalized().toMat3();
        Scalar sum = 0;
        for (int col = 0; col < 3; ++col) {
          sum += (world.col(col) - targetMat.col(col)).squaredNorm();
        }
        error = std::sqrt(sum);
        break;
      }
      case PoseTargetKind::Aim: {
        const Vec3 point = js.transform.transformPoint(target.localOffset);
        const Vec3 dir = js.transform.rotation.rotate(target.localDirection.normalized());
        const Vec3 toTarget = target.targetPosition - point;
        const Scalar norm = toTarget.norm();
        const Vec3 targetDir = norm > Scalar(1e-16) ? toTarget / norm : Vec3::zero();
        error = (dir - targetDir).norm();
        break;
      }
      case PoseTargetKind::FixedAxis: {
        const Vec3 worldAxis = js.transform.rotation.rotate(target.localDirection.normalized());
        const Vec3 targetAxis = target.targetDirection.normalized();
        error = (worldAxis - targetAxis).norm();
        break;
      }
    }
    errors.push_back(error);
  }
  (void)character;
  return errors;
}

}  // namespace Momentum::detail
