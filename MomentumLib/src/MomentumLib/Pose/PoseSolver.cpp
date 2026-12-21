#include <MomentumLib/Pose/PoseSolver.h>

#include <MomentumLib/Common/Checks.h>
#include <MomentumLib/Pose/Constraints.h>
#include <MomentumLib/Solver/GaussNewtonSolver.h>
#include <MomentumLib/Solver/SkeletonSolverFunction.h>

#include "PoseTargetsInternal.h"

#include <algorithm>
#include <memory>
#include <utility>

namespace Momentum {

PoseTarget PoseTarget::position(int jointIn,
                                const Vec3& target,
                                const Vec3& localOffsetIn,
                                Scalar weightIn,
                                std::string nameIn) {
  PoseTarget out;
  out.kind = PoseTargetKind::Position;
  out.joint = jointIn;
  out.localOffset = localOffsetIn;
  out.targetPosition = target;
  out.weight = weightIn;
  out.name = std::move(nameIn);
  return out;
}

PoseTarget PoseTarget::orientation(int jointIn,
                                   const Quat& target,
                                   Scalar weightIn,
                                   std::string nameIn) {
  PoseTarget out;
  out.kind = PoseTargetKind::Orientation;
  out.joint = jointIn;
  out.targetRotation = target.normalized();
  out.weight = weightIn;
  out.name = std::move(nameIn);
  return out;
}

PoseTarget PoseTarget::aim(int jointIn,
                           const Vec3& localPoint,
                           const Vec3& localDir,
                           const Vec3& globalTarget,
                           Scalar weightIn,
                           std::string nameIn) {
  PoseTarget out;
  out.kind = PoseTargetKind::Aim;
  out.joint = jointIn;
  out.localOffset = localPoint;
  out.localDirection = localDir.normalized();
  out.targetPosition = globalTarget;
  out.weight = weightIn;
  out.name = std::move(nameIn);
  return out;
}

PoseTarget PoseTarget::fixedAxis(int jointIn,
                                 const Vec3& localAxis,
                                 const Vec3& globalAxis,
                                 Scalar weightIn,
                                 std::string nameIn) {
  PoseTarget out;
  out.kind = PoseTargetKind::FixedAxis;
  out.joint = jointIn;
  out.localDirection = localAxis.normalized();
  out.targetDirection = globalAxis.normalized();
  out.weight = weightIn;
  out.name = std::move(nameIn);
  return out;
}

PoseSolver::PoseSolver(const Character& character) : character_(character) {}

std::vector<Scalar> PoseSolver::evaluateTargetErrors(
    const Character& character,
    const SkeletonState& state,
    std::span<const PoseTarget> targets) const {
  return detail::computePoseTargetErrors(character, state, targets);
}

PoseSolveResult PoseSolver::solve(ModelParameters& parameters,
                                  std::span<const PoseTarget> targets,
                                  const PoseSolveOptions& options) const {
  MOMENTUM_VALID_ARGUMENT(static_cast<int>(parameters.size()) ==
                              character_.parameterTransform.numModelParameters(),
                          "model parameter size does not match character model parameter count");
  SkeletonSolverFunction function(character_);
  detail::addPoseTargetsToFunction(function, targets);
  detail::addPosePriorToFunction(function, character_, options);
  if (options.enforceLimits && !character_.parameterLimits.empty()) {
    auto limitFunction = std::make_shared<LimitErrorFunction>(character_.parameterLimits);
    limitFunction->setWeight(options.limitWeight);
    function.addErrorFunction(limitFunction);
  }

  GaussNewtonSolver solver(options.solver);
  PoseSolveResult result;
  result.solver = solver.solve(parameters, function);

  JointParameters jointParameters;
  const SkeletonState state =
      detail::evaluateCharacterState(character_, parameters, &jointParameters);
  result.targetErrors = detail::computePoseTargetErrors(character_, state, targets);
  result.maxTargetError = 0;
  for (Scalar error : result.targetErrors) {
    result.maxTargetError = std::max(result.maxTargetError, error);
  }
  result.totalError = result.solver.error;
  return result;
}

}  // namespace Momentum
