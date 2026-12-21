#include <MomentumLib/Pose/BalanceSolver.h>

#include <MomentumLib/Common/Checks.h>
#include <MomentumLib/Pose/Constraints.h>
#include <MomentumLib/Solver/GaussNewtonSolver.h>
#include <MomentumLib/Solver/SkeletonSolverFunction.h>

#include "PoseTargetsInternal.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <utility>
#include <vector>

namespace Momentum {

namespace {

CenterOfMassConstraint makeCenterOfMassConstraint(const Character& character,
                                                  const Vec3& target,
                                                  Scalar weight,
                                                  const SupportPlane& supportPlane,
                                                  bool projectToSupportPlane) {
  CenterOfMassConstraint constraint;
  constraint.target = target;
  constraint.weight = weight;
  constraint.projectToPlane = projectToSupportPlane;
  constraint.projectionNormal = supportPlane.normal;
  constraint.projectionOffset = supportPlane.offset;
  if (!character.physicalProperties.empty()) {
    for (const JointPhysicalProperties& props : character.physicalProperties) {
      MOMENTUM_VALID_ARGUMENT(props.jointIndex >= 0 &&
                                  static_cast<size_t>(props.jointIndex) <
                                      character.skeleton.joints.size(),
                              "physical properties joint index out of range");
      if (props.mass <= 0) continue;
      constraint.jointIndices.push_back(props.jointIndex);
      constraint.masses.push_back(props.mass);
      constraint.offsets.push_back(props.centerOfMassOffset);
    }
  }
  if (constraint.jointIndices.empty()) {
    constraint.jointIndices.reserve(character.skeleton.joints.size());
    constraint.masses.reserve(character.skeleton.joints.size());
    constraint.offsets.reserve(character.skeleton.joints.size());
    for (size_t i = 0; i < character.skeleton.joints.size(); ++i) {
      constraint.jointIndices.push_back(static_cast<int>(i));
      constraint.masses.push_back(Scalar(1));
      constraint.offsets.push_back(Vec3{});
    }
  }
  return constraint;
}

std::vector<SupportContact> resolveContacts(const Character& character,
                                            const SkeletonState& state,
                                            const BalanceSettings& settings,
                                            const std::vector<int>* extraJoints = nullptr) {
  SupportContactList list =
      computeSupportContacts(character, state, settings.contactHeight, settings.supportPlane);
  if (list.contacts.empty()) {
    auto addJointContacts = [&](const std::vector<int>& joints) {
      for (int joint : joints) {
        if (joint < 0 || static_cast<size_t>(joint) >= state.jointStates.size()) continue;
        const Vec3 pos = state.jointStates[static_cast<size_t>(joint)].transform.translation;
        const Vec3 offset =
            state.jointStates[static_cast<size_t>(joint)]
                .transform.rotation.conjugate()
                .rotate(pos - state.jointStates[static_cast<size_t>(joint)].transform.translation);
        list.contacts.push_back(SupportContact{joint, pos, offset});
      }
    };
    addJointContacts(settings.supportJoints);
    if (list.contacts.empty() && extraJoints != nullptr) addJointContacts(*extraJoints);
  }
  return list.contacts;
}

Vec3 computeCentroid(const std::vector<SupportContact>& contacts, const SupportPlane& plane) {
  if (contacts.empty()) return Vec3::zero();
  Vec3 sum{};
  for (const SupportContact& contact : contacts) sum += plane.project(contact.position);
  return sum / Scalar(contacts.size());
}

Vec3 physicalCenterOfMass(const Character& character,
                          const SkeletonState& state,
                          const std::vector<int>& jointIndices,
                          const std::vector<Scalar>& masses,
                          const std::vector<Vec3>& offsets) {
  (void)character;
  Scalar totalMass = 0;
  Vec3 sum{};
  for (size_t i = 0; i < jointIndices.size(); ++i) {
    const int joint = jointIndices[i];
    MOMENTUM_VALID_ARGUMENT(joint >= 0 && static_cast<size_t>(joint) < state.jointStates.size(),
                            "center-of-mass joint index out of range");
    const Vec3 point = state.jointStates[static_cast<size_t>(joint)]
                           .transform.transformPoint(offsets.empty() ? Vec3{} : offsets[i]);
    totalMass += masses[i];
    sum += point * masses[i];
  }
  MOMENTUM_VALID_ARGUMENT(totalMass > Scalar(1e-12), "total mass must be positive");
  return sum / totalMass;
}

}  // namespace

Vec3 computeCenterOfMass(const Character& character, const SkeletonState& state) {
  if (!character.physicalProperties.empty()) {
    std::vector<int> jointIndices;
    std::vector<Scalar> masses;
    std::vector<Vec3> offsets;
    for (const JointPhysicalProperties& props : character.physicalProperties) {
      if (props.mass <= 0) continue;
      jointIndices.push_back(props.jointIndex);
      masses.push_back(props.mass);
      offsets.push_back(props.centerOfMassOffset);
    }
    if (!jointIndices.empty()) {
      return physicalCenterOfMass(character, state, jointIndices, masses, offsets);
    }
  }
  std::vector<int> jointIndices;
  std::vector<Scalar> masses;
  std::vector<Vec3> offsets;
  jointIndices.reserve(character.skeleton.joints.size());
  masses.reserve(character.skeleton.joints.size());
  offsets.reserve(character.skeleton.joints.size());
  for (size_t i = 0; i < character.skeleton.joints.size(); ++i) {
    jointIndices.push_back(static_cast<int>(i));
    masses.push_back(Scalar(1));
    offsets.push_back(Vec3{});
  }
  return physicalCenterOfMass(character, state, jointIndices, masses, offsets);
}

BalanceSolver::BalanceSolver(const Character& character) : character_(character) {}

BalanceDiagnostics BalanceSolver::diagnose(const ModelParameters& parameters,
                                           const BalanceSettings& settings) const {
  BalanceDiagnostics diagnostics;
  const SkeletonState state = detail::evaluateCharacterState(character_, parameters);
  diagnostics.centerOfMass = computeCenterOfMass(character_, state);
  diagnostics.projectedCenterOfMass =
      settings.projectComToSupportPlane ? settings.supportPlane.project(diagnostics.centerOfMass)
                                        : diagnostics.centerOfMass;
  diagnostics.contacts = resolveContacts(character_, state, settings);
  if (!diagnostics.contacts.empty()) {
    diagnostics.supportCentroid = computeCentroid(diagnostics.contacts, settings.supportPlane);
  } else {
    diagnostics.supportCentroid = settings.supportPlane.project(diagnostics.centerOfMass);
  }
  if (settings.useExplicitComTarget) {
    diagnostics.comTarget = settings.explicitComTarget;
  } else if (settings.projectComToSupportCenter && !diagnostics.contacts.empty()) {
    diagnostics.comTarget = diagnostics.supportCentroid;
  } else if (settings.projectComToSupportPlane) {
    diagnostics.comTarget = diagnostics.supportCentroid;
  } else {
    diagnostics.comTarget = diagnostics.centerOfMass;
  }
  diagnostics.comError = (diagnostics.projectedCenterOfMass - diagnostics.comTarget).norm();
  diagnostics.supportError = 0;
  for (const SupportContact& contact : diagnostics.contacts) {
    diagnostics.supportError =
        std::max(diagnostics.supportError, std::abs(settings.supportPlane.signedDistance(contact.position)));
  }
  return diagnostics;
}

PoseSolveResult BalanceSolver::solve(ModelParameters& parameters,
                                     std::span<const PoseTarget> poseTargets,
                                     const BalanceSettings& settings,
                                     const PoseSolveOptions& options,
                                     BalanceDiagnostics* outDiagnostics) const {
  MOMENTUM_VALID_ARGUMENT(static_cast<int>(parameters.size()) ==
                              character_.parameterTransform.numModelParameters(),
                          "model parameter size does not match character model parameter count");
  const SkeletonState initialState = detail::evaluateCharacterState(character_, parameters);
  const Vec3 initialCom = computeCenterOfMass(character_, initialState);
  const std::vector<SupportContact> initialContacts =
      resolveContacts(character_, initialState, settings);
  const Vec3 initialProjectedCom = settings.projectComToSupportPlane
                                       ? settings.supportPlane.project(initialCom)
                                       : initialCom;
  const Vec3 supportTarget =
      initialContacts.empty()
          ? settings.supportPlane.project(initialCom)
          : computeCentroid(initialContacts, settings.supportPlane);
  Vec3 comTarget = settings.explicitComTarget;
  if (!settings.useExplicitComTarget) {
    if (settings.projectComToSupportCenter) {
      comTarget = supportTarget;
    } else {
      comTarget = initialProjectedCom;
    }
  }

  SkeletonSolverFunction function(character_);
  detail::addPoseTargetsToFunction(function, poseTargets);
  detail::addPosePriorToFunction(function, character_, options);

  if (settings.plantSupportContacts && !initialContacts.empty() && settings.supportPlantWeight > 0) {
    auto planted = std::make_shared<PositionErrorFunction>();
    planted->setWeight(1.0);
    for (const SupportContact& contact : initialContacts) {
      planted->addConstraint(contact.parentJoint, contact.parentOffset, contact.position,
                             settings.supportPlantWeight, "support_plant");
    }
    if (planted->jacobianSize() > 0) function.addErrorFunction(planted);
  }

  if (!settings.supportJoints.empty() && settings.supportPlantWeight > 0) {
    auto orientation = std::make_shared<OrientationErrorFunction>();
    orientation->setWeight(1.0);
    for (int joint : settings.supportJoints) {
      MOMENTUM_VALID_ARGUMENT(joint >= 0 &&
                                  static_cast<size_t>(joint) < initialState.jointStates.size(),
                              "support joint index out of range");
      const Quat restRotation = initialState.jointStates[static_cast<size_t>(joint)]
                                    .transform.rotation.normalized();
      orientation->addConstraint(joint, Quat::identity(), restRotation,
                                 settings.supportPlantWeight, "support_orientation");
    }
    if (orientation->jacobianSize() > 0) function.addErrorFunction(orientation);
  }

  if (settings.comWeight > 0) {
    auto com = std::make_shared<CenterOfMassErrorFunction>();
    com->setWeight(1.0);
    com->addConstraint(makeCenterOfMassConstraint(character_, comTarget, settings.comWeight,
                                                  settings.supportPlane,
                                                  settings.projectComToSupportPlane));
    function.addErrorFunction(com);
  }

  if (options.enforceLimits && !character_.parameterLimits.empty()) {
    auto limitFunction = std::make_shared<LimitErrorFunction>(character_.parameterLimits);
    limitFunction->setWeight(options.limitWeight);
    function.addErrorFunction(limitFunction);
  }

  GaussNewtonSolver solver(options.solver);
  PoseSolveResult result;
  result.solver = solver.solve(parameters, function);

  const SkeletonState finalState = detail::evaluateCharacterState(character_, parameters);
  result.targetErrors = detail::computePoseTargetErrors(character_, finalState, poseTargets);
  result.maxTargetError = 0;
  for (Scalar error : result.targetErrors) {
    result.maxTargetError = std::max(result.maxTargetError, error);
  }
  result.totalError = result.solver.error;

  if (outDiagnostics != nullptr) {
    BalanceDiagnostics diagnostics;
    diagnostics.centerOfMass = computeCenterOfMass(character_, finalState);
    diagnostics.projectedCenterOfMass =
        settings.projectComToSupportPlane
            ? settings.supportPlane.project(diagnostics.centerOfMass)
            : diagnostics.centerOfMass;
    diagnostics.contacts = resolveContacts(character_, finalState, settings);
    if (!diagnostics.contacts.empty()) {
      diagnostics.supportCentroid = computeCentroid(diagnostics.contacts, settings.supportPlane);
    } else {
      diagnostics.supportCentroid = settings.supportPlane.project(diagnostics.centerOfMass);
    }
    diagnostics.comTarget = comTarget;
    diagnostics.comError = (diagnostics.projectedCenterOfMass - diagnostics.comTarget).norm();
    diagnostics.targetErrors = result.targetErrors;
    diagnostics.maxTargetError = result.maxTargetError;
    diagnostics.supportError = 0;
    if (!initialContacts.empty()) {
      for (const SupportContact& initial : initialContacts) {
        const Vec3 currentPosition =
            finalState.jointStates[static_cast<size_t>(initial.parentJoint)]
                .transform.transformPoint(initial.parentOffset);
        diagnostics.supportError =
            std::max(diagnostics.supportError, (currentPosition - initial.position).norm());
      }
    }
    *outDiagnostics = std::move(diagnostics);
  }
  return result;
}

}  // namespace Momentum
