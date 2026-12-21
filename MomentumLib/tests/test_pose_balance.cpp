#include "TestHarness.h"
#include "TestFixture.h"

#include <MomentumLib/Pose/BalanceSolver.h>
#include <MomentumLib/Pose/Constraints.h>
#include <MomentumLib/Pose/PoseSolver.h>
#include <MomentumLib/Pose/SupportContacts.h>
#include <MomentumLib/Solver/SkeletonSolverFunction.h>

#include <cmath>
#include <vector>

using namespace Momentum;
using namespace momentum_test;

MOMENTUM_TEST_CASE(SupportPlaneAndFloorContacts) {
  TEST_CHECK(isFloorLocatorName("FloorL"));
  TEST_CHECK(isFloorLocatorName("FloorR"));
  TEST_CHECK(!isFloorLocatorName("HandL"));
  TEST_CHECK(!isFloorLocatorName("floor"));

  const SupportPlane plane{Vec3{0, 2, 0}, 1.0};  // 2*y = 1 -> y = 0.5
  TEST_CHECK_NEAR(plane.signedDistance(Vec3{0, 1, 0}), 0.5, 1e-12);
  const Vec3 projected = plane.project(Vec3{2, 3, -4});
  TEST_CHECK_NEAR(projected.x, 2.0, 1e-12);
  TEST_CHECK_NEAR(projected.y, 0.5, 1e-12);
  TEST_CHECK_NEAR(projected.z, -4.0, 1e-12);

  const Character humanoid = makeHumanoidCharacter();
  const ModelParameters params(static_cast<size_t>(humanoid.parameterTransform.numModelParameters()),
                               Scalar(0));
  const SkeletonState state = evaluateState(humanoid, params);
  const SupportPlane ground{Vec3{0, 1, 0}, 0.0};
  const SupportContactList contacts =
      computeSupportContacts(humanoid, state, 0.05, ground);
  TEST_CHECK(contacts.floorLocatorPositions.size() == 2);
  TEST_CHECK(contacts.contacts.size() == 2);
  for (const SupportContact& contact : contacts.contacts) {
    TEST_CHECK_NEAR(ground.signedDistance(contact.position), 0.0, 1e-9);
    TEST_CHECK(contact.parentJoint >= 0);
  }
  const SupportContactList none =
      computeSupportContacts(humanoid, state, -0.01, ground);
  TEST_CHECK(none.contacts.empty());
  TEST_CHECK(none.floorLocatorPositions.size() == 2);
  const std::vector<Vec3> positions = computeSupportContactPositions(humanoid, state, 0.05, ground);
  TEST_CHECK(positions.size() == 2);
}

MOMENTUM_TEST_CASE(PoseSolverReachesAndReportsTargetErrors) {
  const Character character = makeChainCharacter();
  const ModelParameters initial(6, Scalar(0));
  const SkeletonState initialState = evaluateState(character, initial);
  const Vec3 tip = initialState.jointStates[2].transform.transformPoint(Vec3{0, 1, 0});
  const std::vector<PoseTarget> targets{
      PoseTarget::position(2, tip + Vec3{0.4, -0.2, 0.3}, Vec3{0, 1, 0}, 1.0, "reach")};
  ModelParameters params = initial;
  PoseSolveOptions options;
  options.solver.maxIterations = 60;
  options.solver.threshold = 1e-8;
  options.solver.regularization = 1e-5;
  PoseSolver solver(character);
  const PoseSolveResult result = solver.solve(params, targets, options);
  TEST_CHECK(result.targetErrors.size() == 1);
  TEST_CHECK(result.maxTargetError < 1e-4);
  TEST_CHECK(result.solver.error < 1e-8);
  TEST_CHECK(result.solver.converged);

  const SkeletonState solved = evaluateState(character, params);
  const Vec3 solvedTip = solved.jointStates[2].transform.transformPoint(Vec3{0, 1, 0});
  TEST_CHECK_NEAR((solvedTip - (tip + Vec3{0.4, -0.2, 0.3})).norm(), 0.0, 1e-4);

  // Invalid target joint throws during solve.
  ModelParameters badParams = initial;
  std::vector<PoseTarget> badTargets{
      PoseTarget::position(99, Vec3{0, 0, 0}, Vec3{}, 1.0, "bad")};
  bool threw = false;
  try {
    (void)solver.solve(badParams, badTargets, options);
  } catch (const std::exception&) {
    threw = true;
  }
  TEST_CHECK(threw);
}

MOMENTUM_TEST_CASE(OrientationAndFixedAxisPoseTargets) {
  const Character character = makeChainCharacter();
  const ModelParameters initial(6, Scalar(0));
  const Quat targetRotation = Quat::fromAxisAngle(Vec3::unitY(), 0.6);
  std::vector<PoseTarget> targets{
      PoseTarget::orientation(2, targetRotation, 1.0, "turn"),
      PoseTarget::fixedAxis(1, Vec3::unitX(), Vec3::unitZ(), 0.5, "axis")};
  ModelParameters params = initial;
  PoseSolveOptions options;
  options.solver.maxIterations = 80;
  options.solver.threshold = 1e-8;
  options.solver.regularization = 1e-4;
  PoseSolver solver(character);
  const PoseSolveResult result = solver.solve(params, targets, options);
  TEST_CHECK(result.targetErrors.size() == 2);
  TEST_CHECK(result.maxTargetError < 0.05);
  const SkeletonState state = evaluateState(character, params);
  const Mat3 world = state.jointStates[2].transform.rotation.toMat3();
  const Mat3 targetMat = targetRotation.normalized().toMat3();
  const Scalar orientationError =
      (world.col(0) - targetMat.col(0)).norm() +
      (world.col(1) - targetMat.col(1)).norm() +
      (world.col(2) - targetMat.col(2)).norm();
  TEST_CHECK(orientationError < 0.15);
}

MOMENTUM_TEST_CASE(BalanceSolverBalancesAndPlantsFeet) {
  const Character humanoid = makeHumanoidCharacter();
  const int nParams = humanoid.parameterTransform.numModelParameters();
  ModelParameters initial(static_cast<size_t>(nParams), Scalar(0));
  const SkeletonState initialState = evaluateState(humanoid, initial);
  const int handJoint = humanoid.skeleton.findJointOrThrow("l_hand");
  const Vec3 handStart = initialState.jointStates[static_cast<size_t>(handJoint)].transform.translation;
  const std::vector<PoseTarget> targets{
      PoseTarget::position(handJoint, handStart + Vec3{0.3, 0.25, 0.35}, Vec3{}, 1.0, "reach")};

  BalanceSettings settings;
  settings.supportPlane = SupportPlane{Vec3{0, 1, 0}, 0.0};
  settings.contactHeight = 0.05;
  settings.supportJoints = {humanoid.skeleton.findJointOrThrow("l_foot"),
                            humanoid.skeleton.findJointOrThrow("r_foot")};
  settings.plantSupportContacts = true;
  settings.comWeight = 5.0;
  settings.supportPlantWeight = 2.0;
  settings.projectComToSupportCenter = true;
  settings.projectComToSupportPlane = true;

  PoseSolveOptions options;
  options.solver.maxIterations = 80;
  options.solver.threshold = 1e-6;
  options.solver.regularization = 1e-4;
  options.priorWeight = 0.01;
  options.priorTargets = initial;

  ModelParameters params = initial;
  BalanceSolver solver(humanoid);
  BalanceDiagnostics diagnostics;
  const PoseSolveResult result =
      solver.solve(params, targets, settings, options, &diagnostics);
  TEST_CHECK(result.targetErrors.size() == 1);
  TEST_CHECK(result.maxTargetError < 0.15);
  TEST_CHECK(diagnostics.contacts.size() == 2);
  TEST_CHECK(diagnostics.comError < 0.05);
  TEST_CHECK(diagnostics.supportError < 0.02);
  TEST_CHECK_NEAR(diagnostics.projectedCenterOfMass.y, 0.0, 1e-9);
  TEST_CHECK_NEAR(diagnostics.comTarget.y, 0.0, 1e-9);

  // Diagnose at the solved parameters is consistent.
  const BalanceDiagnostics diagnosed = solver.diagnose(params, settings);
  TEST_CHECK_NEAR(diagnosed.centerOfMass.x, diagnostics.centerOfMass.x, 1e-9);
  TEST_CHECK_NEAR(diagnosed.centerOfMass.y, diagnostics.centerOfMass.y, 1e-9);
  TEST_CHECK(!diagnosed.contacts.empty());

  // Determinism: repeat from initial with fresh solver produces identical parameters.
  ModelParameters repeat = initial;
  BalanceSolver solver2(humanoid);
  BalanceDiagnostics repeatDiagnostics;
  const PoseSolveResult repeatResult =
      solver2.solve(repeat, targets, settings, options, &repeatDiagnostics);
  for (int i = 0; i < nParams; ++i) {
    TEST_CHECK_NEAR(params[static_cast<size_t>(i)], repeat[static_cast<size_t>(i)], 1e-12);
  }
  TEST_CHECK_NEAR(result.maxTargetError, repeatResult.maxTargetError, 1e-12);
  TEST_CHECK_NEAR(diagnostics.comError, repeatDiagnostics.comError, 1e-12);
}

MOMENTUM_TEST_CASE(CenterOfMassAndBalanceEdgeCases) {
  const Character humanoid = makeHumanoidCharacter();
  ModelParameters params(static_cast<size_t>(humanoid.parameterTransform.numModelParameters()),
                         Scalar(0));
  const SkeletonState state = evaluateState(humanoid, params);
  const Vec3 com = computeCenterOfMass(humanoid, state);
  TEST_CHECK(com.allFinite());
  TEST_CHECK(com.y > 0.4);
  TEST_CHECK(com.y < 1.5);

  CenterOfMassConstraint invalid;
  invalid.jointIndices = {0};
  invalid.masses = {0};
  invalid.target = Vec3{};
  auto invalidFn = std::make_shared<CenterOfMassErrorFunction>();
  invalidFn->addConstraint(invalid);
  SkeletonSolverFunction function(humanoid);
  function.addErrorFunction(invalidFn);
  std::vector<Scalar> residuals;
  DenseMatrix jacobian;
  bool threw = false;
  try {
    function.evaluate(params, residuals, &jacobian);
  } catch (const std::exception&) {
    threw = true;
  }
  TEST_CHECK(threw);
}

int main() {
  return momentum_test::runAll("test_pose_balance");
}
