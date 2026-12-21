#include "TestHarness.h"
#include "TestFixture.h"

#include <MomentumLib/Pose/Constraints.h>
#include <MomentumLib/Solver/GaussNewtonSolver.h>
#include <MomentumLib/Solver/GradientDescentSolver.h>
#include <MomentumLib/Solver/SkeletonSolverFunction.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

using namespace Momentum;
using namespace momentum_test;

namespace {

void checkFunctionJacobian(const Character& character,
                           const ModelParameters& params,
                           const std::shared_ptr<SkeletonErrorFunction>& error,
                           const char* label) {
  SkeletonSolverFunction function(character);
  function.addErrorFunction(error);
  std::vector<Scalar> residuals;
  DenseMatrix jacobian;
  function.evaluate(params, residuals, &jacobian);
  TEST_REQUIRE(static_cast<int>(residuals.size()) == function.numResiduals());
  TEST_REQUIRE(jacobian.rows == function.numResiduals());
  TEST_REQUIRE(jacobian.cols == function.numParameters());

  const Scalar eps = 1e-6;
  for (int col = 0; col < function.numParameters(); ++col) {
    ModelParameters plus = params;
    ModelParameters minus = params;
    plus[static_cast<size_t>(col)] += eps;
    minus[static_cast<size_t>(col)] -= eps;
    std::vector<Scalar> rPlus;
    std::vector<Scalar> rMinus;
    function.evaluate(plus, rPlus, nullptr);
    function.evaluate(minus, rMinus, nullptr);
    for (int row = 0; row < function.numResiduals(); ++row) {
      const Scalar numeric =
          (rPlus[static_cast<size_t>(row)] - rMinus[static_cast<size_t>(row)]) / (2 * eps);
      const Scalar analytic = jacobian(row, col);
      const Scalar tolerance = 1e-4 + 1e-4 * std::abs(numeric);
      if (std::abs(numeric - analytic) > tolerance) {
        ::momentum_test::fail(
            __FILE__, __LINE__,
            std::string(label) + ": finite-diff mismatch row=" + std::to_string(row) +
                " col=" + std::to_string(col) + " analytic=" + std::to_string(analytic) +
                " numeric=" + std::to_string(numeric));
        return;
      }
    }
  }
}

ModelParameters nonzeroChainParams() {
  return {0.2, -0.3, 0.4, 0.1, 0.5, -0.2};
}

}  // namespace

MOMENTUM_TEST_CASE(ConstraintJacobiansMatchFiniteDifferences) {
  const Character chain = makeChainCharacter();
  const ModelParameters chainParams = nonzeroChainParams();

  auto position = std::make_shared<PositionErrorFunction>();
  position->addConstraint(2, Vec3{0, 0.5, 0}, Vec3{0.4, 2.2, 0.3}, 2.0);
  checkFunctionJacobian(chain, chainParams, position, "Position");

  auto orientation = std::make_shared<OrientationErrorFunction>();
  orientation->addConstraint(1, Quat::fromAxisAngle(Vec3::unitY(), 0.2),
                             Quat::fromAxisAngle(Vec3::unitX(), -0.4), 1.5);
  checkFunctionJacobian(chain, chainParams, orientation, "Orientation");

  auto aim = std::make_shared<AimErrorFunction>();
  aim->addConstraint(2, Vec3{0, 0.2, 0}, Vec3{0.7, 0.1, -0.3}, Vec3{1, 1.5, 0.2}, 1.0);
  checkFunctionJacobian(chain, chainParams, aim, "Aim");

  auto fixedAxis = std::make_shared<FixedAxisErrorFunction>();
  fixedAxis->addConstraint(2, Vec3{1, 0, 0}, Vec3{0.5, 0.8, 0.2}, 1.0);
  checkFunctionJacobian(chain, chainParams, fixedAxis, "FixedAxis");

  auto distance = std::make_shared<JointToJointDistanceErrorFunction>();
  distance->addConstraint(1, Vec3{0, 0.2, 0}, 2, Vec3{0, 0.1, 0}, 0.7, 1.2);
  checkFunctionJacobian(chain, chainParams, distance, "JointToJointDistance");

  auto pointDistance = std::make_shared<DistanceErrorFunction>();
  pointDistance->addConstraint(2, Vec3{0, 0.2, 0}, Vec3{0.5, 1.0, -0.2}, 0.6, 0.8);
  checkFunctionJacobian(chain, chainParams, pointDistance, "Distance");

  auto prior = std::make_shared<ParameterPriorErrorFunction>();
  prior->addConstraint(0, 0.1, 2.0);
  prior->addConstraint(4, -0.2, 0.5);
  checkFunctionJacobian(chain, chainParams, prior, "ParameterPrior");

  auto plane = std::make_shared<PlaneErrorFunction>(Vec3{0, 1, 0}, 3.0);
  plane->addConstraint(2, Vec3{0, 0.3, 0}, 1.0);
  checkFunctionJacobian(chain, chainParams, plane, "Plane");
}

MOMENTUM_TEST_CASE(PoseConstraintJacobiansMatchFiniteDifferences) {
  const Character humanoid = makeHumanoidCharacter();
  ModelParameters params(static_cast<size_t>(humanoid.parameterTransform.numModelParameters()), 0.0);
  for (size_t i = 0; i < params.size(); i += 7) params[i] = 0.05 * static_cast<Scalar>(i % 5);

  auto com = std::make_shared<CenterOfMassErrorFunction>();
  CenterOfMassConstraint comConstraint;
  comConstraint.jointIndices = {0, 1, 2, 4, 7};
  comConstraint.masses = {10, 6, 8, 5, 5};
  comConstraint.offsets = {Vec3{}, Vec3{0, 0.1, 0}, Vec3{0, 0.2, 0}, Vec3{}, Vec3{}};
  comConstraint.target = Vec3{0.05, 0.8, 0.02};
  comConstraint.weight = 1.0;
  com->addConstraint(comConstraint);
  checkFunctionJacobian(humanoid, params, com, "CenterOfMass");

  CenterOfMassConstraint projected = comConstraint;
  projected.projectToPlane = true;
  projected.projectionNormal = Vec3{0, 2, 0};
  projected.projectionOffset = 0.4;
  projected.target = Vec3{0.05, 0.2, 0.02};
  auto comProjected = std::make_shared<CenterOfMassErrorFunction>();
  comProjected->addConstraint(projected);
  checkFunctionJacobian(humanoid, params, comProjected, "CenterOfMassProjected");
}

MOMENTUM_TEST_CASE(LimitErrorFunctionJacobiansMatchFiniteDifferences) {
  Character character = makeChainCharacter();
  character.parameterLimits.clear();
  character.parameterLimits.push_back(ParameterLimit::minMax(0, 1.0, 2.0, 1.0));
  character.parameterLimits.push_back(ParameterLimit::minMaxJoint(2, RX, 1.0, 2.0, false, 1.0));
  character.parameterLimits.push_back(ParameterLimit::linear(0, 1, 2.0, 0.5, 0, 0, 1.0));
  character.parameterLimits.push_back(
      ParameterLimit::linearJoint(2, RX, 2, RY, 1.0, 0.1, 0, 0, 1.0));
  character.parameterLimits.push_back(
      ParameterLimit::halfPlane(2, 3, Vec2{0.5, 0.5}, 10.0, 1.0));
  character.parameterLimits.push_back(ParameterLimit::ellipsoidConstraint(
      Transform::identity(), Vec3{}, 0, 0, 1.0));  // deferred row count = 0

  auto limits = std::make_shared<LimitErrorFunction>(character.parameterLimits);
  TEST_CHECK(limits->jacobianSize() == 5);
  checkFunctionJacobian(character, nonzeroChainParams(), limits, "Limits");
}

MOMENTUM_TEST_CASE(GaussNewtonSolvesReachableReachDeterministically) {
  const Character character = makeChainCharacter();
  auto position = std::make_shared<PositionErrorFunction>();
  position->addConstraint(2, Vec3{0, 1, 0}, Vec3{0.8, 1.6, 0.3}, 1.0);
  SkeletonSolverFunction function(character);
  function.addErrorFunction(position);

  ModelParameters params(6, Scalar(0));
  SolverOptions options;
  options.maxIterations = 60;
  options.threshold = 1e-8;
  options.regularization = 1e-5;
  GaussNewtonSolver solver(options);
  const SolverResult result = solver.solve(params, function);
  TEST_CHECK(result.converged);
  TEST_CHECK(result.error < 1e-10);
  std::vector<Scalar> residuals;
  function.evaluate(params, residuals, nullptr);
  Scalar sumSquares = 0;
  for (Scalar r : residuals) sumSquares += r * r;
  TEST_CHECK(std::sqrt(sumSquares) < 1e-5);

  ModelParameters repeat(6, Scalar(0));
  const SolverResult second = solver.solve(repeat, function);
  TEST_CHECK(second.error == result.error);
  for (size_t i = 0; i < params.size(); ++i) {
    TEST_CHECK(params[i] == repeat[i]);
  }
}

MOMENTUM_TEST_CASE(SolverRespectsDisabledParametersAndErrors) {
  const Character character = makeChainCharacter();
  auto position = std::make_shared<PositionErrorFunction>();
  position->addConstraint(2, Vec3{0, 1, 0}, Vec3{0.6, 1.8, 0.2}, 1.0);
  SkeletonSolverFunction function(character);
  function.addErrorFunction(position);

  ModelParameters params(6, Scalar(0));
  SolverOptions options;
  options.maxIterations = 40;
  options.threshold = 1e-8;
  GaussNewtonSolver solver(options);
  ParameterSet enabled(6, false);
  enabled.set(0);
  enabled.set(1);
  enabled.set(2);
  solver.setEnabledParameters(enabled);
  (void)solver.solve(params, function);
  TEST_CHECK_NEAR(params[3], 0.0, 0.0);
  TEST_CHECK_NEAR(params[4], 0.0, 0.0);
  TEST_CHECK_NEAR(params[5], 0.0, 0.0);

  ModelParameters wrongSize(3, Scalar(0));
  bool threw = false;
  try {
    (void)solver.solve(wrongSize, function);
  } catch (const std::exception&) {
    threw = true;
  }
  TEST_CHECK(threw);
}

MOMENTUM_TEST_CASE(GradientDescentReducesError) {
  const Character character = makeChainCharacter();
  auto position = std::make_shared<PositionErrorFunction>();
  position->addConstraint(2, Vec3{0, 1, 0}, Vec3{0.5, 1.9, 0.15}, 1.0);
  SkeletonSolverFunction function(character);
  function.addErrorFunction(position);

  ModelParameters params(6, Scalar(0));
  GradientDescentSolverOptions options;
  options.maxIterations = 80;
  options.learningRate = 0.5;
  options.threshold = 1e-7;
  options.lineSearch = true;
  GradientDescentSolver solver(options);
  const SolverResult result = solver.solve(params, function);
  TEST_CHECK(result.error < 0.5);
  TEST_CHECK(result.errorHistory.front() > result.error);
  TEST_CHECK(result.converged || result.iterations == 80);
}

int main() {
  return momentum_test::runAll("test_solver");
}
