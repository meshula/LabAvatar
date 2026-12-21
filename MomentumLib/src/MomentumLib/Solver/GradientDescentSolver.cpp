#include <MomentumLib/Solver/GradientDescentSolver.h>

#include <MomentumLib/Common/Checks.h>

#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace Momentum {

GradientDescentSolver::GradientDescentSolver(GradientDescentSolverOptions options)
    : Solver("GradientDescent", options), learningRate_(options.learningRate) {}

void GradientDescentSolver::setLearningRate(Scalar learningRate) {
  MOMENTUM_VALID_ARGUMENT(learningRate > 0, "learningRate must be positive");
  learningRate_ = learningRate;
}

SolverResult GradientDescentSolver::solve(ModelParameters& parameters,
                                          const SolverFunction& function) const {
  const int nParams = function.numParameters();
  MOMENTUM_VALID_ARGUMENT(static_cast<int>(parameters.size()) == nParams,
                          "model parameter size ", parameters.size(),
                          " does not match parameter count ", nParams);
  const std::vector<int> active = enabledIndices(function);
  const int nActive = static_cast<int>(active.size());
  const int nResiduals = function.numResiduals();

  SolverResult result;
  std::vector<Scalar> residuals;
  DenseMatrix jacobian;
  function.evaluate(parameters, residuals, &jacobian);
  MOMENTUM_REQUIRE(static_cast<int>(residuals.size()) == nResiduals,
                   "solver function residual count mismatch");
  Scalar error = residualObjective(residuals);
  result.errorHistory.push_back(error);
  result.error = error;
  if (!isFinite(error)) return result;
  if (nActive == 0 || nResiduals == 0 || options_.maxIterations == 0) {
    result.converged = true;
    return result;
  }

  bool converged = false;
  for (int iteration = 0; iteration < options_.maxIterations; ++iteration) {
    std::vector<Scalar> gradient(static_cast<size_t>(nActive), Scalar(0));
    for (int r = 0; r < nResiduals; ++r) {
      const Scalar res = residuals[static_cast<size_t>(r)];
      for (int c = 0; c < nActive; ++c) {
        gradient[static_cast<size_t>(c)] +=
            jacobian(r, active[static_cast<size_t>(c)]) * res;
      }
    }

    Scalar gradNorm2 = 0;
    for (Scalar g : gradient) gradNorm2 += g * g;
    if (!isFinite(gradNorm2) || gradNorm2 <= Scalar(1e-28)) {
      converged = true;
      break;
    }

    Scalar alpha = learningRate_;
    Scalar bestError = error;
    Scalar bestAlpha = 0;
    std::vector<Scalar> bestResiduals;
    const int steps = options_.lineSearch ? 12 : 1;
    for (int step = 0; step < steps; ++step) {
      ModelParameters candidate = parameters;
      for (int c = 0; c < nActive; ++c) {
        candidate[static_cast<size_t>(active[static_cast<size_t>(c)])] -=
            alpha * gradient[static_cast<size_t>(c)];
      }
      std::vector<Scalar> candidateResiduals;
      function.evaluate(candidate, candidateResiduals, nullptr);
      const Scalar candidateError = residualObjective(candidateResiduals);
      if (isFinite(candidateError) && candidateError < bestError) {
        bestError = candidateError;
        bestAlpha = alpha;
        bestResiduals = std::move(candidateResiduals);
        if (!options_.lineSearch || candidateError <= error) break;
      }
      alpha *= Scalar(0.5);
    }

    if (bestAlpha <= 0) {
      if (iteration + 1 >= options_.minIterations) converged = true;
      break;
    }
    for (int c = 0; c < nActive; ++c) {
      parameters[static_cast<size_t>(active[static_cast<size_t>(c)])] -=
          bestAlpha * gradient[static_cast<size_t>(c)];
    }
    const Scalar previousError = error;
    error = bestError;
    result.iterations = iteration + 1;
    result.error = error;
    result.errorHistory.push_back(error);
    const Scalar relChange = previousError > std::numeric_limits<Scalar>::epsilon()
                                 ? (previousError - error) / previousError
                                 : Scalar(0);
    const Scalar absChange = previousError - error;
    if (result.iterations >= options_.minIterations &&
        (error <= Scalar(1e-14) || absChange <= Scalar(1e-12) ||
         (relChange >= 0 && relChange < options_.threshold))) {
      converged = true;
      break;
    }
    function.evaluate(parameters, residuals, &jacobian);
    error = residualObjective(residuals);
  }

  result.error = error;
  result.converged = converged;
  return result;
}

}  // namespace Momentum
