#include <MomentumLib/Solver/GaussNewtonSolver.h>

#include <MomentumLib/Common/Checks.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace Momentum {

GaussNewtonSolver::GaussNewtonSolver(SolverOptions options)
    : Solver("GaussNewton", options) {}

SolverResult GaussNewtonSolver::solve(ModelParameters& parameters,
                                      const SolverFunction& function) const {
  const int nParams = function.numParameters();
  MOMENTUM_VALID_ARGUMENT(static_cast<int>(parameters.size()) == nParams,
                          "model parameter size ", parameters.size(),
                          " does not match parameter count ", nParams);
  const std::vector<int> active = enabledIndices(function);
  const int nActive = static_cast<int>(active.size());
  const int nResiduals = function.numResiduals();
  MOMENTUM_VALID_ARGUMENT(nResiduals >= 0, "negative residual count");

  SolverResult result;
  result.errorHistory.reserve(static_cast<size_t>(options_.maxIterations) + 1);

  std::vector<Scalar> residuals;
  DenseMatrix jacobian;
  function.evaluate(parameters, residuals, &jacobian);
  MOMENTUM_REQUIRE(static_cast<int>(residuals.size()) == nResiduals,
                   "solver function residual count mismatch");
  Scalar error = residualObjective(residuals);
  result.errorHistory.push_back(error);
  result.error = error;
  if (!isFinite(error)) {
    return result;
  }
  if (nActive == 0 || nResiduals == 0 || options_.maxIterations == 0) {
    result.converged = true;
    return result;
  }

  const Scalar baseLambda = std::max(options_.regularization, Scalar(1e-12));
  bool converged = false;

  for (int iteration = 0; iteration < options_.maxIterations; ++iteration) {
    DenseMatrix reducedJ(nResiduals, nActive, Scalar(0));
    for (int r = 0; r < nResiduals; ++r) {
      for (int c = 0; c < nActive; ++c) {
        reducedJ(r, c) = jacobian(r, active[static_cast<size_t>(c)]);
      }
    }

    DenseMatrix normal(nActive, nActive, Scalar(0));
    std::vector<Scalar> rhs(static_cast<size_t>(nActive), Scalar(0));
    std::fill(rhs.begin(), rhs.end(), Scalar(0));
    for (int r = 0; r < nResiduals; ++r) {
      const Scalar res = residuals[static_cast<size_t>(r)];
      for (int i = 0; i < nActive; ++i) {
        const Scalar ji = reducedJ(r, i);
        if (ji == 0) continue;
        rhs[static_cast<size_t>(i)] -= ji * res;
        for (int j = i; j < nActive; ++j) {
          normal(i, j) += ji * reducedJ(r, j);
        }
      }
    }
    for (int i = 0; i < nActive; ++i) {
      for (int j = 0; j < i; ++j) normal(i, j) = normal(j, i);
    }

    std::vector<Scalar> delta;
    bool solved = false;
    Scalar lambda = baseLambda;
    for (int attempt = 0; attempt < 8 && !solved; ++attempt) {
      DenseMatrix damped = normal;
      for (int i = 0; i < nActive; ++i) damped(i, i) += lambda;
      solved = solveLinearSystem(std::move(damped), rhs, delta);
      if (!solved) lambda *= Scalar(10);
    }
    if (!solved) {
      break;
    }

    Scalar deltaNorm = 0;
    for (Scalar d : delta) {
      if (!isFinite(d)) {
        deltaNorm = std::numeric_limits<Scalar>::infinity();
        break;
      }
      deltaNorm += d * d;
    }
    deltaNorm = std::sqrt(deltaNorm);
    if (!isFinite(deltaNorm)) {
      break;
    }
    if (deltaNorm <= Scalar(1e-15)) {
      result.iterations = iteration + 1;
      if (result.iterations >= options_.minIterations) converged = true;
      break;
    }

    Scalar alpha = 1;
    Scalar bestError = error;
    Scalar bestAlpha = 0;
    std::vector<Scalar> bestResiduals;
    const int steps = options_.lineSearch ? 8 : 1;
    for (int step = 0; step < steps; ++step) {
      ModelParameters candidate = parameters;
      for (int c = 0; c < nActive; ++c) {
        candidate[static_cast<size_t>(active[static_cast<size_t>(c)])] +=
            alpha * delta[static_cast<size_t>(c)];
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

    if (bestAlpha > 0 && isFinite(bestError)) {
      for (int c = 0; c < nActive; ++c) {
        parameters[static_cast<size_t>(active[static_cast<size_t>(c)])] +=
            bestAlpha * delta[static_cast<size_t>(c)];
      }
      const Scalar previousError = error;
      error = bestError;
      result.iterations = iteration + 1;
      result.error = error;
      result.errorHistory.push_back(error);
      if (error <= Scalar(1e-14) && result.iterations >= options_.minIterations) {
        converged = true;
        break;
      }
      const Scalar relChange =
          previousError > std::numeric_limits<Scalar>::epsilon()
              ? (previousError - error) / previousError
              : Scalar(0);
      const Scalar absChange = previousError - error;
      if (result.iterations >= options_.minIterations &&
          (absChange <= Scalar(1e-12) ||
           (relChange >= 0 && relChange < options_.threshold))) {
        converged = true;
        break;
      }
      function.evaluate(parameters, residuals, &jacobian);
      error = residualObjective(residuals);
    } else {
      if (iteration + 1 >= options_.minIterations) converged = true;
      break;
    }
  }

  result.error = error;
  result.converged = converged;
  return result;
}

}  // namespace Momentum
