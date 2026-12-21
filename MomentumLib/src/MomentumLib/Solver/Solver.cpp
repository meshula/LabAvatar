#include <MomentumLib/Solver/Solver.h>

#include <MomentumLib/Common/Checks.h>

#include <limits>
#include <utility>

namespace Momentum {

Solver::Solver(std::string nameIn, SolverOptions options)
    : name_(std::move(nameIn)), options_(options) {}

void Solver::setOptions(const SolverOptions& options) {
  MOMENTUM_VALID_ARGUMENT(options.maxIterations >= 0, "maxIterations must be non-negative");
  MOMENTUM_VALID_ARGUMENT(options.minIterations >= 0, "minIterations must be non-negative");
  MOMENTUM_VALID_ARGUMENT(options.threshold >= 0, "threshold must be non-negative");
  MOMENTUM_VALID_ARGUMENT(options.regularization >= 0, "regularization must be non-negative");
  options_ = options;
}

void Solver::setEnabledParameters(const ParameterSet& enabled) {
  enabledParameters_ = enabled;
  enabledSet_ = true;
}

void Solver::clearEnabledParameters() {
  enabledParameters_ = ParameterSet();
  enabledSet_ = false;
}

std::vector<int> Solver::enabledIndices(const SolverFunction& function) const {
  const int nParams = function.numParameters();
  std::vector<int> indices;
  if (!enabledSet_) {
    indices.reserve(static_cast<size_t>(nParams));
    for (int i = 0; i < nParams; ++i) indices.push_back(i);
    return indices;
  }
  MOMENTUM_VALID_ARGUMENT(static_cast<int>(enabledParameters_.size()) == nParams,
                          "enabled parameter set size ", enabledParameters_.size(),
                          " does not match parameter count ", nParams);
  indices.reserve(enabledParameters_.count());
  for (int i = 0; i < nParams; ++i) {
    if (enabledParameters_.test(static_cast<size_t>(i))) indices.push_back(i);
  }
  return indices;
}

Scalar Solver::residualObjective(const std::vector<Scalar>& residuals) {
  Scalar sum = 0;
  for (Scalar r : residuals) {
    if (!isFinite(r)) return std::numeric_limits<Scalar>::quiet_NaN();
    sum += r * r;
  }
  return Scalar(0.5) * sum;
}

}  // namespace Momentum
