#include <MomentumLib/Solver/SkeletonSolverFunction.h>

#include <MomentumLib/Common/Checks.h>

#include <utility>

namespace Momentum {

SkeletonSolverFunction::SkeletonSolverFunction(const Character& character)
    : character_(character) {}

void SkeletonSolverFunction::addErrorFunction(std::shared_ptr<SkeletonErrorFunction> errorFunction) {
  MOMENTUM_VALID_ARGUMENT(errorFunction != nullptr, "error function must not be null");
  errorFunctions_.push_back(std::move(errorFunction));
}

void SkeletonSolverFunction::clearErrorFunctions() { errorFunctions_.clear(); }

int SkeletonSolverFunction::numParameters() const {
  return character_.parameterTransform.numModelParameters();
}

int SkeletonSolverFunction::numResiduals() const {
  int total = 0;
  for (const auto& errorFunction : errorFunctions_) {
    total += errorFunction->jacobianSize();
  }
  return total;
}

void SkeletonSolverFunction::evaluate(const ModelParameters& parameters,
                                      std::vector<Scalar>& residuals,
                                      DenseMatrix* jacobian) const {
  const int nParams = numParameters();
  MOMENTUM_VALID_ARGUMENT(static_cast<int>(parameters.size()) == nParams,
                          "model parameter size ", parameters.size(),
                          " does not match character model parameter count ", nParams);
  const int nResiduals = numResiduals();
  residuals.assign(static_cast<size_t>(nResiduals), Scalar(0));
  if (jacobian != nullptr) {
    jacobian->resize(nResiduals, nParams, Scalar(0));
  }

  lastJointParameters_ = character_.parameterTransform.apply(parameters);
  lastJointParameters_ =
      applyPassiveJointParameterLimits(character_.parameterLimits, lastJointParameters_);
  lastState_.set(lastJointParameters_, character_.skeleton, true);

  int rowOffset = 0;
  for (const auto& errorFunction : errorFunctions_) {
    errorFunction->evaluate(parameters, lastState_, character_, rowOffset, residuals, jacobian);
    rowOffset += errorFunction->jacobianSize();
  }
  MOMENTUM_REQUIRE(rowOffset == nResiduals, "error function residual count mismatch");
}

}  // namespace Momentum
