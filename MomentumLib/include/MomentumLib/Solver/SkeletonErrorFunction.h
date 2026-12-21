#pragma once

#include <MomentumLib/Common/Checks.h>
#include <MomentumLib/Math/LinearAlgebra.h>
#include <MomentumLib/Math/Types.h>
#include <MomentumLib/Model/Character.h>
#include <MomentumLib/Model/ParameterTransform.h>
#include <MomentumLib/Model/SkeletonState.h>

#include <vector>

namespace Momentum {

/// Base class for residual/Jacobian errors attached to a SkeletonSolverFunction.
///
/// Residuals are weighted so objective = 0.5 * sum residuals^2. Implementations add their
/// rows starting at `rowOffset` and, when jacobian != nullptr, accumulate derivatives into
/// rows [rowOffset, rowOffset + jacobianSize()) across all model-parameter columns.
class SkeletonErrorFunction {
 public:
  virtual ~SkeletonErrorFunction() = default;

  void setWeight(Scalar weight) {
    MOMENTUM_VALID_ARGUMENT(weight >= 0, "error function weight must be non-negative");
    weight_ = weight;
  }
  [[nodiscard]] Scalar weight() const { return weight_; }

  [[nodiscard]] virtual int jacobianSize() const = 0;

  virtual void evaluate(const ModelParameters& parameters,
                        const SkeletonState& state,
                        const Character& character,
                        int rowOffset,
                        std::vector<Scalar>& residuals,
                        DenseMatrix* jacobian) const = 0;

 protected:
  Scalar weight_ = 1;
};

}  // namespace Momentum
