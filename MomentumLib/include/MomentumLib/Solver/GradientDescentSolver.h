#pragma once

#include <MomentumLib/Solver/Solver.h>

namespace Momentum {

/// Steepest-descent solver baseline over residual/Jacobian functions.
class GradientDescentSolver : public Solver {
 public:
  explicit GradientDescentSolver(GradientDescentSolverOptions options = {});
  [[nodiscard]] std::string_view name() const override { return "GradientDescent"; }

  void setLearningRate(Scalar learningRate);
  [[nodiscard]] Scalar learningRate() const { return learningRate_; }

  SolverResult solve(ModelParameters& parameters, const SolverFunction& function) const override;

 private:
  Scalar learningRate_ = 1e-1;
};

}  // namespace Momentum
