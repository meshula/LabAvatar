#pragma once

#include <MomentumLib/Solver/Solver.h>

namespace Momentum {

/// Dense damped Gauss-Newton solver with enabled-parameter subset and optional line search.
class GaussNewtonSolver : public Solver {
 public:
  explicit GaussNewtonSolver(SolverOptions options = {});
  [[nodiscard]] std::string_view name() const override { return "GaussNewton"; }

  SolverResult solve(ModelParameters& parameters, const SolverFunction& function) const override;
};

}  // namespace Momentum
