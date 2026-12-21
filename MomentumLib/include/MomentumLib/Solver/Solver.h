#pragma once

#include <MomentumLib/Math/LinearAlgebra.h>
#include <MomentumLib/Math/SparseMatrix.h>
#include <MomentumLib/Math/Types.h>
#include <MomentumLib/Model/ParameterTransform.h>

#include <string>
#include <string_view>
#include <vector>

namespace Momentum {

/// Options shared by iterative solvers.
struct SolverOptions {
  int minIterations = 1;
  int maxIterations = 20;
  /// Relative error-change convergence threshold.
  Scalar threshold = 1e-4;
  /// Damping added to the diagonal of the normal-equation matrix / step regularization.
  Scalar regularization = 1e-3;
  bool lineSearch = true;
};

struct GradientDescentSolverOptions : SolverOptions {
  Scalar learningRate = 1e-1;
};

struct SolverResult {
  Scalar error = 0;
  int iterations = 0;
  std::vector<Scalar> errorHistory;
  bool converged = false;
};

/// Abstract residual/Jacobian function over model parameters.
/// Residuals are weighted so that solver objective is 0.5 * sum_i residuals[i]^2.
class SolverFunction {
 public:
  virtual ~SolverFunction() = default;
  virtual int numParameters() const = 0;
  virtual int numResiduals() const = 0;
  /// Evaluates residuals and, if jacobian != nullptr, fills a dense Jacobian of shape
  /// numResiduals() x numParameters() with d(residual)/d(parameter).
  virtual void evaluate(const ModelParameters& parameters,
                        std::vector<Scalar>& residuals,
                        DenseMatrix* jacobian) const = 0;
};

/// Base class for iterative solvers with enabled-parameter subset support.
class Solver {
 public:
  Solver(std::string nameIn, SolverOptions options = {});
  virtual ~Solver() = default;

  virtual SolverResult solve(ModelParameters& parameters, const SolverFunction& function) const = 0;
  [[nodiscard]] virtual std::string_view name() const { return name_; }

  void setOptions(const SolverOptions& options);
  [[nodiscard]] const SolverOptions& options() const { return options_; }

  /// Restricts optimization to the enabled model parameters. Passing a set of a different
  /// size than numParameters resets to all-enabled/enabled validation on solve.
  void setEnabledParameters(const ParameterSet& enabled);
  void clearEnabledParameters();
  [[nodiscard]] bool hasEnabledParameters() const { return enabledSet_; }
  [[nodiscard]] const ParameterSet& enabledParameters() const { return enabledParameters_; }

 protected:
  [[nodiscard]] std::vector<int> enabledIndices(const SolverFunction& function) const;
  static Scalar residualObjective(const std::vector<Scalar>& residuals);

  std::string name_;
  SolverOptions options_;
  ParameterSet enabledParameters_;
  bool enabledSet_ = false;
};

}  // namespace Momentum
