#pragma once

#include <MomentumLib/Solver/SkeletonErrorFunction.h>
#include <MomentumLib/Solver/Solver.h>

#include <memory>
#include <vector>

namespace Momentum {

/// SolverFunction that evaluates a Character and its attached SkeletonErrorFunctions.
class SkeletonSolverFunction : public SolverFunction {
 public:
  explicit SkeletonSolverFunction(const Character& character);

  SkeletonSolverFunction(const SkeletonSolverFunction&) = delete;
  SkeletonSolverFunction& operator=(const SkeletonSolverFunction&) = delete;

  void addErrorFunction(std::shared_ptr<SkeletonErrorFunction> errorFunction);
  void clearErrorFunctions();
  [[nodiscard]] const std::vector<std::shared_ptr<SkeletonErrorFunction>>& errorFunctions() const {
    return errorFunctions_;
  }
  [[nodiscard]] const Character& character() const { return character_; }
  [[nodiscard]] const SkeletonState& lastState() const { return lastState_; }

  [[nodiscard]] int numParameters() const override;
  [[nodiscard]] int numResiduals() const override;

  void evaluate(const ModelParameters& parameters,
                std::vector<Scalar>& residuals,
                DenseMatrix* jacobian) const override;

 private:
  const Character& character_;
  std::vector<std::shared_ptr<SkeletonErrorFunction>> errorFunctions_;
  mutable SkeletonState lastState_;
  mutable JointParameters lastJointParameters_;
};

}  // namespace Momentum
