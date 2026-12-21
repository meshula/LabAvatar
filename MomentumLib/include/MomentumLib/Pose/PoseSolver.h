#pragma once

#include <MomentumLib/Math/Types.h>
#include <MomentumLib/Model/Character.h>
#include <MomentumLib/Model/SkeletonState.h>
#include <MomentumLib/Solver/Solver.h>

#include <span>
#include <string>
#include <vector>

namespace Momentum {

enum class PoseTargetKind { Position, Orientation, Aim, FixedAxis };

/// A single kinematic posing goal for the PoseSolver facade.
struct PoseTarget {
  PoseTargetKind kind = PoseTargetKind::Position;
  int joint = kInvalidJoint;
  Vec3 localOffset{};
  Vec3 localDirection{0, 0, 1};
  Vec3 targetPosition{};
  Quat targetRotation{0, 0, 0, 1};
  Vec3 targetDirection{1, 0, 0};
  Scalar weight = 1;
  std::string name;

  static PoseTarget position(int jointIn,
                             const Vec3& target,
                             const Vec3& localOffsetIn = {},
                             Scalar weightIn = 1,
                             std::string nameIn = {});
  static PoseTarget orientation(int jointIn,
                                const Quat& target,
                                Scalar weightIn = 1,
                                std::string nameIn = {});
  static PoseTarget aim(int jointIn,
                        const Vec3& localPoint,
                        const Vec3& localDir,
                        const Vec3& globalTarget,
                        Scalar weightIn = 1,
                        std::string nameIn = {});
  static PoseTarget fixedAxis(int jointIn,
                              const Vec3& localAxis,
                              const Vec3& globalAxis,
                              Scalar weightIn = 1,
                              std::string nameIn = {});
};

struct PoseSolveOptions {
  SolverOptions solver{};
  bool enforceLimits = true;
  Scalar limitWeight = 1.0;
  /// Optional quadratic prior keeping model parameters near priorTargets (0 disables).
  Scalar priorWeight = 0;
  std::vector<Scalar> priorTargets;
};

struct PoseSolveResult {
  SolverResult solver;
  Scalar totalError = 0;
  Scalar maxTargetError = 0;
  std::vector<Scalar> targetErrors;
};

/// Target-driven kinematic pose solver facade (Gumby-style manipulation).
class PoseSolver {
 public:
  explicit PoseSolver(const Character& character);

  PoseSolveResult solve(ModelParameters& parameters,
                        std::span<const PoseTarget> targets,
                        const PoseSolveOptions& options = {}) const;

  [[nodiscard]] const Character& character() const { return character_; }

  [[nodiscard]] std::vector<Scalar> evaluateTargetErrors(
      const Character& character,
      const SkeletonState& state,
      std::span<const PoseTarget> targets) const;

 private:
  const Character& character_;
};

}  // namespace Momentum
