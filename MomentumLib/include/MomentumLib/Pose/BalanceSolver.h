#pragma once

#include <MomentumLib/Math/Types.h>
#include <MomentumLib/Model/Character.h>
#include <MomentumLib/Model/SkeletonState.h>
#include <MomentumLib/Pose/PoseSolver.h>
#include <MomentumLib/Pose/SupportContacts.h>

#include <span>
#include <vector>

namespace Momentum {

/// Settings for the auto-balance solve: support plane/contacts, CoM target, and weights.
struct BalanceSettings {
  SupportPlane supportPlane{};
  Scalar contactHeight = 0;
  /// Optional joints whose world orientation is held (for example foot bones).
  std::vector<int> supportJoints;
  /// Plant resolved support contacts at their initial world positions.
  bool plantSupportContacts = true;
  Scalar comWeight = 1.0;
  Scalar supportPlantWeight = 1.0;
  /// Target CoM at the support-contact centroid projected onto the support plane.
  bool projectComToSupportCenter = true;
  /// Constrain only the CoM component in the support plane (horizontal balance), ignoring the
  /// CoM height above the plane.
  bool projectComToSupportPlane = true;
  /// Use explicitComTarget instead of deriving the target from support contacts.
  bool useExplicitComTarget = false;
  Vec3 explicitComTarget{};
};

struct BalanceDiagnostics {
  Vec3 centerOfMass{};
  Vec3 projectedCenterOfMass{};
  Vec3 comTarget{};
  std::vector<SupportContact> contacts;
  Vec3 supportCentroid{};
  Scalar comError = 0;
  Scalar supportError = 0;
  Scalar maxTargetError = 0;
  std::vector<Scalar> targetErrors;
};

/// Computes the physical center of mass from character physical properties; if the character has
/// no physical properties, falls back to an equal-weight average of all joint positions.
[[nodiscard]] Vec3 computeCenterOfMass(const Character& character, const SkeletonState& state);

/// Pose-solver facade with automatic center-of-mass/support balancing.
class BalanceSolver {
 public:
  explicit BalanceSolver(const Character& character);

  PoseSolveResult solve(ModelParameters& parameters,
                        std::span<const PoseTarget> poseTargets,
                        const BalanceSettings& settings,
                        const PoseSolveOptions& options = {},
                        BalanceDiagnostics* outDiagnostics = nullptr) const;

  [[nodiscard]] BalanceDiagnostics diagnose(const ModelParameters& parameters,
                                            const BalanceSettings& settings) const;

  [[nodiscard]] const Character& character() const { return character_; }

 private:
  const Character& character_;
};

}  // namespace Momentum
