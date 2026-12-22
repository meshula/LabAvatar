#pragma once

// GumbyPose — constraint-based ("Gumby") avatar posing built on Momentum
// constraints in the live LabAvatar package.
//
// Ownership:
//   - This module owns Gumby target/contact/mode state, constraint assembly,
//     solve orchestration, deterministic diagnostics and reset semantics.
//   - Momentum owns anatomical model parameters, JointLimits-derived
//     parameterLimits, physical properties and locators. Gumby solves model
//     parameters only; it never writes skeleton transforms directly.
//   - ReconciledPose owns composed anatomical/accessory transforms. Callers
//     apply solved state through ReconciledPose::applyMomentumState().
//   - The host showcase (for example LabGL/showcase/manipula_avatar) owns
//     placement, target-handle rigs, UI controls and presentation.
//
// Spaces and units:
//   - Targets are authored in avatar component space or world space and are
//     converted with GumbySolveOptions::placement before solving.
//   - Component space is the Momentum skeleton space (meters, +Y up, VRM
//     character forward -Z). Angles are radians; DOF UI layers convert units.
//   - Default contact support plane is world y = groundHeight (0 by default).
//     Placements without vertical offset/yaw-only changes do not change the
//     component-space support plane.

#include <MomentumLib/Math/Types.h>
#include <MomentumLib/Model/ParameterTransform.h>
#include <MomentumLib/Pose/SupportContacts.h>
#include <MomentumLib/Solver/Solver.h>

#include <string>
#include <vector>

namespace LabAvatar {

class RigModel;
class ReconciledPose;

namespace detail {
struct GumbyJoints {
  int head = -1;
  int neck = -1;
  int chest = -1;
  int upperChest = -1;
  int hips = -1;
  int leftUpperArm = -1;
  int rightUpperArm = -1;
  int leftLowerArm = -1;
  int rightLowerArm = -1;
  int leftHand = -1;
  int rightHand = -1;
  int leftUpperLeg = -1;
  int rightUpperLeg = -1;
  int leftLowerLeg = -1;
  int rightLowerLeg = -1;
  int leftFoot = -1;
  int rightFoot = -1;
  int leftToes = -1;
  int rightToes = -1;
  double leftArmUpperLen = 0.25;
  double leftArmLowerLen = 0.25;
  double rightArmUpperLen = 0.25;
  double rightArmLowerLen = 0.25;
  double leftLegUpperLen = 0.36;
  double leftLegLowerLen = 0.36;
  double rightLegUpperLen = 0.36;
  double rightLegLowerLen = 0.36;
  Momentum::Vec3 leftToeRestOffset{};
  Momentum::Vec3 rightToeRestOffset{};
};
}  // namespace detail

using Momentum::ModelParameters;
using Momentum::Quat;
using Momentum::Scalar;
using Momentum::SolverOptions;
using Momentum::Transform;
using Momentum::Vec3;

enum class GumbyTargetSpace { Component, World };
enum class GumbyContactMode { Free, ToePlant, BalanceLeft, BalanceRight, BalanceBoth };

[[nodiscard]] const char* toString(GumbyTargetSpace space);
[[nodiscard]] const char* toString(GumbyContactMode mode);

// ---------------------------------------------------------------------------
// Pose targets (all optional; disabled entries contribute no constraints)
// ---------------------------------------------------------------------------

struct GumbyAimTarget {
  bool enabled = false;
  Vec3 point{};
  GumbyTargetSpace space = GumbyTargetSpace::Component;
  Scalar weight = 1.0;
};

struct GumbyHandTarget {
  bool enabled = false;
  bool hasHandPosition = true;
  Vec3 handPosition{};
  Vec3 elbowPolePoint{};
  bool hasElbowPole = false;
  GumbyTargetSpace space = GumbyTargetSpace::Component;
  Scalar handWeight = 1.5;
  Scalar elbowWeight = 0.4;
};

struct GumbyLegTarget {
  bool enabled = false;
  Vec3 kneePolePoint{};
  bool hasKneePole = false;
  Vec3 footPosition{};
  bool hasFootPosition = false;
  Vec3 footFacing{0, 0, -1};
  bool hasFootFacing = false;
  Quat footOrientation{0, 0, 0, 1};
  bool hasFootOrientation = false;
  GumbyTargetSpace space = GumbyTargetSpace::Component;
  Scalar footWeight = 1.5;
  Scalar footOrientationWeight = 2.0;
  Scalar kneePoleWeight = 0.4;
};

struct GumbyStanceTarget {
  bool enabled = false;
  Vec3 hipPosition{};
  bool hasHip = false;
  Vec3 chestPosition{};
  bool hasChest = false;
  GumbyTargetSpace space = GumbyTargetSpace::Component;
  Scalar hipWeight = 0.35;
  Scalar chestWeight = 0.25;
};

struct GumbyTargets {
  GumbyAimTarget head;
  GumbyHandTarget leftHand;
  GumbyHandTarget rightHand;
  GumbyLegTarget leftLeg;
  GumbyLegTarget rightLeg;
  GumbyStanceTarget stance;
};

// ---------------------------------------------------------------------------
// Ground-contact targets and mode state
// ---------------------------------------------------------------------------

struct GumbyContactTarget {
  // For Balance* modes `enabled` marks an explicit contact target; when false
  // the solver/state seeds the plant target from the current foot contact.
  // For ToePlant `enabled` selects active explicit toe target(s); when neither
  // side is enabled both toes are active and seeded from the current pose.
  bool enabled = false;
  GumbyTargetSpace space = GumbyTargetSpace::Component;
  Vec3 position{};
  Vec3 facing{0, 0, -1};
  bool hasFacing = false;
  Quat orientation{0, 0, 0, 1};
  bool hasFullOrientation = false;
  Scalar positionWeight = 3.0;
  Scalar facingWeight = 2.5;
  // Diagnostic origin ("explicit", "floor-locator", "foot-joint-fallback",
  // "toe-joint"). Filled by seeding; explicit callers may leave it empty.
  std::string source;
};

struct GumbyContacts {
  GumbyContactMode mode = GumbyContactMode::BalanceBoth;
  GumbyContactTarget left;
  GumbyContactTarget right;
  Scalar groundHeight = 0.0;
  // Support-plane detection band for floor locators, matching
  // Momentum::BalanceSettings::contactHeight.
  Scalar contactHeight = 0.12;
  // Optional local offset on the toe joint for the toe contact point. When
  // hasToeOffset is false the solver uses a rest-grounded offset derived from
  // the model (the toe contact point under the toe joint at the rest plane),
  // so entering ToePlant from rest requires no foot teleport.
  bool hasToeOffset = false;
  Vec3 toeOffset{};
  // Tier-1 support weights are deliberately much stronger than tier-2/3
  // pose targets so conflicting guides cannot drag planted feet off plane.
  Scalar supportPlantWeight = 100.0;
  Scalar supportOrientationWeight = 75.0;
  Scalar comWeight = 6.0;
  Scalar planeWeight = 4.0;
};

struct GumbySolveOptions {
  SolverOptions solver{1, 60, 1e-4, 1e-4, true};
  bool enforceLimits = true;
  Scalar limitWeight = 0.5;
  // Weak parameter prior (toward baseline in GumbyPoseState). Kept small so
  // reachable end-effector targets still meet position tolerance; tests tune.
  Scalar priorWeight = 0.002;
  // Optional quadratic prior target; empty disables the prior for direct
  // GumbyPoseSolver calls and defaults to the baseline pose in GumbyPoseState.
  std::vector<Scalar> priorTargets;
  Scalar positionTolerance = 0.01;  // meters
  Scalar angleTolerance = 0.05;     // radians (aim, orientation, facing)
  // Pole/guide hints are directional tier-3 guides; their acceptance is the
  // requested bend side within this angular tolerance.
  Scalar poleTolerance = 0.50;      // radians (still well inside requested side)
  // Avatar component -> world placement used to convert World targets and
  // the world support plane into component space.
  Transform placement{};
};

// ---------------------------------------------------------------------------
// Diagnostics
// ---------------------------------------------------------------------------

struct GumbyTargetResidual {
  std::string name;
  Scalar residual = 0.0;  // meters (Position/Pole) or radians (Aim/Orientation/Facing)
  Scalar tolerance = 0.0;
  bool reachable = false;
  bool active = true;
};

struct GumbyContactDiagnostic {
  int parentJoint = -1;
  Vec3 position{};
  Vec3 target{};
  Scalar positionError = 0.0;
  Scalar facingError = 0.0;
  bool planted = false;
  std::string source;
};

struct GumbySolveResult {
  bool valid = false;
  bool converged = false;
  int iterations = 0;
  Scalar solverError = 0.0;
  std::vector<GumbyTargetResidual> targets;
  std::vector<GumbyContactDiagnostic> contacts;
  Vec3 centerOfMass{};
  Vec3 projectedCenterOfMass{};
  Vec3 comTarget{};
  Vec3 supportCentroid{};
  Scalar comError = 0.0;
  Scalar supportError = 0.0;
  Scalar maxPlanePenetration = 0.0;
  GumbyContactMode mode = GumbyContactMode::Free;
  int activeContactCount = 0;
  Scalar maxLimitViolation = 0.0;
  std::string message;
};

// ---------------------------------------------------------------------------
// Solver
// ---------------------------------------------------------------------------

/// Stateless Gumby constraint solver over a LabAvatar::RigModel.
class GumbyPoseSolver {
 public:
  explicit GumbyPoseSolver(const RigModel& model);

  /// Builds one Momentum SkeletonSolverFunction from pose targets, active
  /// contact/balance terms, soft limits and optional prior, solves from
  /// inOutParameters (warm start), and commits the candidate parameters only
  /// when the solve completes with finite state. On failure inOutParameters is
  /// left unchanged and result.valid is false.
  GumbySolveResult solve(const GumbyTargets& targets,
                         const GumbyContacts& contacts,
                         const GumbySolveOptions& options,
                         ModelParameters& inOutParameters) const;

  /// Evaluates target/contact/balance diagnostics for `parameters` without
  /// solving or mutating anything. Non-enabled contact targets are seeded from
  /// `parameters` exactly as solve() would start from.
  GumbySolveResult diagnose(const GumbyTargets& targets,
                            const GumbyContacts& contacts,
                            const GumbySolveOptions& options,
                            const ModelParameters& parameters) const;

  /// Returns a copy of `contacts` with active sides resolved to component-space
  /// targets: explicit targets are converted/projected, and missing active
  /// targets are seeded from the current pose (projected onto the support
  /// plane). Inactive sides are left untouched.
  GumbyContacts withSeededContacts(const GumbyContacts& contacts,
                                   const GumbySolveOptions& options,
                                   const ModelParameters& parameters) const;

  /// Component-space supported plane derived from world groundHeight and the
  /// supplied placement.
  Momentum::SupportPlane supportPlane(const GumbySolveOptions& options,
                                      const GumbyContacts& contacts) const;

  [[nodiscard]] const RigModel& model() const { return *model_; }

  /// Resolved Momentum joint index for a VRM humanoid name, or -1.
  [[nodiscard]] int jointForHumanoid(const std::string& humanoidName) const;

 private:
  const RigModel* model_ = nullptr;
  detail::GumbyJoints joints_{};
};

// ---------------------------------------------------------------------------
// Stateful wrapper: dirty/warm-start/reset semantics for a host adapter
// ---------------------------------------------------------------------------

class GumbyPoseState {
 public:
  GumbyPoseState(const RigModel& model, const ModelParameters& initialBalancedParameters);

  /// Replace target values. Identical values do not dirty the state.
  void setTargets(const GumbyTargets& targets);
  [[nodiscard]] const GumbyTargets& targets() const { return targets_; }

  /// Switch contact mode (single source of truth: contacts_.mode). Entering a
  /// mode clears seeded defaults so active contacts are reseeded from the
  /// current pose (explicit contact targets are preserved).
  void setContactMode(GumbyContactMode mode);
  [[nodiscard]] GumbyContactMode contactMode() const { return contacts_.mode; }

  /// Replace contact configuration explicitly. Changing mode or targets clears
  /// seeded defaults and marks the state dirty.
  void setContacts(const GumbyContacts& contacts);
  [[nodiscard]] const GumbyContacts& contacts() const { return contacts_; }

  /// Solves only when dirty. Placement changes are detected from
  /// options.placement and re-dirty the state when they affect enabled World
  /// targets or the component-space support plane. On success parameters()
  /// holds the solved pose and result().valid is true. On failure parameters()
  /// keeps the last valid pose and result() reports valid=false with a
  /// message; retries after input changes.
  bool solveIfDirty(const GumbySolveOptions& options = {});

  /// Restores the initial balanced parameters, default targets (disabled),
  /// default contacts (BalanceBoth) and marks dirty. Placement is preserved.
  void reset();

  [[nodiscard]] const GumbySolveResult& result() const { return result_; }
  [[nodiscard]] const ModelParameters& parameters() const { return parameters_; }
  [[nodiscard]] const ModelParameters& baselineParameters() const { return baseline_; }
  [[nodiscard]] bool dirty() const { return dirty_; }

  /// Effective contacts used for the last/next solve (active sides resolved).
  [[nodiscard]] const GumbyContacts& effectiveContacts() const { return effectiveContacts_; }

  /// Applies the current solved parameters through ReconciledPose's Momentum
  /// state entry point. Never writes skeleton transforms directly.
  void apply(const RigModel& model, ReconciledPose& pose) const;

 private:
  const RigModel* model_ = nullptr;
  GumbyPoseSolver solver_;
  ModelParameters baseline_;
  ModelParameters parameters_;
  GumbyTargets targets_;
  GumbyContacts contacts_;
  GumbyContacts effectiveContacts_;
  GumbySolveResult result_;
  Transform placement_{};
  bool contactsResolved_ = false;
  bool dirty_ = true;
};

}  // namespace LabAvatar
