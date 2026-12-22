#include <LabAvatar/GumbyPose.h>

#include <LabAvatar/ReconciledPose.h>
#include <LabAvatar/RigModel.h>

#include <MomentumLib/Model/ParameterLimits.h>
#include <MomentumLib/Pose/BalanceSolver.h>
#include <MomentumLib/Pose/Constraints.h>
#include <MomentumLib/Pose/SupportContacts.h>
#include <MomentumLib/Solver/GaussNewtonSolver.h>
#include <MomentumLib/Solver/SkeletonSolverFunction.h>

#include <algorithm>
#include <cmath>
#include <exception>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace LabAvatar {

namespace {

using namespace Momentum;
using detail::GumbyJoints;

constexpr Scalar kEps = 1e-9;
constexpr Vec3 kLocalForward{0, 0, -1};

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------

bool sameScalar(Scalar a, Scalar b) { return a == b; }
bool sameVec(const Vec3& a, const Vec3& b) {
  return a.x == b.x && a.y == b.y && a.z == b.z;
}
bool sameQuat(const Quat& a, const Quat& b) {
  return a.x == b.x && a.y == b.y && a.z == b.z && a.w == b.w;
}
bool sameTransform(const Transform& a, const Transform& b) {
  return sameVec(a.translation, b.translation) && sameQuat(a.rotation, b.rotation) &&
         sameScalar(a.scale, b.scale);
}

bool validJoint(const SkeletonState& state, int joint) {
  return joint >= 0 && static_cast<size_t>(joint) < state.jointStates.size();
}

Vec3 jointPosition(const SkeletonState& state, int joint) {
  return state.jointStates[static_cast<size_t>(joint)].transform.translation;
}

Vec3 jointPoint(const SkeletonState& state, int joint, const Vec3& offset) {
  return state.jointStates[static_cast<size_t>(joint)].transform.transformPoint(offset);
}

Scalar clampScalar(Scalar value, Scalar lo, Scalar hi) {
  return value < lo ? lo : (value > hi ? hi : value);
}

Scalar angleBetweenDirections(const Vec3& a, const Vec3& b) {
  const Scalar an = a.norm();
  const Scalar bn = b.norm();
  if (an < 1e-12 || bn < 1e-12) return kPi;
  return std::acos(clampScalar(a.dot(b) / (an * bn), Scalar(-1), Scalar(1)));
}

Scalar rotationAngle(const Quat& a, const Quat& b) {
  const Quat qa = a.normalized();
  const Quat qb = b.normalized();
  const Scalar d = clampScalar(std::abs(qa.dot(qb)), Scalar(0), Scalar(1));
  return Scalar(2) * std::acos(d);
}

bool allFiniteParameters(const ModelParameters& parameters) {
  for (Scalar value : parameters) {
    if (!std::isfinite(value)) return false;
  }
  return true;
}

SupportPlane componentSupportPlane(const Transform& placement, Scalar groundHeight) {
  const Transform inverse = placement.inverse();
  const Vec3 worldNormal{0, 1, 0};
  const Vec3 worldPoint = worldNormal * groundHeight;
  const Vec3 pointComponent = inverse.transformPoint(worldPoint);
  Vec3 normalComponent = inverse.rotation.rotate(worldNormal);
  const Scalar n = normalComponent.norm();
  if (!(n > kEps) || !std::isfinite(n)) {
    normalComponent = Vec3{0, 1, 0};
  } else {
    normalComponent = normalComponent / n;
  }
  SupportPlane plane;
  plane.normal = normalComponent;
  plane.offset = normalComponent.dot(pointComponent);
  return plane;
}

Vec3 projectDirectionToPlane(const Vec3& direction, const SupportPlane& plane) {
  const Vec3 n = plane.normalizedNormal();
  const Vec3 projected = direction - n * direction.dot(n);
  return projected.norm() > 1e-8 ? projected.normalized() : Vec3::zero();
}

Vec3 fallbackPlaneDirection(const SupportPlane& plane) {
  const Vec3 candidates[] = {Vec3{0, 0, -1}, Vec3{1, 0, 0}, Vec3{0, 0, 1}, Vec3{0, 1, 0}};
  for (const Vec3& candidate : candidates) {
    const Vec3 projected = projectDirectionToPlane(candidate, plane);
    if (projected.norm() > 1e-8) return projected;
  }
  return Vec3{0, 0, -1};
}

Vec3 footFacingDirection(const SkeletonState& state, int footJoint, const SupportPlane& plane) {
  if (!validJoint(state, footJoint)) return fallbackPlaneDirection(plane);
  const Quat& rotation = state.jointStates[static_cast<size_t>(footJoint)].transform.rotation;
  const Vec3 forward = rotation.rotate(kLocalForward);
  const Vec3 projected = projectDirectionToPlane(forward, plane);
  return projected.norm() > 1e-8 ? projected : fallbackPlaneDirection(plane);
}

bool findFloorLocatorOffset(const Character& character,
                            int footJoint,
                            std::string_view preferredName,
                            Vec3& outOffset) {
  const Locator* fallback = nullptr;
  for (const Locator& locator : character.locators) {
    if (locator.parent != footJoint) continue;
    if (!isFloorLocatorName(locator.name)) continue;
    if (locator.name == preferredName) {
      outOffset = locator.offset;
      return true;
    }
    if (fallback == nullptr) fallback = &locator;
  }
  if (fallback != nullptr) {
    outOffset = fallback->offset;
    return true;
  }
  outOffset = Vec3{};
  return false;
}

Vec3 toeContactOffset(const GumbyContacts& contacts,
                       const GumbyJoints& joints,
                       bool isLeft) {
  if (contacts.hasToeOffset) return contacts.toeOffset;
  return isLeft ? joints.leftToeRestOffset : joints.rightToeRestOffset;
}

// ---------------------------------------------------------------------------
// Prepared targets (component space, validated)
// ---------------------------------------------------------------------------

struct PreparedTargets {
  GumbyTargets t;
  bool valid = true;
  std::string error;
};

void convertPoint(const Transform& placement, Vec3& point, GumbyTargetSpace space) {
  if (space == GumbyTargetSpace::World) point = placement.inverse().transformPoint(point);
}

Vec3 convertDirection(const Transform& placement, const Vec3& direction, GumbyTargetSpace space) {
  if (space != GumbyTargetSpace::World) return direction;
  const Quat inv = placement.rotation.normalized().conjugate();
  return inv.rotate(direction);
}

Quat convertRotation(const Transform& placement, const Quat& rotation, GumbyTargetSpace space) {
  if (space != GumbyTargetSpace::World) return rotation;
  const Quat inv = placement.rotation.normalized().conjugate();
  return (inv * rotation).normalized();
}

PreparedTargets prepareTargets(const GumbyTargets& in, const GumbySolveOptions& options) {
  PreparedTargets out;
  out.t = in;
  const Transform& placement = options.placement;
  auto fail = [&](std::string message) {
    out.valid = false;
    out.error = std::move(message);
  };

  if (out.t.head.enabled) {
    convertPoint(placement, out.t.head.point, out.t.head.space);
    out.t.head.space = GumbyTargetSpace::Component;
    if (!out.t.head.point.allFinite() || !std::isfinite(out.t.head.weight) ||
        out.t.head.weight < 0) {
      fail("invalid head aim target");
      return out;
    }
  }

  auto prepareHand = [&](GumbyHandTarget& hand, const char* label) -> bool {
    if (!hand.enabled) return true;
    if (hand.hasHandPosition) convertPoint(placement, hand.handPosition, hand.space);
    if (hand.hasElbowPole) convertPoint(placement, hand.elbowPolePoint, hand.space);
    hand.space = GumbyTargetSpace::Component;
    const bool positionFinite = !hand.hasHandPosition || hand.handPosition.allFinite();
    const bool poleFinite = !hand.hasElbowPole || hand.elbowPolePoint.allFinite();
    if (!positionFinite || !poleFinite ||
        !std::isfinite(hand.handWeight) || hand.handWeight < 0 ||
        !std::isfinite(hand.elbowWeight) || hand.elbowWeight < 0) {
      fail(std::string("invalid ") + label + " hand target");
      return false;
    }
    return true;
  };
  if (!prepareHand(out.t.leftHand, "left") || !prepareHand(out.t.rightHand, "right")) return out;

  auto prepareLeg = [&](GumbyLegTarget& leg, const char* label) -> bool {
    if (!leg.enabled) return true;
    if (leg.hasFootPosition) convertPoint(placement, leg.footPosition, leg.space);
    if (leg.hasKneePole) convertPoint(placement, leg.kneePolePoint, leg.space);
    if (leg.hasFootFacing) {
      leg.footFacing = convertDirection(placement, leg.footFacing, leg.space);
      const Scalar n = leg.footFacing.norm();
      if (!(n > 1e-8) || !leg.footFacing.allFinite()) {
        fail(std::string("invalid ") + label + " foot facing");
        return false;
      }
      leg.footFacing = leg.footFacing / n;
    }
    if (leg.hasFootOrientation) {
      leg.footOrientation = convertRotation(placement, leg.footOrientation, leg.space);
      const Scalar n = leg.footOrientation.norm();
      if (!(n > 1e-8) || !leg.footOrientation.allFinite()) {
        fail(std::string("invalid ") + label + " foot orientation");
        return false;
      }
      leg.footOrientation = leg.footOrientation.normalized();
    }
    leg.space = GumbyTargetSpace::Component;
    const bool finite =
        (!leg.hasFootPosition || leg.footPosition.allFinite()) &&
        (!leg.hasKneePole || leg.kneePolePoint.allFinite()) &&
        std::isfinite(leg.footWeight) && leg.footWeight >= 0 &&
        std::isfinite(leg.footOrientationWeight) && leg.footOrientationWeight >= 0 &&
        std::isfinite(leg.kneePoleWeight) && leg.kneePoleWeight >= 0;
    if (!finite) {
      fail(std::string("invalid ") + label + " leg target");
      return false;
    }
    return true;
  };
  if (!prepareLeg(out.t.leftLeg, "left") || !prepareLeg(out.t.rightLeg, "right")) return out;

  if (out.t.stance.enabled) {
    if (out.t.stance.hasHip) convertPoint(placement, out.t.stance.hipPosition, out.t.stance.space);
    if (out.t.stance.hasChest) {
      convertPoint(placement, out.t.stance.chestPosition, out.t.stance.space);
    }
    out.t.stance.space = GumbyTargetSpace::Component;
    const bool finite =
        (!out.t.stance.hasHip || out.t.stance.hipPosition.allFinite()) &&
        (!out.t.stance.hasChest || out.t.stance.chestPosition.allFinite()) &&
        std::isfinite(out.t.stance.hipWeight) && out.t.stance.hipWeight >= 0 &&
        std::isfinite(out.t.stance.chestWeight) && out.t.stance.chestWeight >= 0;
    if (!finite) {
      fail("invalid stance target");
      return out;
    }
  }
  return out;
}

// ---------------------------------------------------------------------------
// Contact plan (component space)
// ---------------------------------------------------------------------------

struct ResolvedContact {
  bool active = false;
  int contactJoint = -1;
  int footJoint = -1;
  Vec3 contactOffset{};
  Vec3 targetPosition{};
  Vec3 targetFacing{};
  bool hasFacing = false;
  Quat targetOrientation{};
  bool hasFullOrientation = false;
  std::string source;
  Scalar positionWeight = 3.0;
  Scalar facingWeight = 2.5;
};

struct ContactPlan {
  SupportPlane plane{};
  ResolvedContact left;
  ResolvedContact right;
};

void computeActiveSides(const GumbyContacts& contacts, bool& left, bool& right) {
  left = false;
  right = false;
  switch (contacts.mode) {
    case GumbyContactMode::Free:
      break;
    case GumbyContactMode::ToePlant:
      if (!contacts.left.enabled && !contacts.right.enabled) {
        left = true;
        right = true;
      } else {
        left = contacts.left.enabled;
        right = contacts.right.enabled;
      }
      break;
    case GumbyContactMode::BalanceLeft:
      left = true;
      break;
    case GumbyContactMode::BalanceRight:
      right = true;
      break;
    case GumbyContactMode::BalanceBoth:
      left = true;
      right = true;
      break;
  }
}

bool buildContactPlan(const RigModel& model,
                      const GumbyJoints& joints,
                      const GumbyContacts& contacts,
                      const GumbySolveOptions& options,
                      const SkeletonState& state,
                      ContactPlan& out,
                      std::string& error) {
  const Character& character = model.character();
  out = ContactPlan{};
  out.plane = componentSupportPlane(options.placement, contacts.groundHeight);
  if (!out.plane.normal.allFinite() || !std::isfinite(out.plane.offset)) {
    error = "support plane is not finite";
    return false;
  }
  const bool toePlant = contacts.mode == GumbyContactMode::ToePlant;
  bool activeLeft = false;
  bool activeRight = false;
  computeActiveSides(contacts, activeLeft, activeRight);

  auto resolveOne = [&](bool isLeft,
                        bool active,
                        const GumbyContactTarget& target,
                        ResolvedContact& rc) -> bool {
    if (!active) return true;
    const char* sideName = isLeft ? "left" : "right";
    const int footJoint = isLeft ? joints.leftFoot : joints.rightFoot;
    const int toeJoint = isLeft ? joints.leftToes : joints.rightToes;
    if (!validJoint(state, footJoint)) {
      error = std::string("missing ") + sideName + "Foot joint for contact mode";
      return false;
    }
    if (toePlant && !validJoint(state, toeJoint)) {
      error = std::string("missing ") + sideName + "Toes joint for toe-plant mode";
      return false;
    }
    if (!std::isfinite(target.positionWeight) || target.positionWeight < 0 ||
        !std::isfinite(target.facingWeight) || target.facingWeight < 0) {
      error = std::string("invalid ") + sideName + " contact weight";
      return false;
    }

    rc = ResolvedContact{};
    rc.active = true;
    rc.footJoint = footJoint;
    rc.positionWeight = target.positionWeight;
    rc.facingWeight = target.facingWeight;
    const bool explicitTarget = target.enabled;
    const std::string explicitSource =
        !explicitTarget ? std::string() : (target.source.empty() ? "explicit" : target.source);

    if (toePlant) {
      rc.contactJoint = toeJoint;
      rc.contactOffset = toeContactOffset(contacts, joints, isLeft);
      if (!rc.contactOffset.allFinite()) {
        error = "non-finite toe contact offset";
        return false;
      }
      if (explicitTarget) {
        Vec3 position = target.position;
        convertPoint(options.placement, position, target.space);
        if (!position.allFinite()) {
          error = std::string("invalid ") + sideName + " toe contact position";
          return false;
        }
        rc.targetPosition = out.plane.project(position);
        rc.source = explicitSource;
      } else {
        const Vec3 current = jointPoint(state, toeJoint, rc.contactOffset);
        rc.targetPosition = out.plane.project(current);
        rc.source = "toe-joint";
      }
      if (!rc.targetPosition.allFinite()) {
        error = std::string("non-finite ") + sideName + " toe contact target";
        return false;
      }
      if (target.hasFullOrientation) {
        Quat rotation = convertRotation(options.placement, target.orientation, target.space);
        const Scalar n = rotation.norm();
        if (!(n > 1e-8) || !rotation.allFinite()) {
          error = std::string("invalid ") + sideName + " contact orientation";
          return false;
        }
        rc.targetOrientation = rotation.normalized();
        rc.hasFullOrientation = true;
      } else if (target.hasFacing) {
        Vec3 facing = convertDirection(options.placement, target.facing, target.space);
        if (!facing.allFinite()) {
          error = std::string("invalid ") + sideName + " contact facing";
          return false;
        }
        facing = projectDirectionToPlane(facing, out.plane);
        if (facing.norm() < 1e-8) {
          error = std::string("degenerate ") + sideName + " contact facing";
          return false;
        }
        rc.targetFacing = facing;
        rc.hasFacing = true;
      } else {
        rc.targetFacing = footFacingDirection(state, footJoint, out.plane);
        rc.hasFacing = true;
      }
      return true;
    }

    // Balance modes: foot support contacts.
    rc.contactJoint = footJoint;
    Vec3 locatorOffset{};
    const char* preferred = isLeft ? "FloorL" : "FloorR";
    findFloorLocatorOffset(character, footJoint, preferred, locatorOffset);
    rc.contactOffset = locatorOffset;

    if (explicitTarget) {
      Vec3 position = target.position;
      convertPoint(options.placement, position, target.space);
      if (!position.allFinite()) {
        error = std::string("invalid ") + sideName + " contact position";
        return false;
      }
      rc.targetPosition = out.plane.project(position);
      rc.source = explicitSource;
    } else {
      const SupportContactList list =
          computeSupportContacts(character, state, contacts.contactHeight, out.plane);
      const SupportContact* matched = nullptr;
      for (const SupportContact& contact : list.contacts) {
        if (contact.parentJoint == footJoint) {
          matched = &contact;
          break;
        }
      }
      if (matched != nullptr) {
        rc.contactOffset = matched->parentOffset;
        rc.targetPosition = out.plane.project(matched->position);
        rc.source = "floor-locator";
      } else {
        rc.targetPosition = out.plane.project(jointPoint(state, footJoint, rc.contactOffset));
        rc.source = "foot-joint-fallback";
      }
    }
    if (!rc.targetPosition.allFinite()) {
      error = std::string("non-finite ") + sideName + " contact target";
      return false;
    }

    if (target.hasFullOrientation) {
      Quat rotation = convertRotation(options.placement, target.orientation, target.space);
      const Scalar n = rotation.norm();
      if (!(n > 1e-8) || !rotation.allFinite()) {
        error = std::string("invalid ") + sideName + " contact orientation";
        return false;
      }
      rc.targetOrientation = rotation.normalized();
      rc.hasFullOrientation = true;
    } else if (target.hasFacing) {
      Vec3 facing = convertDirection(options.placement, target.facing, target.space);
      if (!facing.allFinite()) {
        error = std::string("invalid ") + sideName + " contact facing";
        return false;
      }
      facing = projectDirectionToPlane(facing, out.plane);
      if (facing.norm() < 1e-8) {
        error = std::string("degenerate ") + sideName + " contact facing";
        return false;
      }
      rc.targetFacing = facing;
      rc.hasFacing = true;
    } else {
      rc.targetOrientation =
          state.jointStates[static_cast<size_t>(footJoint)].transform.rotation.normalized();
      rc.hasFullOrientation = true;
    }
    return true;
  };

  if (!resolveOne(true, activeLeft, contacts.left, out.left)) return false;
  if (!resolveOne(false, activeRight, contacts.right, out.right)) return false;
  return true;
}

Vec3 contactTargetCentroid(const ContactPlan& plan) {
  Vec3 sum{};
  int count = 0;
  if (plan.left.active) {
    sum += plan.left.targetPosition;
    ++count;
  }
  if (plan.right.active) {
    sum += plan.right.targetPosition;
    ++count;
  }
  return count > 0 ? sum / Scalar(count) : Vec3{};
}

CenterOfMassConstraint makeCenterOfMassConstraint(const Character& character,
                                                  const Vec3& target,
                                                  Scalar weight,
                                                  const SupportPlane& plane) {
  CenterOfMassConstraint constraint;
  constraint.target = target;
  constraint.weight = weight;
  constraint.projectToPlane = true;
  constraint.projectionNormal = plane.normal;
  constraint.projectionOffset = plane.offset;
  if (!character.physicalProperties.empty()) {
    const int jointCount = static_cast<int>(character.skeleton.joints.size());
    for (const JointPhysicalProperties& props : character.physicalProperties) {
      if (props.mass <= 0) continue;
      if (props.jointIndex < 0 || props.jointIndex >= jointCount) continue;
      constraint.jointIndices.push_back(props.jointIndex);
      constraint.masses.push_back(props.mass);
      constraint.offsets.push_back(props.centerOfMassOffset);
    }
  }
  if (constraint.jointIndices.empty()) {
    const int jointCount = static_cast<int>(character.skeleton.joints.size());
    constraint.jointIndices.reserve(static_cast<size_t>(jointCount));
    constraint.masses.reserve(static_cast<size_t>(jointCount));
    constraint.offsets.reserve(static_cast<size_t>(jointCount));
    for (int joint = 0; joint < jointCount; ++joint) {
      constraint.jointIndices.push_back(joint);
      constraint.masses.push_back(Scalar(1));
      constraint.offsets.push_back(Vec3{});
    }
  }
  return constraint;
}

// ---------------------------------------------------------------------------
// Pole hints and residuals
// ---------------------------------------------------------------------------

bool derivePoleHint(const Vec3& root,
                    const Vec3& end,
                    const Vec3& polePoint,
                    Scalar upperLen,
                    Scalar lowerLen,
                    Vec3& outHint) {
  const Vec3 axis = end - root;
  const Scalar endDistance = axis.norm();
  if (endDistance < 1e-8 || !(upperLen > 1e-4) || !(lowerLen > 1e-4)) return false;
  const Vec3 axisN = axis / endDistance;
  const Vec3 toPole = polePoint - root;
  const Vec3 perpendicular = toPole - axisN * toPole.dot(axisN);
  const Scalar pn = perpendicular.norm();
  if (pn < 1e-8) return false;
  // Nearest legal knee/elbow chord length, then radius of the bend circle.
  const Scalar minChord = std::abs(upperLen - lowerLen) + 1e-4;
  const Scalar maxChord = upperLen + lowerLen - 1e-4;
  const Scalar chord = clampScalar(endDistance, minChord, maxChord);
  const Scalar along = (upperLen * upperLen - lowerLen * lowerLen + chord * chord) /
                       (Scalar(2) * chord);
  const Scalar radiusSq = upperLen * upperLen - along * along;
  if (!(radiusSq > 1e-8)) return false;
  const Scalar radius = std::sqrt(radiusSq);
  const Vec3 direction = perpendicular / pn;
  outHint = root + axisN * along + direction * radius;
  return outHint.allFinite();
}

Scalar poleSideAngle(const SkeletonState& state,
                     int rootJoint,
                     int midJoint,
                     int endJoint,
                     const Vec3& polePoint) {
  if (!validJoint(state, rootJoint) || !validJoint(state, midJoint) ||
      !validJoint(state, endJoint) || !polePoint.allFinite()) {
    return kPi;
  }
  const Vec3 root = jointPosition(state, rootJoint);
  const Vec3 mid = jointPosition(state, midJoint);
  const Vec3 end = jointPosition(state, endJoint);
  const Vec3 axis = end - root;
  const Scalar axisLength = axis.norm();
  if (axisLength < 1e-8) return kPi;
  const Vec3 axisN = axis / axisLength;
  const Vec3 actual = (mid - root) - axisN * (mid - root).dot(axisN);
  const Vec3 desired = (polePoint - root) - axisN * (polePoint - root).dot(axisN);
  if (desired.norm() < 1e-8) return kPi;
  // Straight/nearly-straight limb: there is no meaningful bend side yet, so
  // do not flag a random direction as an unreachable pole violation.
  const Scalar straightThreshold = std::max(Scalar(0.01), Scalar(0.05) * (mid - root).norm());
  if (actual.norm() < straightThreshold) return 0;
  return angleBetweenDirections(actual, desired);
}

Scalar aimAngle(const SkeletonState& state, int headJoint, const Vec3& targetPoint) {
  if (!validJoint(state, headJoint) || !targetPoint.allFinite()) return kPi;
  const Transform& head = state.jointStates[static_cast<size_t>(headJoint)].transform;
  const Vec3 point = head.translation;
  const Vec3 direction = head.rotation.rotate(kLocalForward);
  const Vec3 toTarget = targetPoint - point;
  if (direction.norm() < 1e-8 || toTarget.norm() < 1e-8) return kPi;
  return angleBetweenDirections(direction, toTarget);
}

// ---------------------------------------------------------------------------
// Diagnostics evaluation
// ---------------------------------------------------------------------------

bool fillDiagnostics(const RigModel& model,
                     const GumbyJoints& joints,
                     const PreparedTargets& prepared,
                     const ContactPlan& plan,
                     const GumbyContacts& effectiveContacts,
                     const GumbySolveOptions& options,
                     const ModelParameters& parameters,
                     GumbySolveResult& result,
                     std::string& error) {
  const Character& character = model.character();
  const SkeletonState state = evaluateMomentumState(model, parameters);
  result.mode = effectiveContacts.mode;

  const Scalar posTol = options.positionTolerance;
  const Scalar angTol = options.angleTolerance;
  result.targets.clear();

  auto pushTarget = [&](std::string name, Scalar residual, Scalar tolerance, bool activeWeight) {
    GumbyTargetResidual row;
    row.name = std::move(name);
    row.residual = std::isfinite(residual) ? residual : kPi;
    row.tolerance = tolerance;
    row.reachable = activeWeight && std::isfinite(residual) && residual <= tolerance;
    row.active = true;
    result.targets.push_back(std::move(row));
  };
  auto requireJoint = [&](int joint, const char* label) -> bool {
    if (!validJoint(state, joint)) {
      error = std::string("missing joint for ") + label;
      return false;
    }
    return true;
  };

  if (prepared.t.head.enabled) {
    if (!requireJoint(joints.head, "head aim")) return false;
    pushTarget("head-aim", aimAngle(state, joints.head, prepared.t.head.point), angTol,
               prepared.t.head.weight > 0);
  }

  auto finishArm = [&](bool isLeft, const GumbyHandTarget& hand) -> bool {
    if (!hand.enabled) return true;
    const char* prefix = isLeft ? "left" : "right";
    const int handJ = isLeft ? joints.leftHand : joints.rightHand;
    if (!requireJoint(handJ, (std::string(prefix) + " hand").c_str())) return false;
    if (hand.hasHandPosition) {
      const Scalar handResidual =
          (jointPoint(state, handJ, Vec3{}) - hand.handPosition).norm();
      pushTarget(std::string(prefix) + "Hand", handResidual, posTol, hand.handWeight > 0);
    }
    if (hand.hasElbowPole) {
      const int elbowJ = isLeft ? joints.leftLowerArm : joints.rightLowerArm;
      const int shoulderJ = isLeft ? joints.leftUpperArm : joints.rightUpperArm;
      if (!requireJoint(elbowJ, "elbow") || !requireJoint(shoulderJ, "shoulder")) return false;
      const Scalar poleAngle =
          poleSideAngle(state, shoulderJ, elbowJ, handJ, hand.elbowPolePoint);
      pushTarget(std::string(prefix) + "ElbowPole", poleAngle, options.poleTolerance,
                 hand.elbowWeight > 0);
    }
    return true;
  };
  if (!finishArm(true, prepared.t.leftHand) || !finishArm(false, prepared.t.rightHand)) {
    return false;
  }

  auto finishLeg = [&](bool isLeft, const GumbyLegTarget& leg) -> bool {
    if (!leg.enabled) return true;
    const char* prefix = isLeft ? "left" : "right";
    const int footJ = isLeft ? joints.leftFoot : joints.rightFoot;
    if (!requireJoint(footJ, (std::string(prefix) + " foot").c_str())) return false;
    if (leg.hasFootPosition) {
      const Scalar residual = (jointPoint(state, footJ, Vec3{}) - leg.footPosition).norm();
      pushTarget(std::string(prefix) + "Foot", residual, posTol, leg.footWeight > 0);
    }
    if (leg.hasFootOrientation) {
      const Quat& rotation =
          state.jointStates[static_cast<size_t>(footJ)].transform.rotation;
      pushTarget(std::string(prefix) + "FootOrientation",
                 rotationAngle(rotation, leg.footOrientation), angTol,
                 leg.footOrientationWeight > 0);
    } else if (leg.hasFootFacing) {
      const Quat& rotation =
          state.jointStates[static_cast<size_t>(footJ)].transform.rotation;
      const Vec3 forward = rotation.rotate(kLocalForward);
      pushTarget(std::string(prefix) + "FootFacing",
                 angleBetweenDirections(forward, leg.footFacing), angTol,
                 leg.footOrientationWeight > 0);
    }
    if (leg.hasKneePole) {
      const int kneeJ = isLeft ? joints.leftLowerLeg : joints.rightLowerLeg;
      const int hipJ = isLeft ? joints.leftUpperLeg : joints.rightUpperLeg;
      if (!requireJoint(kneeJ, "knee") || !requireJoint(hipJ, "hip")) return false;
      pushTarget(std::string(prefix) + "KneePole",
                 poleSideAngle(state, hipJ, kneeJ, footJ, leg.kneePolePoint),
                 options.poleTolerance, leg.kneePoleWeight > 0);
    }
    return true;
  };
  if (!finishLeg(true, prepared.t.leftLeg) || !finishLeg(false, prepared.t.rightLeg)) {
    return false;
  }

  if (prepared.t.stance.enabled) {
    if (prepared.t.stance.hasHip) {
      if (!requireJoint(joints.hips, "hip stance")) return false;
      const Scalar residual =
          (jointPoint(state, joints.hips, Vec3{}) - prepared.t.stance.hipPosition).norm();
      pushTarget("hip", residual, posTol, prepared.t.stance.hipWeight > 0);
    }
    if (prepared.t.stance.hasChest) {
      if (!requireJoint(joints.chest, "chest stance")) return false;
      const Scalar residual =
          (jointPoint(state, joints.chest, Vec3{}) - prepared.t.stance.chestPosition).norm();
      pushTarget("chest", residual, posTol, prepared.t.stance.chestWeight > 0);
    }
  }

  // Contacts.
  result.contacts.clear();
  result.supportError = 0;
  Vec3 contactTargetSum{};
  int activeContactCount = 0;
  auto addContact = [&](const ResolvedContact& rc) -> bool {
    if (!rc.active) return true;
    if (!validJoint(state, rc.contactJoint) || !validJoint(state, rc.footJoint)) {
      error = "contact joint missing while computing diagnostics";
      return false;
    }
    GumbyContactDiagnostic diag;
    diag.parentJoint = rc.contactJoint;
    diag.position = jointPoint(state, rc.contactJoint, rc.contactOffset);
    diag.target = rc.targetPosition;
    diag.positionError = (diag.position - rc.targetPosition).norm();
    if (rc.hasFullOrientation) {
      const Quat& footRotation =
          state.jointStates[static_cast<size_t>(rc.footJoint)].transform.rotation;
      diag.facingError = rotationAngle(footRotation, rc.targetOrientation);
    } else if (rc.hasFacing) {
      const Quat& footRotation =
          state.jointStates[static_cast<size_t>(rc.footJoint)].transform.rotation;
      diag.facingError =
          angleBetweenDirections(footRotation.rotate(kLocalForward), rc.targetFacing);
    } else {
      diag.facingError = 0;
    }
    const Scalar planeDistance = std::abs(plan.plane.signedDistance(diag.position));
    diag.planted = diag.positionError <= posTol && planeDistance <= posTol;
    diag.source = rc.source.empty() ? std::string("explicit") : rc.source;
    result.supportError = std::max(result.supportError, diag.positionError);
    result.contacts.push_back(std::move(diag));
    contactTargetSum += rc.targetPosition;
    ++activeContactCount;
    return true;
  };
  if (!addContact(plan.left) || !addContact(plan.right)) return false;
  result.activeContactCount = activeContactCount;

  // Center of mass and support centroid.
  result.centerOfMass = computeCenterOfMass(character, state);
  result.projectedCenterOfMass = plan.plane.project(result.centerOfMass);
  const bool hasContacts = activeContactCount > 0;
  result.supportCentroid =
      hasContacts ? contactTargetSum / Scalar(activeContactCount) : result.projectedCenterOfMass;
  const bool balanceMode = effectiveContacts.mode == GumbyContactMode::BalanceLeft ||
                           effectiveContacts.mode == GumbyContactMode::BalanceRight ||
                           effectiveContacts.mode == GumbyContactMode::BalanceBoth;
  if (balanceMode || (effectiveContacts.mode == GumbyContactMode::ToePlant && hasContacts)) {
    result.comTarget = hasContacts ? result.supportCentroid : result.projectedCenterOfMass;
    result.comError = (result.projectedCenterOfMass - result.comTarget).norm();
  } else {
    result.comTarget = result.projectedCenterOfMass;
    result.comError = 0;
  }

  // Ground penetration diagnostic for contact modes.
  result.maxPlanePenetration = 0;
  if (effectiveContacts.mode != GumbyContactMode::Free) {
    auto checkPenetration = [&](int joint, const Vec3& offset) {
      if (!validJoint(state, joint)) return;
      const Scalar d = plan.plane.signedDistance(jointPoint(state, joint, offset));
      if (d < 0) result.maxPlanePenetration = std::max(result.maxPlanePenetration, -d);
    };
    Vec3 footOffset{};
    if (validJoint(state, joints.leftFoot)) {
      findFloorLocatorOffset(character, joints.leftFoot, "FloorL", footOffset);
      checkPenetration(joints.leftFoot, footOffset);
    }
    if (validJoint(state, joints.rightFoot)) {
      findFloorLocatorOffset(character, joints.rightFoot, "FloorR", footOffset);
      checkPenetration(joints.rightFoot, footOffset);
    }
    if (validJoint(state, joints.leftToes)) {
      checkPenetration(joints.leftToes, toeContactOffset(effectiveContacts, joints, true));
    }
    if (validJoint(state, joints.rightToes)) {
      checkPenetration(joints.rightToes, toeContactOffset(effectiveContacts, joints, false));
    }
  }

  // Limit residual (soft-limit violation magnitude).
  result.maxLimitViolation = 0;
  if (!character.parameterLimits.empty()) {
    SkeletonSolverFunction limitFunction(character);
    auto limit = std::make_shared<LimitErrorFunction>(character.parameterLimits);
    limit->setWeight(1.0);
    limitFunction.addErrorFunction(limit);
    std::vector<Scalar> limitResiduals;
    limitFunction.evaluate(parameters, limitResiduals, nullptr);
    Scalar maxViolation = 0;
    for (Scalar residual : limitResiduals) {
      if (!std::isfinite(residual)) {
        error = "non-finite limit residual";
        return false;
      }
      maxViolation = std::max(maxViolation, std::abs(residual));
    }
    result.maxLimitViolation = maxViolation;
  }

  // Final finiteness check of all reported numbers.
  bool finite = result.centerOfMass.allFinite() && result.projectedCenterOfMass.allFinite() &&
                result.comTarget.allFinite() && result.supportCentroid.allFinite() &&
                std::isfinite(result.comError) && std::isfinite(result.supportError) &&
                std::isfinite(result.maxLimitViolation) &&
                std::isfinite(result.maxPlanePenetration);
  for (const GumbyTargetResidual& row : result.targets) {
    finite = finite && std::isfinite(row.residual) && std::isfinite(row.tolerance);
  }
  for (const GumbyContactDiagnostic& diag : result.contacts) {
    finite = finite && diag.position.allFinite() && diag.target.allFinite() &&
             std::isfinite(diag.positionError) && std::isfinite(diag.facingError);
  }
  if (!finite) {
    error = "non-finite gumby diagnostics";
    return false;
  }
  error.clear();
  return true;
}

// ---------------------------------------------------------------------------
// State equality helpers
// ---------------------------------------------------------------------------

bool sameContactTarget(const GumbyContactTarget& a, const GumbyContactTarget& b) {
  return a.enabled == b.enabled && a.space == b.space && sameVec(a.position, b.position) &&
         sameVec(a.facing, b.facing) && a.hasFacing == b.hasFacing &&
         sameQuat(a.orientation, b.orientation) &&
         a.hasFullOrientation == b.hasFullOrientation &&
         sameScalar(a.positionWeight, b.positionWeight) &&
         sameScalar(a.facingWeight, b.facingWeight) && a.source == b.source;
}

bool sameContacts(const GumbyContacts& a, const GumbyContacts& b) {
  return a.mode == b.mode && sameContactTarget(a.left, b.left) &&
         sameContactTarget(a.right, b.right) && sameScalar(a.groundHeight, b.groundHeight) &&
         sameScalar(a.contactHeight, b.contactHeight) &&
         a.hasToeOffset == b.hasToeOffset && sameVec(a.toeOffset, b.toeOffset) &&
         sameScalar(a.supportPlantWeight, b.supportPlantWeight) &&
         sameScalar(a.supportOrientationWeight, b.supportOrientationWeight) &&
         sameScalar(a.comWeight, b.comWeight) && sameScalar(a.planeWeight, b.planeWeight);
}

bool sameHandTarget(const GumbyHandTarget& a, const GumbyHandTarget& b) {
  return a.enabled == b.enabled && a.hasHandPosition == b.hasHandPosition &&
         sameVec(a.handPosition, b.handPosition) &&
         sameVec(a.elbowPolePoint, b.elbowPolePoint) && a.hasElbowPole == b.hasElbowPole &&
         a.space == b.space && sameScalar(a.handWeight, b.handWeight) &&
         sameScalar(a.elbowWeight, b.elbowWeight);
}

bool sameLegTarget(const GumbyLegTarget& a, const GumbyLegTarget& b) {
  return a.enabled == b.enabled && sameVec(a.kneePolePoint, b.kneePolePoint) &&
         a.hasKneePole == b.hasKneePole && sameVec(a.footPosition, b.footPosition) &&
         a.hasFootPosition == b.hasFootPosition && sameVec(a.footFacing, b.footFacing) &&
         a.hasFootFacing == b.hasFootFacing && sameQuat(a.footOrientation, b.footOrientation) &&
         a.hasFootOrientation == b.hasFootOrientation && a.space == b.space &&
         sameScalar(a.footWeight, b.footWeight) &&
         sameScalar(a.footOrientationWeight, b.footOrientationWeight) &&
         sameScalar(a.kneePoleWeight, b.kneePoleWeight);
}

bool sameTargets(const GumbyTargets& a, const GumbyTargets& b) {
  const GumbyAimTarget& ah = a.head;
  const GumbyAimTarget& bh = b.head;
  const GumbyStanceTarget& as = a.stance;
  const GumbyStanceTarget& bs = b.stance;
  return ah.enabled == bh.enabled && sameVec(ah.point, bh.point) && ah.space == bh.space &&
         sameScalar(ah.weight, bh.weight) && sameHandTarget(a.leftHand, b.leftHand) &&
         sameHandTarget(a.rightHand, b.rightHand) && sameLegTarget(a.leftLeg, b.leftLeg) &&
         sameLegTarget(a.rightLeg, b.rightLeg) && as.enabled == bs.enabled &&
         sameVec(as.hipPosition, bs.hipPosition) && as.hasHip == bs.hasHip &&
         sameVec(as.chestPosition, bs.chestPosition) && as.hasChest == bs.hasChest &&
         as.space == bs.space && sameScalar(as.hipWeight, bs.hipWeight) &&
         sameScalar(as.chestWeight, bs.chestWeight);
}

bool targetsUseWorldSpace(const GumbyTargets& t) {
  if (t.head.enabled && t.head.space == GumbyTargetSpace::World) return true;
  if (t.leftHand.enabled && t.leftHand.space == GumbyTargetSpace::World) return true;
  if (t.rightHand.enabled && t.rightHand.space == GumbyTargetSpace::World) return true;
  if (t.leftLeg.enabled && t.leftLeg.space == GumbyTargetSpace::World) return true;
  if (t.rightLeg.enabled && t.rightLeg.space == GumbyTargetSpace::World) return true;
  if (t.stance.enabled && t.stance.space == GumbyTargetSpace::World) return true;
  return false;
}

bool samePlane(const SupportPlane& a, const SupportPlane& b) {
  return sameVec(a.normal, b.normal) && sameScalar(a.offset, b.offset);
}

}  // namespace

// ---------------------------------------------------------------------------
// Public string helpers
// ---------------------------------------------------------------------------

const char* toString(GumbyTargetSpace space) {
  switch (space) {
    case GumbyTargetSpace::Component:
      return "component";
    case GumbyTargetSpace::World:
      return "world";
  }
  return "component";
}

const char* toString(GumbyContactMode mode) {
  switch (mode) {
    case GumbyContactMode::Free:
      return "free";
    case GumbyContactMode::ToePlant:
      return "toe-plant";
    case GumbyContactMode::BalanceLeft:
      return "balance-left";
    case GumbyContactMode::BalanceRight:
      return "balance-right";
    case GumbyContactMode::BalanceBoth:
      return "balance-both";
  }
  return "free";
}

// ---------------------------------------------------------------------------
// GumbyPoseSolver
// ---------------------------------------------------------------------------

GumbyPoseSolver::GumbyPoseSolver(const RigModel& model) : model_(&model) {
  const Character& character = model.character();
  std::unordered_map<std::string, int> byHumanoid;
  for (const BoneInfo& info : model.boneInfo()) {
    if (info.momentumJoint < 0 || info.humanoidName.empty()) continue;
    byHumanoid.emplace(info.humanoidName, info.momentumJoint);
  }
  auto get = [&](const char* name) -> int {
    const auto it = byHumanoid.find(name);
    return it == byHumanoid.end() ? -1 : it->second;
  };
  joints_.head = get("head");
  joints_.neck = get("neck");
  joints_.chest = get("chest");
  if (joints_.chest < 0) joints_.chest = get("upperChest");
  if (joints_.chest < 0) joints_.chest = get("spine");
  joints_.upperChest = get("upperChest");
  joints_.hips = get("hips");
  joints_.leftUpperArm = get("leftUpperArm");
  joints_.rightUpperArm = get("rightUpperArm");
  joints_.leftLowerArm = get("leftLowerArm");
  joints_.rightLowerArm = get("rightLowerArm");
  joints_.leftHand = get("leftHand");
  joints_.rightHand = get("rightHand");
  joints_.leftUpperLeg = get("leftUpperLeg");
  joints_.rightUpperLeg = get("rightUpperLeg");
  joints_.leftLowerLeg = get("leftLowerLeg");
  joints_.rightLowerLeg = get("rightLowerLeg");
  joints_.leftFoot = get("leftFoot");
  joints_.rightFoot = get("rightFoot");
  joints_.leftToes = get("leftToes");
  joints_.rightToes = get("rightToes");

  // Rest-grounded toe contact offsets (analogous to RigModel's floor locators).
  try {
    const int jointCount = static_cast<int>(character.skeleton.joints.size());
    JointParameters zero(static_cast<size_t>(jointCount) * kParametersPerJoint, Scalar(0));
    SkeletonState rest;
    rest.set(zero, character.skeleton, false);
    auto restToeOffset = [&](int joint) -> Vec3 {
      if (!validJoint(rest, joint)) return Vec3{};
      const Transform& transform = rest.jointStates[static_cast<size_t>(joint)].transform;
      const Scalar scale = std::abs(transform.scale) > kEps ? transform.scale : Scalar(1);
      const Vec3 worldDown{0, -transform.translation.y, 0};
      return transform.rotation.conjugate().rotate(worldDown) / scale;
    };
    joints_.leftToeRestOffset = restToeOffset(joints_.leftToes);
    joints_.rightToeRestOffset = restToeOffset(joints_.rightToes);
  } catch (const std::exception&) {
    joints_.leftToeRestOffset = Vec3{};
    joints_.rightToeRestOffset = Vec3{};
  }

  // Rest-pose pole hint radii from bone lengths.
  try {
    const ModelParameters& initial = model.initialParameters();
    if (static_cast<int>(initial.size()) == character.parameterTransform.numModelParameters() &&
        allFiniteParameters(initial)) {
      const SkeletonState rest = evaluateMomentumState(model, initial);
      auto segmentLength = [&](int root, int end, double fallback) -> double {
        if (!validJoint(rest, root) || !validJoint(rest, end)) return fallback;
        const Scalar length =
            (jointPosition(rest, end) - jointPosition(rest, root)).norm();
        return length > 1e-4 ? static_cast<double>(length) : fallback;
      };
      auto assignLengths = [&](int root,
                               int mid,
                               int end,
                               double& upperOut,
                               double& lowerOut) {
        const double upper = segmentLength(root, mid, upperOut);
        const double lower = segmentLength(mid, end, lowerOut);
        upperOut = upper;
        lowerOut = lower;
      };
      assignLengths(joints_.leftUpperArm, joints_.leftLowerArm, joints_.leftHand,
                    joints_.leftArmUpperLen, joints_.leftArmLowerLen);
      assignLengths(joints_.rightUpperArm, joints_.rightLowerArm, joints_.rightHand,
                    joints_.rightArmUpperLen, joints_.rightArmLowerLen);
      assignLengths(joints_.leftUpperLeg, joints_.leftLowerLeg, joints_.leftFoot,
                    joints_.leftLegUpperLen, joints_.leftLegLowerLen);
      assignLengths(joints_.rightUpperLeg, joints_.rightLowerLeg, joints_.rightFoot,
                    joints_.rightLegUpperLen, joints_.rightLegLowerLen);
    }
  } catch (const std::exception&) {
    // Keep default radii; targets requiring missing joints report errors later.
  }
}

int GumbyPoseSolver::jointForHumanoid(const std::string& humanoidName) const {
  if (model_ == nullptr) return -1;
  for (const BoneInfo& info : model_->boneInfo()) {
    if (info.momentumJoint >= 0 && info.humanoidName == humanoidName) {
      return info.momentumJoint;
    }
  }
  return -1;
}

Momentum::SupportPlane GumbyPoseSolver::supportPlane(const GumbySolveOptions& options,
                                                     const GumbyContacts& contacts) const {
  return componentSupportPlane(options.placement, contacts.groundHeight);
}

GumbyContacts GumbyPoseSolver::withSeededContacts(const GumbyContacts& contacts,
                                                  const GumbySolveOptions& options,
                                                  const ModelParameters& parameters) const {
  GumbyContacts out = contacts;
  if (model_ == nullptr) return out;
  const Character& character = model_->character();
  if (static_cast<int>(parameters.size()) != character.parameterTransform.numModelParameters() ||
      !allFiniteParameters(parameters)) {
    return out;
  }
  try {
    const SkeletonState state = evaluateMomentumState(*model_, parameters);
    ContactPlan plan;
    std::string error;
    if (!buildContactPlan(*model_, joints_, contacts, options, state, plan, error)) {
      return out;  // Leave unchanged; solve()/diagnose() will surface the error.
    }
    out.left.enabled = plan.left.active;
    out.right.enabled = plan.right.active;
    auto apply = [](const ResolvedContact& rc, GumbyContactTarget& target) {
      if (!rc.active) return;
      target.enabled = true;
      target.space = GumbyTargetSpace::Component;
      target.position = rc.targetPosition;
      target.hasFacing = rc.hasFacing;
      target.facing = rc.targetFacing;
      target.hasFullOrientation = rc.hasFullOrientation;
      target.orientation = rc.targetOrientation;
      target.source = rc.source;
    };
    apply(plan.left, out.left);
    apply(plan.right, out.right);
  } catch (const std::exception&) {
    return out;
  }
  return out;
}

GumbySolveResult GumbyPoseSolver::solve(const GumbyTargets& targets,
                                        const GumbyContacts& contacts,
                                        const GumbySolveOptions& options,
                                        ModelParameters& inOutParameters) const {
  GumbySolveResult result;
  result.mode = contacts.mode;
  try {
    if (model_ == nullptr) {
      result.message = "gumby solver has no model";
      return result;
    }
    const RigModel& model = *model_;
    const Character& character = model.character();
    const int paramCount = character.parameterTransform.numModelParameters();
    if (static_cast<int>(inOutParameters.size()) != paramCount) {
      result.message = "model parameter size does not match character model parameter count";
      return result;
    }
    if (!allFiniteParameters(inOutParameters)) {
      result.message = "input model parameters are not finite";
      return result;
    }

    const PreparedTargets prepared = prepareTargets(targets, options);
    if (!prepared.valid) {
      result.message = prepared.error;
      return result;
    }

    const GumbyContacts effectiveContacts = withSeededContacts(contacts, options, inOutParameters);
    result.mode = effectiveContacts.mode;

    const SkeletonState state0 = evaluateMomentumState(model, inOutParameters);
    ContactPlan plan;
    std::string error;
    if (!buildContactPlan(model, joints_, effectiveContacts, options, state0, plan, error)) {
      result.message = error;
      return result;
    }
    if (effectiveContacts.mode != GumbyContactMode::Free && !plan.left.active &&
        !plan.right.active) {
      result.message = "contact mode has no active contacts";
      return result;
    }

    SkeletonSolverFunction function(character);
    auto positionFn = std::make_shared<PositionErrorFunction>();
    auto orientationFn = std::make_shared<OrientationErrorFunction>();
    auto aimFn = std::make_shared<AimErrorFunction>();
    auto fixedAxisFn = std::make_shared<FixedAxisErrorFunction>();
    auto comFn = std::make_shared<CenterOfMassErrorFunction>();
    auto planeFn = std::make_shared<PlaneErrorFunction>(plan.plane.normal, plan.plane.offset);
    positionFn->setWeight(1.0);
    orientationFn->setWeight(1.0);
    aimFn->setWeight(1.0);
    fixedAxisFn->setWeight(1.0);
    comFn->setWeight(1.0);
    planeFn->setWeight(1.0);
    int positionCount = 0;
    int orientationCount = 0;
    int aimCount = 0;
    int fixedAxisCount = 0;
    int comCount = 0;
    int planeCount = 0;

    auto requireJoint = [&](int joint, const std::string& label) -> bool {
      if (!validJoint(state0, joint)) {
        error = "missing joint for " + label;
        return false;
      }
      return true;
    };
    auto addPosition = [&](int joint,
                           const Vec3& offset,
                           const Vec3& target,
                           Scalar weight,
                           const std::string& name) -> bool {
      if (!(weight > 0)) return true;
      if (!requireJoint(joint, name)) return false;
      if (!offset.allFinite() || !target.allFinite() || !std::isfinite(weight)) {
        error = "invalid position constraint for " + name;
        return false;
      }
      positionFn->addConstraint(joint, offset, target, weight, name);
      ++positionCount;
      return true;
    };
    auto addOrientation = [&](int joint,
                              const Quat& target,
                              Scalar weight,
                              const std::string& name) -> bool {
      if (!(weight > 0)) return true;
      if (!requireJoint(joint, name)) return false;
      if (!target.allFinite() || !std::isfinite(weight)) {
        error = "invalid orientation constraint for " + name;
        return false;
      }
      orientationFn->addConstraint(joint, Quat::identity(), target, weight, name);
      ++orientationCount;
      return true;
    };
    auto addFixedAxis = [&](int joint,
                            const Vec3& localAxis,
                            const Vec3& targetAxis,
                            Scalar weight,
                            const std::string& name) -> bool {
      if (!(weight > 0)) return true;
      if (!requireJoint(joint, name)) return false;
      if (!localAxis.allFinite() || !targetAxis.allFinite() || !std::isfinite(weight)) {
        error = "invalid fixed-axis constraint for " + name;
        return false;
      }
      fixedAxisFn->addConstraint(joint, localAxis, targetAxis, weight, name);
      ++fixedAxisCount;
      return true;
    };
    auto addAim = [&](int joint,
                      const Vec3& target,
                      Scalar weight,
                      const std::string& name) -> bool {
      if (!(weight > 0)) return true;
      if (!requireJoint(joint, name)) return false;
      if (!target.allFinite() || !std::isfinite(weight)) {
        error = "invalid aim constraint for " + name;
        return false;
      }
      aimFn->addConstraint(joint, Vec3{}, kLocalForward, target, weight, name);
      ++aimCount;
      return true;
    };

    // Head aim.
    if (prepared.t.head.enabled) {
      if (prepared.t.head.weight > 0) {
        if (!addAim(joints_.head, prepared.t.head.point, prepared.t.head.weight, "head-aim")) {
          result.message = error;
          return result;
        }
      }
    }

    // Arms: hand position + elbow pole hint.
    auto addArm = [&](bool isLeft, const GumbyHandTarget& hand) -> bool {
      if (!hand.enabled) return true;
      const std::string prefix = isLeft ? "left" : "right";
      const int handJ = isLeft ? joints_.leftHand : joints_.rightHand;
      const int elbowJ = isLeft ? joints_.leftLowerArm : joints_.rightLowerArm;
      const int shoulderJ = isLeft ? joints_.leftUpperArm : joints_.rightUpperArm;
      if (!requireJoint(handJ, prefix + " hand")) return false;
      if (hand.hasHandPosition) {
        if (!addPosition(handJ, Vec3{}, hand.handPosition, hand.handWeight, prefix + "Hand")) {
          return false;
        }
      }
      if (hand.hasElbowPole && hand.elbowWeight > 0) {
        if (!requireJoint(elbowJ, prefix + " elbow") ||
            !requireJoint(shoulderJ, prefix + " shoulder")) {
          return false;
        }
        const Vec3 root = jointPosition(state0, shoulderJ);
        const Vec3 end = hand.hasHandPosition && hand.handWeight > 0
                             ? hand.handPosition
                             : jointPosition(state0, handJ);
        const Scalar upperLen =
            isLeft ? joints_.leftArmUpperLen : joints_.rightArmUpperLen;
        const Scalar lowerLen =
            isLeft ? joints_.leftArmLowerLen : joints_.rightArmLowerLen;
        Vec3 hint;
        if (derivePoleHint(root, end, hand.elbowPolePoint, upperLen, lowerLen, hint)) {
          if (!addPosition(elbowJ, Vec3{}, hint, hand.elbowWeight, prefix + "ElbowPole")) {
            return false;
          }
        }
      }
      return true;
    };
    if (!addArm(true, prepared.t.leftHand) || !addArm(false, prepared.t.rightHand)) {
      result.message = error;
      return result;
    }

    // Legs: foot position + orientation/facing + knee pole hint.
    auto addLeg = [&](bool isLeft, const GumbyLegTarget& leg) -> bool {
      if (!leg.enabled) return true;
      const std::string prefix = isLeft ? "left" : "right";
      const int footJ = isLeft ? joints_.leftFoot : joints_.rightFoot;
      const int kneeJ = isLeft ? joints_.leftLowerLeg : joints_.rightLowerLeg;
      const int hipJ = isLeft ? joints_.leftUpperLeg : joints_.rightUpperLeg;
      if (!requireJoint(footJ, prefix + " foot")) return false;
      if (leg.hasFootPosition) {
        if (!addPosition(footJ, Vec3{}, leg.footPosition, leg.footWeight, prefix + "Foot")) {
          return false;
        }
      }
      if (leg.hasFootOrientation) {
        if (!addOrientation(footJ, leg.footOrientation, leg.footOrientationWeight,
                            prefix + "FootOrientation")) {
          return false;
        }
      } else if (leg.hasFootFacing) {
        if (!addFixedAxis(footJ, kLocalForward, leg.footFacing, leg.footOrientationWeight,
                          prefix + "FootFacing")) {
          return false;
        }
      }
      if (leg.hasKneePole && leg.kneePoleWeight > 0) {
        if (!requireJoint(kneeJ, prefix + " knee") || !requireJoint(hipJ, prefix + " hip")) {
          return false;
        }
        const Vec3 root = jointPosition(state0, hipJ);
        const Vec3 end =
            leg.hasFootPosition ? leg.footPosition : jointPosition(state0, footJ);
        const Scalar upperLen =
            isLeft ? joints_.leftLegUpperLen : joints_.rightLegUpperLen;
        const Scalar lowerLen =
            isLeft ? joints_.leftLegLowerLen : joints_.rightLegLowerLen;
        Vec3 hint;
        if (derivePoleHint(root, end, leg.kneePolePoint, upperLen, lowerLen, hint)) {
          if (!addPosition(kneeJ, Vec3{}, hint, leg.kneePoleWeight, prefix + "KneePole")) {
            return false;
          }
        }
      }
      return true;
    };
    if (!addLeg(true, prepared.t.leftLeg) || !addLeg(false, prepared.t.rightLeg)) {
      result.message = error;
      return result;
    }

    // Hip / chest stance nuance.
    if (prepared.t.stance.enabled) {
      if (prepared.t.stance.hasHip) {
        if (!addPosition(joints_.hips, Vec3{}, prepared.t.stance.hipPosition,
                         prepared.t.stance.hipWeight, "hip")) {
          result.message = error;
          return result;
        }
      }
      if (prepared.t.stance.hasChest) {
        if (!addPosition(joints_.chest, Vec3{}, prepared.t.stance.chestPosition,
                         prepared.t.stance.chestWeight, "chest")) {
          result.message = error;
          return result;
        }
      }
    }

    // Ground contacts.
    const bool balanceMode = effectiveContacts.mode == GumbyContactMode::BalanceLeft ||
                             effectiveContacts.mode == GumbyContactMode::BalanceRight ||
                             effectiveContacts.mode == GumbyContactMode::BalanceBoth;
    auto addContactSide = [&](bool isLeft, const ResolvedContact& rc) -> bool {
      if (!rc.active) return true;
      const std::string prefix = isLeft ? "left" : "right";
      const Scalar plantWeight =
          effectiveContacts.mode == GumbyContactMode::ToePlant
              ? rc.positionWeight
              : effectiveContacts.supportPlantWeight * (rc.positionWeight / Scalar(3.0));
      if (!addPosition(rc.contactJoint, rc.contactOffset, rc.targetPosition, plantWeight,
                       prefix + "Contact")) {
        return false;
      }
      const Scalar facingWeight =
          effectiveContacts.mode == GumbyContactMode::ToePlant
              ? rc.facingWeight
              : effectiveContacts.supportOrientationWeight * (rc.facingWeight / Scalar(2.5));
      if (facingWeight > 0) {
        if (rc.hasFullOrientation) {
          if (!addOrientation(rc.footJoint, rc.targetOrientation, facingWeight,
                              prefix + "ContactOrientation")) {
            return false;
          }
        } else if (rc.hasFacing) {
          if (!addFixedAxis(rc.footJoint, kLocalForward, rc.targetFacing, facingWeight,
                            prefix + "ContactFacing")) {
            return false;
          }
        }
      }
      return true;
    };
    if (!addContactSide(true, plan.left) || !addContactSide(false, plan.right)) {
      result.message = error;
      return result;
    }

    // Support-plane clearance penalizes sole/toe points below the plane.
    if (effectiveContacts.mode != GumbyContactMode::Free &&
        effectiveContacts.planeWeight > 0) {
      auto addPlanePoint = [&](int joint, const Vec3& offset, const std::string& name) -> bool {
        if (!validJoint(state0, joint)) return true;
        if (!offset.allFinite()) {
          error = "invalid plane point offset";
          return false;
        }
        planeFn->addConstraint(joint, offset, effectiveContacts.planeWeight, name);
        ++planeCount;
        return true;
      };
      Vec3 footOffset{};
      if (validJoint(state0, joints_.leftFoot)) {
        findFloorLocatorOffset(character, joints_.leftFoot, "FloorL", footOffset);
        if (!addPlanePoint(joints_.leftFoot, footOffset, "leftSole")) {
          result.message = error;
          return result;
        }
      }
      if (validJoint(state0, joints_.rightFoot)) {
        findFloorLocatorOffset(character, joints_.rightFoot, "FloorR", footOffset);
        if (!addPlanePoint(joints_.rightFoot, footOffset, "rightSole")) {
          result.message = error;
          return result;
        }
      }
      if (!addPlanePoint(joints_.leftToes,
                         toeContactOffset(effectiveContacts, joints_, true),
                         "leftToePoint") ||
          !addPlanePoint(joints_.rightToes,
                         toeContactOffset(effectiveContacts, joints_, false),
                         "rightToePoint")) {
        result.message = error;
        return result;
      }
    }

    // CoM over the active support centroid for static balance modes.
    if (balanceMode && effectiveContacts.comWeight > 0) {
      const Vec3 centroid = contactTargetCentroid(plan);
      comFn->addConstraint(makeCenterOfMassConstraint(character, centroid,
                                                      effectiveContacts.comWeight, plan.plane));
      ++comCount;
    }

    // Soft parameter limits (JointLimits-derived).
    if (options.enforceLimits && !character.parameterLimits.empty() &&
        options.limitWeight > 0) {
      auto limitFn = std::make_shared<LimitErrorFunction>(character.parameterLimits);
      limitFn->setWeight(options.limitWeight);
      function.addErrorFunction(limitFn);
    }

    // Optional parameter prior.
    if (options.priorWeight > 0 && !options.priorTargets.empty()) {
      if (static_cast<int>(options.priorTargets.size()) != paramCount) {
        result.message = "prior target size does not match model parameter count";
        return result;
      }
      if (!allFiniteParameters(options.priorTargets) || !std::isfinite(options.priorWeight)) {
        result.message = "invalid parameter prior";
        return result;
      }
      auto prior = std::make_shared<ParameterPriorErrorFunction>();
      prior->setWeight(1.0);
      prior->setTargets(options.priorTargets, options.priorWeight);
      function.addErrorFunction(prior);
    }

    if (positionCount > 0) function.addErrorFunction(positionFn);
    if (orientationCount > 0) function.addErrorFunction(orientationFn);
    if (aimCount > 0) function.addErrorFunction(aimFn);
    if (fixedAxisCount > 0) function.addErrorFunction(fixedAxisFn);
    if (comCount > 0) function.addErrorFunction(comFn);
    if (planeCount > 0) function.addErrorFunction(planeFn);

    ModelParameters candidate = inOutParameters;
    GaussNewtonSolver solver(options.solver);
    const SolverResult solverResult = solver.solve(candidate, function);
    result.converged = solverResult.converged;
    result.iterations = solverResult.iterations;
    result.solverError = solverResult.error;
    if (!std::isfinite(solverResult.error) || !allFiniteParameters(candidate)) {
      result.valid = false;
      result.message = "solver produced non-finite result";
      return result;
    }

    std::string diagError;
    if (!fillDiagnostics(model, joints_, prepared, plan, effectiveContacts, options, candidate,
                         result, diagError)) {
      result.valid = false;
      result.message = diagError.empty() ? "failed to evaluate diagnostics" : diagError;
      return result;
    }
    result.valid = true;
    if (!solverResult.converged && result.message.empty()) {
      result.message = "bounded best effort (max iterations reached)";
    }
    inOutParameters = std::move(candidate);
    return result;
  } catch (const std::exception& ex) {
    result.valid = false;
    result.message = std::string("gumby solve failed: ") + ex.what();
    return result;
  } catch (...) {
    result.valid = false;
    result.message = "gumby solve failed: unknown error";
    return result;
  }
}

GumbySolveResult GumbyPoseSolver::diagnose(const GumbyTargets& targets,
                                           const GumbyContacts& contacts,
                                           const GumbySolveOptions& options,
                                           const ModelParameters& parameters) const {
  GumbySolveResult result;
  result.mode = contacts.mode;
  try {
    if (model_ == nullptr) {
      result.message = "gumby solver has no model";
      return result;
    }
    const RigModel& model = *model_;
    const Character& character = model.character();
    const int paramCount = character.parameterTransform.numModelParameters();
    if (static_cast<int>(parameters.size()) != paramCount) {
      result.message = "model parameter size does not match character model parameter count";
      return result;
    }
    if (!allFiniteParameters(parameters)) {
      result.message = "input model parameters are not finite";
      return result;
    }
    const PreparedTargets prepared = prepareTargets(targets, options);
    if (!prepared.valid) {
      result.message = prepared.error;
      return result;
    }
    const GumbyContacts effectiveContacts = withSeededContacts(contacts, options, parameters);
    result.mode = effectiveContacts.mode;
    const SkeletonState state = evaluateMomentumState(model, parameters);
    ContactPlan plan;
    std::string error;
    if (!buildContactPlan(model, joints_, effectiveContacts, options, state, plan, error)) {
      result.message = error;
      return result;
    }
    if (!fillDiagnostics(model, joints_, prepared, plan, effectiveContacts, options, parameters,
                         result, error)) {
      result.valid = false;
      result.message = error;
      return result;
    }
    result.valid = true;
    result.converged = false;
    result.iterations = 0;
    result.solverError = 0;
    result.message.clear();
    return result;
  } catch (const std::exception& ex) {
    result.valid = false;
    result.message = std::string("gumby diagnose failed: ") + ex.what();
    return result;
  } catch (...) {
    result.valid = false;
    result.message = "gumby diagnose failed: unknown error";
    return result;
  }
}

// ---------------------------------------------------------------------------
// GumbyPoseState
// ---------------------------------------------------------------------------

GumbyPoseState::GumbyPoseState(const RigModel& model,
                               const ModelParameters& initialBalancedParameters)
    : model_(&model),
      solver_(model),
      baseline_(initialBalancedParameters),
      parameters_(initialBalancedParameters) {
  result_.mode = contacts_.mode;
}

void GumbyPoseState::setTargets(const GumbyTargets& targets) {
  if (sameTargets(targets_, targets)) return;
  targets_ = targets;
  dirty_ = true;
}

void GumbyPoseState::setContactMode(GumbyContactMode mode) {
  if (contacts_.mode == mode) return;
  contacts_.mode = mode;
  contactsResolved_ = false;
  dirty_ = true;
}

void GumbyPoseState::setContacts(const GumbyContacts& contacts) {
  if (sameContacts(contacts_, contacts)) return;
  contacts_ = contacts;
  contactsResolved_ = false;
  dirty_ = true;
}

bool GumbyPoseState::solveIfDirty(const GumbySolveOptions& options) {
  if (model_ == nullptr) {
    result_.valid = false;
    result_.message = "gumby state has no model";
    return false;
  }
  // Detect placement changes that affect the solve without over-triggering on
  // horizontal path translation/yaw.
  if (!sameTransform(placement_, options.placement)) {
    const Transform previousPlacement = placement_;
    placement_ = options.placement;
    bool affects = targetsUseWorldSpace(targets_) ||
                   (contacts_.left.enabled && contacts_.left.space == GumbyTargetSpace::World) ||
                   (contacts_.right.enabled && contacts_.right.space == GumbyTargetSpace::World);
    if (!affects && contacts_.mode != GumbyContactMode::Free) {
      const SupportPlane oldPlane =
          componentSupportPlane(previousPlacement, contacts_.groundHeight);
      const SupportPlane newPlane =
          componentSupportPlane(options.placement, contacts_.groundHeight);
      if (!samePlane(oldPlane, newPlane)) affects = true;
    }
    if (affects) {
      contactsResolved_ = false;
      dirty_ = true;
    }
  }
  if (!dirty_) return result_.valid;

  GumbySolveOptions effectiveOptions = options;
  if (effectiveOptions.priorWeight > 0 && effectiveOptions.priorTargets.empty()) {
    effectiveOptions.priorTargets = baseline_;
  }
  if (!contactsResolved_) {
    effectiveContacts_ = solver_.withSeededContacts(contacts_, effectiveOptions, parameters_);
    contactsResolved_ = true;
  }
  GumbySolveResult next =
      solver_.solve(targets_, effectiveContacts_, effectiveOptions, parameters_);
  result_ = std::move(next);
  dirty_ = false;
  return result_.valid;
}

void GumbyPoseState::reset() {
  parameters_ = baseline_;
  targets_ = GumbyTargets{};
  contacts_ = GumbyContacts{};
  effectiveContacts_ = GumbyContacts{};
  contactsResolved_ = false;
  result_ = GumbySolveResult{};
  result_.mode = contacts_.mode;
  dirty_ = true;
}

void GumbyPoseState::apply(const RigModel& model, ReconciledPose& pose) const {
  pose.applyMomentumState(model, evaluateMomentumState(model, parameters_));
}

}  // namespace LabAvatar
