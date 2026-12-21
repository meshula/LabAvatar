#pragma once

#include <array>
#include <string_view>

namespace LabAvatar {

/// Per-axis local rotation limits in radians, ordered [rx, ry, rz].
struct JointAxisLimits {
  std::array<double, 3> min{};
  std::array<double, 3> max{};
};

struct HumanoidJointLimits {
  bool available = false;
  JointAxisLimits bounds{};
};

/// Returns MHR-derived anatomical rotation limits for a VRM humanoid body control.
///
/// Ranges are seeded from Momentum Human Rig (MHR) `compact_v6_1.model` pose limits
/// and remapped into the VRM 0.x T-pose local axes used by LabAvatar:
///   +X = character's right, +Y = up, +Z = behind the character (model faces -Z),
///   and body bone local rest rotations are identity so local axes match T-pose axes.
/// MHR's spine parameter ranges are distributed over the three VRM torso links
/// (`spine`, `chest`, `upperChest`) so their sums equal the MHR totals. MHR hinge
/// joints (knee, elbow, foot/ankle, toes) and locked axes become explicit zero-width
/// bounds, and the shoulder elevation range is shifted from MHR's A-pose rest
/// skeleton into the VRM T-pose frame.
///
/// `hips` retains a generous global-orientation fallback because MHR's `root`
/// (pelvis/root-motion) joint has no stored pose limits. Unknown or unparameterized
/// humanoid names return `available == false`.
[[nodiscard]] HumanoidJointLimits anatomicalJointLimits(std::string_view humanoidName);

}  // namespace LabAvatar
