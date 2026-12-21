#pragma once

// Minimal VRM spring/secondary-animation metadata reader (LabAvatar core;
// stdlib-only, no GL/LabGL dependency). Supports VRM 0.x
// extensions.VRM.secondaryAnimation (boneGroups/colliderGroups) and basic
// VRMC_springBone (VRM 1.0) springs/joints. The GLB JSON chunk is parsed with a
// small stdlib-only JSON reader.

#include <LabAvatar/RigModel.h>

#include <array>
#include <map>
#include <string>
#include <vector>

namespace LabAvatar {

struct VrmSpringBoneGroup {
  std::string name;  // VRM 0.x `comment` or VRM 1.0 spring `name`
  double stiffness = 0.5;
  double gravityPower = 0.0;
  std::array<double, 3> gravityDir{0.0, -1.0, 0.0};
  double dragForce = 0.05;
  double hitRadius = 0.02;
  std::vector<int> bones;          // VRM/glTF node indices (same as source bone indices)
  std::vector<int> colliderGroups; // VRM 0.x collider group indices
};

struct VrmSpringData {
  bool available = false;
  std::string format;  // "VRM0.secondaryAnimation" or "VRMC_springBone"
  int colliderGroupCount = 0;
  int colliderCount = 0;
  std::vector<VrmSpringBoneGroup> groups;

  bool load(const std::string& path, std::string& error);
};

/// Mapping from VRM spring group values to Kawaii accessory group settings.
/// Kawaii PhysicsNode applies one PhysicsSettings per accessory group, so VRM
/// bone-group values are aggregated per LabAvatar accessory group.
struct SpringGroupProfile {
  AccessoryGroup group = AccessoryGroup::None;
  int vrmGroupCount = 0;
  int chainCount = 0;
  double vrmStiffness = 0.0;
  double vrmDragForce = 0.0;
  double vrmGravityPower = 0.0;
  double vrmHitRadius = 0.0;
  double kawaiiStiffness = 0.0;
  double kawaiiDamping = 0.0;
  double kawaiiRadius = 0.0;
};

/// Aggregates VRM spring group settings into per-accessory-group profiles.
/// Returns false with error when available spring data cannot be matched.
bool deriveSpringProfiles(const VrmSpringData& springs,
                          const LabAvatar::RigModel& model,
                          std::map<AccessoryGroup, SpringGroupProfile>& out,
                          std::string& error);

}  // namespace LabAvatar
