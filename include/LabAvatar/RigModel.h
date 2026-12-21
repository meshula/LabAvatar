#pragma once

#include <MomentumLib/Model/Character.h>
#include <MomentumLib/Model/ParameterTransform.h>
#include <MomentumLib/Model/SkeletonState.h>

#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

namespace LabAvatar {

struct SourceBone {
  std::string name;
  int parent = -1;  ///< source index; must be < this bone index when >= 0
  Momentum::Vec3 translation{};
  Momentum::Quat rotation{};
  Momentum::Scalar scale = 1;
  std::string humanoidName;  ///< VRM humanoid semantic name (optional)
  bool isSkinJoint = false;
  bool hasMesh = false;
};

struct RigSource {
  std::string name;
  std::vector<SourceBone> bones;
};

enum class BoneCategory {
  Anatomical,        ///< canonical VRM mapping -> Momentum anatomical rig
  RigidExtra,        ///< non-canonical anatomical/helper node rigidly attached to Momentum rig
  Structural,        ///< scene/transform/mesh-group node, rigid
  AccessoryRoot,     ///< top of a Kawaii accessory chain, driven by Momentum driver bone
  AccessorySimulated ///< accessory descendant simulated by Kawaii
};

enum class AccessoryGroup { None, Hair, Skirt, Sleeve, Bust, Other };

[[nodiscard]] const char* toString(BoneCategory category);
[[nodiscard]] const char* toString(AccessoryGroup group);

struct AccessoryChain {
  int id = -1;
  std::string name;
  AccessoryGroup group = AccessoryGroup::Other;
  int rootBone = -1;         ///< source/VRM node index
  int driverBone = -1;       ///< Momentum anatomical/rigid source node index
  std::vector<int> nodes;    ///< accessory nodes, root first, source order
  Momentum::Transform rootRestRelative;  ///< restComponent[driver]^-1 * restComponent[root]
};

struct BoneInfo {
  int bone = -1;  ///< source/VRM node index
  std::string name;
  std::string humanoidName;
  std::string canonicalJoint;
  BoneCategory category = BoneCategory::Structural;
  int parent = -1;
  int momentumJoint = -1;  ///< -1 for accessory nodes
  bool hasMomentumParams = false;
  int chainId = -1;
  int chainSegment = -1;
  int driverBone = -1;
  AccessoryGroup accessoryGroup = AccessoryGroup::None;
};

struct RigCounts {
  int totalBones = 0;
  int anatomical = 0;
  int anatomicalParameterized = 0;
  int rigidExtra = 0;
  int structural = 0;
  int accessoryRoots = 0;
  int accessorySimulated = 0;
  int accessoryTotal = 0;
  int chainCount = 0;
  int momentumJoints = 0;
  int momentumParameters = 0;
};

class RigModel {
 public:
  bool build(const RigSource& source, std::string& error);

  [[nodiscard]] const Momentum::Character& character() const { return character_; }
  [[nodiscard]] const Momentum::ModelParameters& initialParameters() const {
    return initialParameters_;
  }
  [[nodiscard]] const std::vector<BoneInfo>& boneInfo() const { return boneInfo_; }
  [[nodiscard]] const std::vector<AccessoryChain>& chains() const { return chains_; }
  [[nodiscard]] const std::vector<int>& momentumJointToBone() const {
    return momentumJointToBone_;
  }
  [[nodiscard]] const std::vector<Momentum::Transform>& restLocal() const { return restLocal_; }
  [[nodiscard]] const std::vector<Momentum::Transform>& restComponent() const {
    return restComponent_;
  }
  [[nodiscard]] int boneCount() const { return static_cast<int>(boneInfo_.size()); }
  [[nodiscard]] int momentumJointCount() const {
    return static_cast<int>(momentumJointToBone_.size());
  }
  [[nodiscard]] int boneIndexForName(std::string_view name) const;
  [[nodiscard]] int chainForBone(int bone) const;
  [[nodiscard]] RigCounts counts() const;
  [[nodiscard]] const std::string& sourceName() const { return sourceName_; }

  /// Default deterministic accessory root naming policy (configurable in architecture):
  /// names starting "J_Sec_" (secondary cloth/body accessories) or "HairJoint".
  [[nodiscard]] static bool isDefaultAccessoryRootName(std::string_view name);

 private:
  std::string sourceName_;
  Momentum::Character character_;
  Momentum::ModelParameters initialParameters_;
  std::vector<BoneInfo> boneInfo_;
  std::vector<AccessoryChain> chains_;
  std::vector<int> momentumJointToBone_;
  std::vector<Momentum::Transform> restLocal_;
  std::vector<Momentum::Transform> restComponent_;
};

/// Evaluates Momentum anatomical state (parameter transform + passive limits + FK).
[[nodiscard]] Momentum::SkeletonState evaluateMomentumState(
    const RigModel& model,
    const Momentum::ModelParameters& parameters);

}  // namespace LabAvatar
