#pragma once

#include "vrm_character.h"

#include <MomentumLib/Model/Character.h>
#include <MomentumLib/Model/ParameterTransform.h>

#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace demo {

struct VrmModelInfo {
  int jointCount = 0;
  int modelParameterCount = 0;
  int limitCount = 0;
  int locatorCount = 0;
  int collisionShapeCount = 0;
  int physicalPropertyCount = 0;
  int humanoidJointCount = 0;
  double totalMass = 0;
};

/// Builds a MomentumLib parametric Character from the demo's loaded VRM skeleton/asset.
class VrmModelAdapter {
 public:
  bool build(const VrmCharacter& vrm, std::string& error);

  [[nodiscard]] const Momentum::Character& character() const { return character_; }
  [[nodiscard]] const Momentum::ModelParameters& initialParameters() const {
    return initialParameters_;
  }
  [[nodiscard]] const std::vector<int>& vrmBoneToJoint() const { return vrmBoneToJoint_; }
  [[nodiscard]] int jointForVrmBone(int vrmBoneIndex) const;
  [[nodiscard]] int jointForHumanoid(std::string_view humanoidName) const;
  [[nodiscard]] int parameterBaseForHumanoid(std::string_view humanoidName) const;
  [[nodiscard]] VrmModelInfo info() const;
  [[nodiscard]] const std::string& probeSummary() const { return probeSummary_; }

 private:
  Momentum::Character character_;
  Momentum::ModelParameters initialParameters_;
  std::vector<int> vrmBoneToJoint_;
  std::unordered_map<std::string, int> humanoidToJoint_;
  std::unordered_map<std::string, int> humanoidToParamBase_;
  std::string probeSummary_;
};

}  // namespace demo
