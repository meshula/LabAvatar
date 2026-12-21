#pragma once

#include <LabAvatar/RigModel.h>

#include <string>

namespace rig_test {

using namespace LabAvatar;

inline RigSource makeSyntheticSource() {
  RigSource source;
  source.name = "synthetic_humanoid";
  auto add = [&](const char* name,
                 int parent,
                 const char* humanoid,
                 Momentum::Vec3 translation = {},
                 bool hasMesh = false) {
    SourceBone bone;
    bone.name = name;
    bone.parent = parent;
    bone.humanoidName = humanoid != nullptr ? humanoid : "";
    bone.translation = translation;
    bone.rotation = Momentum::Quat::identity();
    bone.hasMesh = hasMesh;
    source.bones.push_back(std::move(bone));
    return static_cast<int>(source.bones.size()) - 1;
  };

  add("Root", -1, nullptr);
  const int hips = add("Hips", 0, "hips", {0, 1.0, 0});
  const int spine = add("Spine", hips, "spine", {0, 0.2, 0});
  const int chest = add("Chest", spine, "chest", {0, 0.2, 0});
  const int head = add("Head", chest, "head", {0, 0.2, 0});
  add("J_Adj_L_FaceEyeSet", head, nullptr);
  add("LeftEye", 5, "leftEye", {0.03, 0.05, 0.15});
  const int lUpperLeg = add("LeftUpperLeg", hips, "leftUpperLeg", {-0.15, -0.1, 0});
  const int lLowerLeg = add("LeftLowerLeg", lUpperLeg, "leftLowerLeg", {0, -0.35, 0});
  const int lFoot = add("LeftFoot", lLowerLeg, "leftFoot", {0, -0.35, 0});
  add("LeftToes", lFoot, "leftToes", {0, -0.05, 0.1});
  const int rUpperLeg = add("RightUpperLeg", hips, "rightUpperLeg", {0.15, -0.1, 0});
  const int rLowerLeg = add("RightLowerLeg", rUpperLeg, "rightLowerLeg", {0, -0.35, 0});
  const int rFoot = add("RightFoot", rLowerLeg, "rightFoot", {0, -0.35, 0});
  add("RightToes", rFoot, "rightToes", {0, -0.05, 0.1});
  const int lHand = add("LeftHand", chest, "leftHand", {-0.3, 0.1, 0});
  add("J_Bip_L_Index3_end", lHand, nullptr, {0, -0.05, 0});

  // Accessory chains.
  const int hairRoot = add("HairJoint-chain0", head, nullptr, {0, 0.1, -0.1});
  const int hair1 = add("HairJoint-chain0_1", hairRoot, nullptr, {0, -0.1, 0});
  add("HairJoint-chain0_2", hair1, nullptr, {0, -0.1, 0});
  const int skirtRoot = add("J_Sec_L_SkirtFront0", hips, nullptr, {-0.1, -0.1, 0.1});
  const int skirt1 = add("J_Sec_L_SkirtFront1", skirtRoot, nullptr, {0, -0.1, 0});
  add("J_Sec_L_SkirtFront1_end", skirt1, nullptr, {0, -0.1, 0});
  const int sleeveRoot = add("J_Sec_L_TipSleeve", lHand, nullptr, {0, 0, -0.05});
  add("J_Sec_L_TipSleeve_end", sleeveRoot, nullptr, {0, -0.05, 0});

  // Structural mesh/root nodes.
  const int hairs = add("Hairs", -1, nullptr);
  add("Hair001", hairs, nullptr, {0, 0, 0}, true);
  return source;
}

}  // namespace rig_test
