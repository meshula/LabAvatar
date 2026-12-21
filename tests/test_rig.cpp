#include "RigFixture.h"
#include "TestHarness.h"

#include <LabAvatar/RigModel.h>

#include <algorithm>
#include <string>

using namespace LabAvatar;
using namespace rig_test;

RIG_TEST_CASE(ClassificationChainsAndMomentumRig) {
  const RigSource source = makeSyntheticSource();
  RigModel model;
  std::string error;
  RIG_REQUIRE(model.build(source, error));
  RIG_CHECK(error.empty());
  const RigCounts counts = model.counts();
  RIG_CHECK(counts.totalBones == 27);
  RIG_CHECK(counts.anatomical == 14);
  RIG_CHECK(counts.rigidExtra == 2);
  RIG_CHECK(counts.structural == 3);
  RIG_CHECK(counts.accessoryRoots == 3);
  RIG_CHECK(counts.accessorySimulated == 5);
  RIG_CHECK(counts.chainCount == 3);
  RIG_CHECK(counts.anatomical + counts.rigidExtra + counts.structural == counts.momentumJoints);
  RIG_CHECK(counts.momentumParameters == 13 * 3);
  RIG_CHECK(model.character().skeleton.joints.size() ==
            static_cast<size_t>(counts.momentumJoints));

  const auto& info = model.boneInfo();
  RIG_CHECK(info[static_cast<size_t>(model.boneIndexForName("hips"))].category ==
            BoneCategory::Anatomical);
  RIG_CHECK(info[static_cast<size_t>(model.boneIndexForName("LeftEye"))].category ==
            BoneCategory::Anatomical);
  RIG_CHECK(!info[static_cast<size_t>(model.boneIndexForName("LeftEye"))].hasMomentumParams);
  RIG_CHECK(info[static_cast<size_t>(model.boneIndexForName("J_Adj_L_FaceEyeSet"))].category ==
            BoneCategory::RigidExtra);
  RIG_CHECK(info[static_cast<size_t>(model.boneIndexForName("J_Bip_L_Index3_end"))].category ==
            BoneCategory::RigidExtra);
  RIG_CHECK(info[static_cast<size_t>(model.boneIndexForName("Hair001"))].category ==
            BoneCategory::Structural);
  RIG_CHECK(info[static_cast<size_t>(model.boneIndexForName("HairJoint-chain0"))].category ==
            BoneCategory::AccessoryRoot);
  RIG_CHECK(info[static_cast<size_t>(model.boneIndexForName("HairJoint-chain0_1"))].category ==
            BoneCategory::AccessorySimulated);
  RIG_CHECK(info[static_cast<size_t>(model.boneIndexForName("HairJoint-chain0_1"))].momentumJoint ==
            -1);
  RIG_CHECK(info[static_cast<size_t>(model.boneIndexForName("HairJoint-chain0"))].canonicalJoint.empty());
  RIG_CHECK(info[static_cast<size_t>(model.boneIndexForName("Hips"))].canonicalJoint == "Hips");

  RIG_REQUIRE(model.chains().size() == 3);
  for (const AccessoryChain& chain : model.chains()) {
    RIG_CHECK(chain.driverBone >= 0);
    RIG_CHECK(chain.rootBone >= 0);
    RIG_CHECK(!chain.nodes.empty());
    RIG_CHECK(chain.nodes.front() == chain.rootBone);
    const BoneInfo& driver = info[static_cast<size_t>(chain.driverBone)];
    RIG_CHECK(driver.category != BoneCategory::AccessoryRoot &&
              driver.category != BoneCategory::AccessorySimulated);
  }
  const auto hair = std::find_if(model.chains().begin(), model.chains().end(), [](const auto& c) {
    return c.group == AccessoryGroup::Hair;
  });
  RIG_REQUIRE(hair != model.chains().end());
  RIG_CHECK(hair->nodes.size() == 3);
  RIG_CHECK(info[static_cast<size_t>(hair->driverBone)].name == "Head");

  // Rest transforms are deterministic and finite; initial params are arms-down defaults when
  // controls exist (synthetic source has no upper arms, so params remain zero).
  for (const Momentum::Transform& t : model.restComponent()) RIG_CHECK(t.allFinite());
  RIG_CHECK(model.initialParameters().size() ==
            static_cast<size_t>(counts.momentumParameters));
}

RIG_TEST_CASE(InvalidAndEdgeCaseSourcesAreHandled) {
  RigSource bad = makeSyntheticSource();
  bad.bones[1].parent = 5;  // child index > parent index => invalid ordering
  RigModel model;
  std::string error;
  RIG_CHECK(!model.build(bad, error));
  RIG_CHECK(!error.empty());

  // Unknown non-canonical leaf defaults to rigid extra (never accidentally simulated).
  RigSource edge;
  edge.name = "edge";
  SourceBone root;
  root.name = "Root";
  edge.bones.push_back(root);
  SourceBone unknown;
  unknown.name = "MysteryNode";
  unknown.parent = 0;
  edge.bones.push_back(unknown);
  RIG_REQUIRE(model.build(edge, error));
  RIG_CHECK(model.boneInfo()[1].category == BoneCategory::RigidExtra);
  RIG_CHECK(model.chains().empty());

  RigSource empty;
  RIG_CHECK(!model.build(empty, error));
}

RIG_TEST_CASE(HumanoidAliasesRemainAnatomicalWithoutRcsfRow) {
  // VRM 0.x names thumb intermediate bones differently from VRM 1.0 / LabRCSF.
  // Any non-empty VRM humanoid semantic bone stays anatomical even without a canonical row.
  RigSource source;
  source.name = "vrm0_thumb_alias";
  auto add = [&](const char* name, int parent, const char* humanoid) {
    SourceBone bone;
    bone.name = name;
    bone.parent = parent;
    bone.humanoidName = humanoid != nullptr ? humanoid : "";
    source.bones.push_back(std::move(bone));
    return static_cast<int>(source.bones.size()) - 1;
  };
  add("Root", -1, nullptr);
  const int hips = add("J_Bip_C_Hips", 0, "hips");
  const int thumb1 = add("J_Bip_L_Thumb1", hips, "leftThumbProximal");
  const int thumb2 = add("J_Bip_L_Thumb2", thumb1, "leftThumbIntermediate");
  const int thumb3 = add("J_Bip_L_Thumb3", thumb2, "leftThumbDistal");
  RigModel model;
  std::string error;
  RIG_REQUIRE(model.build(source, error));
  const auto& info = model.boneInfo();
  for (int bone : {hips, thumb1, thumb2, thumb3}) {
    RIG_CHECK(info[static_cast<size_t>(bone)].category == BoneCategory::Anatomical);
    RIG_CHECK(info[static_cast<size_t>(bone)].momentumJoint >= 0);
  }
  RIG_CHECK(info[static_cast<size_t>(thumb1)].canonicalJoint == "LeftThumbProximal");
  RIG_CHECK(info[static_cast<size_t>(thumb2)].canonicalJoint.empty());
  RIG_CHECK(info[static_cast<size_t>(thumb3)].canonicalJoint == "LeftThumbDistal");
  RIG_CHECK(!info[static_cast<size_t>(thumb2)].hasMomentumParams);
  RIG_CHECK(model.chains().empty());
  RIG_CHECK(model.counts().anatomical == 4);
  RIG_CHECK(model.counts().structural == 1);
  RIG_CHECK(model.counts().momentumJoints == 5);
}

int main() { return rig_test::runAll("test_rig"); }
