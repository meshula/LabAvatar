#include "RigFixture.h"
#include "TestHarness.h"

#include <LabAvatar/AccessoryPhysics.h>
#include <LabAvatar/Diagnostics.h>
#include <LabAvatar/ReconciledPose.h>

#include <string>
#include <vector>

using namespace LabAvatar;
using namespace rig_test;

RIG_TEST_CASE(DiagnosticsProbeReportsCountsChainsAndInvariants) {
  RigModel model;
  std::string error;
  RIG_REQUIRE(model.build(makeSyntheticSource(), error));
  ReconciledPose pose;
  RIG_REQUIRE(pose.init(model));
  pose.applyMomentumState(model, evaluateMomentumState(model, model.initialParameters()));
  const DiagnosticsSnapshot snapshot = Diagnostics::compute(model, pose);
  RIG_CHECK(snapshot.allInvariantsPass());
  const std::string probe = Diagnostics::formatProbe(model, pose, snapshot);
  RIG_CHECK(probe.find("total=27") != std::string::npos);
  RIG_CHECK(probe.find("accessoryRoots=3") != std::string::npos);
  RIG_CHECK(probe.find("chains=3") != std::string::npos);
  RIG_CHECK(probe.find("[PASS] anatomical_authority") != std::string::npos);
  RIG_CHECK(probe.find("[PASS] root_follow_translation") != std::string::npos);
  RIG_CHECK(probe.find("[PASS] face_eye_rigidity") != std::string::npos);
  RIG_CHECK(probe.find("chain[0]") != std::string::npos);
  const std::string chains = Diagnostics::formatChainSummary(model);
  RIG_CHECK(chains.find("chain[0]") != std::string::npos);
}

RIG_TEST_CASE(RejectedPhysicsOutputsDoNotModifyAnatomicalBonesAndFailuresAreDetected) {
  RigModel model;
  std::string error;
  RIG_REQUIRE(model.build(makeSyntheticSource(), error));
  ReconciledPose pose;
  RIG_REQUIRE(pose.init(model));
  pose.applyMomentumState(model, evaluateMomentumState(model, model.initialParameters()));

  const auto& info = model.boneInfo();
  int eyeBone = -1;
  int accessoryRoot = -1;
  for (const BoneInfo& bone : info) {
    if (bone.humanoidName == "leftEye") eyeBone = bone.bone;
    if (bone.category == BoneCategory::AccessoryRoot && accessoryRoot < 0) accessoryRoot = bone.bone;
  }
  RIG_REQUIRE(eyeBone >= 0);
  RIG_REQUIRE(accessoryRoot >= 0);

  const Momentum::Transform eyeBefore = pose.liveComponent()[static_cast<size_t>(eyeBone)];
  KawaiiPhysics::BoneTransform badEye;
  badEye.bone = eyeBone;
  badEye.transform = toKawaii(Momentum::Transform(Momentum::Vec3{9, 9, 9}));
  KawaiiPhysics::BoneTransform badRoot;
  badRoot.bone = accessoryRoot;
  badRoot.transform = toKawaii(Momentum::Transform(Momentum::Vec3{-9, -9, -9}));
  pose.setLiveFromBase();
  pose.applyAccessoryOutputs(model, {badEye, badRoot});
  RIG_CHECK(pose.rejectedOutputCount() == 2);
  const Momentum::Transform& eyeAfter = pose.liveComponent()[static_cast<size_t>(eyeBone)];
  RIG_CHECK_NEAR((eyeAfter.translation - eyeBefore.translation).norm(), 0.0, 1e-12);

  const DiagnosticsSnapshot stillPass = Diagnostics::compute(model, pose);
  RIG_CHECK(stillPass.rejectedOutputs == 2);
  RIG_CHECK(!Diagnostics::compute(model, pose).allInvariantsPass());  // rejected output invariant fails

  // A rig with no accessory chains must fail root-follow invariants (not silently pass).
  RigSource noAccessories;
  noAccessories.name = "no_accessories";
  SourceBone root;
  root.name = "Root";
  noAccessories.bones.push_back(root);
  SourceBone hips;
  hips.name = "Hips";
  hips.parent = 0;
  hips.humanoidName = "hips";
  noAccessories.bones.push_back(hips);
  RigModel emptyModel;
  RIG_REQUIRE(emptyModel.build(noAccessories, error));
  ReconciledPose emptyPose;
  RIG_REQUIRE(emptyPose.init(emptyModel));
  emptyPose.applyMomentumState(emptyModel,
                               evaluateMomentumState(emptyModel, emptyModel.initialParameters()));
  const DiagnosticsSnapshot emptySnapshot = Diagnostics::compute(emptyModel, emptyPose);
  RIG_CHECK(!emptySnapshot.allInvariantsPass());
  AccessoryPhysics noPhysics;
  RIG_CHECK(!noPhysics.initialize(emptyModel, emptyPose, error));
  RIG_CHECK(!error.empty());
}

int main() { return rig_test::runAll("test_diagnostics"); }
