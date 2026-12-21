#include "RigFixture.h"
#include "TestHarness.h"

#include <LabAvatar/AccessoryPhysics.h>
#include <LabAvatar/Diagnostics.h>
#include <LabAvatar/ReconciledPose.h>

#include <algorithm>
#include <cmath>
#include <string>

using namespace LabAvatar;
using namespace rig_test;

RIG_TEST_CASE(OldAllDescendantsMeltRegressionImpossibleWithReconciliation) {
  RigModel model;
  std::string error;
  RIG_REQUIRE(model.build(makeSyntheticSource(), error));

  // Confirm the synthetic rig has anatomical eye/face nodes outside accessory sets.
  const auto& info = model.boneInfo();
  for (const BoneInfo& bone : info) {
    if (bone.humanoidName == "leftEye" || bone.name.find("FaceEye") != std::string::npos) {
      RIG_CHECK(bone.category == BoneCategory::Anatomical ||
                bone.category == BoneCategory::RigidExtra);
      RIG_CHECK(bone.chainId == -1);
      RIG_CHECK(bone.momentumJoint >= 0);
    }
  }
  int maxMomentumJoint = -1;
  for (const BoneInfo& bone : info) {
    if (bone.category == BoneCategory::AccessoryRoot ||
        bone.category == BoneCategory::AccessorySimulated) {
      RIG_CHECK(bone.momentumJoint == -1);
    } else {
      maxMomentumJoint = std::max(maxMomentumJoint, bone.momentumJoint);
    }
  }
  RIG_CHECK(maxMomentumJoint == model.momentumJointCount() - 1);

  ReconciledPose pose;
  RIG_REQUIRE(pose.init(model));
  pose.applyMomentumState(model, evaluateMomentumState(model, model.initialParameters()));
  AccessoryPhysics physics;
  RIG_REQUIRE(physics.initialize(model, pose, error));

  Momentum::ModelParameters params = model.initialParameters();
  const auto& names = model.character().parameterTransform.names;
  for (size_t i = 0; i < names.size(); ++i) {
    if (names[i] == "head_rx") params[i] = -0.4;
  }
  pose.applyMomentumState(model, evaluateMomentumState(model, params));
  for (int frame = 0; frame < 30; ++frame) {
    RIG_REQUIRE(physics.step(model, pose, frame / 60.0, 1.0 / 60.0, nullptr));
  }
  const DiagnosticsSnapshot snapshot = Diagnostics::compute(model, pose);
  RIG_CHECK(snapshot.allInvariantsPass());
  RIG_CHECK(snapshot.faceEyeRigidityError < 1e-6);
  RIG_CHECK(snapshot.anatomicalRigidityError < 1e-6);
  RIG_CHECK(snapshot.anatomicalAuthorityError < 1e-9);
  RIG_CHECK(snapshot.rootFollowTranslationError < 1e-6);
  RIG_CHECK(snapshot.accessoryMotionMax > 1e-5);

  // Accessory roots followed the head rotation while eye remained rigid to its parent.
  const int eyeBone = model.boneIndexForName("LeftEye");
  const int parentBone = info[static_cast<size_t>(eyeBone)].parent;
  const Momentum::Transform relative =
      pose.liveComponent()[static_cast<size_t>(parentBone)].inverse() *
      pose.liveComponent()[static_cast<size_t>(eyeBone)];
  const Momentum::Transform restRelative = model.restLocal()[static_cast<size_t>(eyeBone)];
  RIG_CHECK_NEAR((relative.translation - restRelative.translation).norm(), 0.0, 1e-9);
  RIG_CHECK_NEAR(std::abs(relative.rotation.dot(restRelative.rotation)), 1.0, 1e-9);
}

int main() { return rig_test::runAll("test_regression"); }
