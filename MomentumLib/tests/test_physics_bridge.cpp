#include "TestHarness.h"

#include <KawaiiBridge.h>

#include <MomentumLib/Model/CharacterBuilder.h>
#include <MomentumLib/Model/SkeletonState.h>

#include <cmath>
#include <vector>

using namespace Momentum;

namespace {

Character makeChainCharacter() {
  Skeleton skeleton;
  skeleton.joints.push_back(Joint{"root", -1, Quat::identity(), Vec3{0, 0, 0}});
  skeleton.joints.push_back(Joint{"link1", 0, Quat::identity(), Vec3{0, 0.5, 0}});
  skeleton.joints.push_back(Joint{"link2", 1, Quat::identity(), Vec3{0, 0.5, 0}});
  ParameterTransform transform = ParameterTransform::identity(skeleton.jointNames());
  return CharacterBuilder()
      .setName("bridge_fixture")
      .setSkeleton(skeleton)
      .setParameterTransform(transform)
      .build();
}

}  // namespace

MOMENTUM_TEST_CASE(PhysicsBridgeStepsFinitePose) {
  const Character character = makeChainCharacter();
  ModelParameters params(character.parameterTransform.numModelParameters(), Scalar(0));
  JointParameters jointParams = character.parameterTransform.apply(params);
  SkeletonState state;
  state.set(jointParams, character.skeleton, false);

  KawaiiBridge::PoseAdapter pose;
  TEST_REQUIRE(pose.init(character));
  pose.setFromCharacterState(character, state);

  KawaiiBridge::BridgeConfig config;
  config.rootBone = "root";
  config.gravity = {0, -9.8, 0};
  config.physicsSettings.damping = 0.1f;
  config.physicsSettings.stiffness = 0.05f;
  config.physicsSettings.radius = 0.02f;
  config.physicsSettings.limitAngle = 45.0f;
  config.useSimpleWorldCollision = true;
  config.groundCollision = true;

  KawaiiBridge::PhysicsBridge bridge;
  std::string error;
  TEST_REQUIRE(bridge.initialize(character, pose, config, error));
  std::vector<KawaiiPhysics::BoneTransform> outputs;
  for (int i = 0; i < 3; ++i) {
    TEST_REQUIRE(bridge.step(pose, i / 60.0, 1.0 / 60.0, &outputs));
  }
  TEST_REQUIRE(pose.componentTransforms().size() == character.skeleton.joints.size());
  for (const Transform& transform : pose.componentTransforms()) {
    TEST_CHECK(transform.allFinite());
  }
  TEST_CHECK(!outputs.empty());

  SkeletonState written = state;
  pose.writeBackToSkeletonState(written);
  TEST_CHECK(written.jointStates.size() == state.jointStates.size());

  // Deterministic repeat: a fresh adapter/bridge produces the same transforms.
  KawaiiBridge::PoseAdapter pose2;
  TEST_REQUIRE(pose2.init(character));
  pose2.setFromCharacterState(character, state);
  KawaiiBridge::PhysicsBridge bridge2;
  TEST_REQUIRE(bridge2.initialize(character, pose2, config, error));
  for (int i = 0; i < 3; ++i) {
    TEST_REQUIRE(bridge2.step(pose2, i / 60.0, 1.0 / 60.0, nullptr));
  }
  for (size_t i = 0; i < pose.componentTransforms().size(); ++i) {
    TEST_CHECK(pose.componentTransforms()[i].isApprox(
        pose2.componentTransforms()[i], 1e-12));
  }
}

int main() {
  return momentum_test::runAll("test_physics_bridge");
}
