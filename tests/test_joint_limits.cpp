#include "RigFixture.h"
#include "TestHarness.h"

#include <LabAvatar/JointLimits.h>
#include <LabAvatar/RigModel.h>

#include <cmath>
#include <string_view>

using namespace LabAvatar;
using namespace rig_test;

namespace {

const Momentum::ParameterLimit* findJointLimit(const Momentum::Character& character,
                                              int joint,
                                              size_t jointParameter) {
  for (const Momentum::ParameterLimit& limit : character.parameterLimits) {
    if (limit.type == Momentum::LimitType::MinMaxJoint &&
        limit.jointIndex == static_cast<size_t>(joint) &&
        limit.jointParameter == jointParameter) {
      return &limit;
    }
  }
  return nullptr;
}

}  // namespace

RIG_TEST_CASE(AnatomicalLimitsCoverAllBodyHumanoidControls) {
  const char* names[] = {
      "hips",         "spine",        "chest",        "upperChest",
      "neck",         "head",         "leftShoulder", "rightShoulder",
      "leftUpperArm", "rightUpperArm", "leftLowerArm", "rightLowerArm",
      "leftHand",     "rightHand",    "leftUpperLeg", "rightUpperLeg",
      "leftLowerLeg", "rightLowerLeg", "leftFoot",    "rightFoot",
      "leftToes",     "rightToes",
  };
  for (const char* name : names) {
    const HumanoidJointLimits limits = anatomicalJointLimits(name);
    RIG_CHECK(limits.available);
    for (size_t axis = 0; axis < 3; ++axis) {
      RIG_CHECK(std::isfinite(limits.bounds.min[axis]));
      RIG_CHECK(std::isfinite(limits.bounds.max[axis]));
      RIG_CHECK(limits.bounds.min[axis] <= limits.bounds.max[axis]);
    }
  }
  RIG_CHECK(!anatomicalJointLimits("leftIndexProximal").available);
  RIG_CHECK(!anatomicalJointLimits("unknown").available);
}

RIG_TEST_CASE(AnatomicalLimitsEncodeMhrDerivedAxesAndHinges) {
  const HumanoidJointLimits spine = anatomicalJointLimits("spine");
  const HumanoidJointLimits chest = anatomicalJointLimits("chest");
  const HumanoidJointLimits upperChest = anatomicalJointLimits("upperChest");
  RIG_REQUIRE(spine.available && chest.available && upperChest.available);
  // MHR total spine ranges: bend [-0.5, 1.5] -> rx [-1.5, 0.5], twist +/-0.9, lean +/-0.7.
  RIG_CHECK_NEAR(spine.bounds.min[0] + chest.bounds.min[0] + upperChest.bounds.min[0],
                 -1.5, 1e-12);
  RIG_CHECK_NEAR(spine.bounds.max[0] + chest.bounds.max[0] + upperChest.bounds.max[0], 0.5,
                 1e-12);
  RIG_CHECK_NEAR(spine.bounds.min[1] + chest.bounds.min[1] + upperChest.bounds.min[1], -0.9,
                 1e-12);
  RIG_CHECK_NEAR(spine.bounds.max[1] + chest.bounds.max[1] + upperChest.bounds.max[1], 0.9,
                 1e-12);
  RIG_CHECK_NEAR(spine.bounds.min[2] + chest.bounds.min[2] + upperChest.bounds.min[2], -0.7,
                 1e-12);
  RIG_CHECK_NEAR(spine.bounds.max[2] + chest.bounds.max[2] + upperChest.bounds.max[2], 0.7,
                 1e-12);

  // Knees are hinges: flexion [-2.8, 0] on rx, twist on ry, side-bend locked on rz.
  const HumanoidJointLimits lKnee = anatomicalJointLimits("leftLowerLeg");
  const HumanoidJointLimits rKnee = anatomicalJointLimits("rightLowerLeg");
  RIG_CHECK_NEAR(lKnee.bounds.min[0], -2.8, 1e-12);
  RIG_CHECK_NEAR(lKnee.bounds.max[0], 0.0, 1e-12);
  RIG_CHECK_NEAR(lKnee.bounds.min[1], -1.2, 1e-12);
  RIG_CHECK_NEAR(lKnee.bounds.max[1], 1.0, 1e-12);
  RIG_CHECK_NEAR(lKnee.bounds.min[2], 0.0, 1e-12);
  RIG_CHECK_NEAR(lKnee.bounds.max[2], 0.0, 1e-12);
  RIG_CHECK_NEAR(rKnee.bounds.min[1], -1.0, 1e-12);
  RIG_CHECK_NEAR(rKnee.bounds.max[1], 1.2, 1e-12);

  // Elbows: flexion around ry with mirrored signs; side-bend locked.
  const HumanoidJointLimits lElbow = anatomicalJointLimits("leftLowerArm");
  const HumanoidJointLimits rElbow = anatomicalJointLimits("rightLowerArm");
  RIG_CHECK_NEAR(lElbow.bounds.min[1], -2.0, 1e-12);
  RIG_CHECK_NEAR(lElbow.bounds.max[1], 0.5, 1e-12);
  RIG_CHECK_NEAR(rElbow.bounds.min[1], -0.5, 1e-12);
  RIG_CHECK_NEAR(rElbow.bounds.max[1], 2.0, 1e-12);
  RIG_CHECK_NEAR(lElbow.bounds.min[2], 0.0, 1e-12);
  RIG_CHECK_NEAR(lElbow.bounds.max[2], 0.0, 1e-12);

  // Locked clavicle twist, foot yaw, and toe lateral axes.
  const HumanoidJointLimits lClavicle = anatomicalJointLimits("leftShoulder");
  RIG_CHECK_NEAR(lClavicle.bounds.min[0], 0.0, 1e-12);
  RIG_CHECK_NEAR(lClavicle.bounds.max[0], 0.0, 1e-12);
  const HumanoidJointLimits lFoot = anatomicalJointLimits("leftFoot");
  RIG_CHECK_NEAR(lFoot.bounds.min[1], 0.0, 1e-12);
  RIG_CHECK_NEAR(lFoot.bounds.max[1], 0.0, 1e-12);
  const HumanoidJointLimits lToes = anatomicalJointLimits("leftToes");
  RIG_CHECK_NEAR(lToes.bounds.min[1], 0.0, 1e-12);
  RIG_CHECK_NEAR(lToes.bounds.max[2], 0.0, 1e-12);

  // The initial relaxed arms-down pose must lie inside the MHR-derived shoulder bounds.
  const HumanoidJointLimits lArm = anatomicalJointLimits("leftUpperArm");
  const HumanoidJointLimits rArm = anatomicalJointLimits("rightUpperArm");
  RIG_CHECK(lArm.bounds.min[2] <= 1.1 && 1.1 <= lArm.bounds.max[2]);
  RIG_CHECK(rArm.bounds.min[2] <= -1.1 && -1.1 <= rArm.bounds.max[2]);
}

RIG_TEST_CASE(RigModelPopulatesCharacterWithAnatomicalLimits) {
  const RigSource source = makeSyntheticSource();
  RigModel model;
  std::string error;
  RIG_REQUIRE(model.build(source, error));
  const Momentum::Character& character = model.character();
  RIG_CHECK(!character.parameterLimits.empty());
  RIG_CHECK(static_cast<int>(character.parameterLimits.size()) ==
            model.counts().momentumParameters);

  for (const BoneInfo& bone : model.boneInfo()) {
    if (!bone.hasMomentumParams) continue;
    const HumanoidJointLimits expected = anatomicalJointLimits(bone.humanoidName);
    RIG_REQUIRE(expected.available);
    for (size_t axis = 0; axis < 3; ++axis) {
      const Momentum::ParameterLimit* limit =
          findJointLimit(character, bone.momentumJoint, Momentum::RX + axis);
      RIG_REQUIRE(limit != nullptr);
      RIG_CHECK_NEAR(limit->limits.x, expected.bounds.min[axis], 1e-12);
      RIG_CHECK_NEAR(limit->limits.y, expected.bounds.max[axis], 1e-12);
      RIG_CHECK_NEAR(limit->weight, 1.0, 1e-12);
    }
  }

  // Check a representative non-default mapping on the built character.
  const BoneInfo& lKnee =
      model.boneInfo()[static_cast<size_t>(model.boneIndexForName("LeftLowerLeg"))];
  RIG_REQUIRE(lKnee.momentumJoint >= 0);
  const Momentum::ParameterLimit* kneeRx =
      findJointLimit(character, lKnee.momentumJoint, Momentum::RX);
  RIG_REQUIRE(kneeRx != nullptr);
  RIG_CHECK_NEAR(kneeRx->limits.x, -2.8, 1e-12);
  RIG_CHECK_NEAR(kneeRx->limits.y, 0.0, 1e-12);
}

int main() { return rig_test::runAll("test_joint_limits"); }
