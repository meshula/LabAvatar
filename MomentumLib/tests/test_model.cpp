#include "TestHarness.h"
#include "TestFixture.h"

#include <MomentumLib/Model/Character.h>
#include <MomentumLib/Model/ParameterLimits.h>
#include <MomentumLib/Model/SkeletonState.h>

#include <cmath>
#include <stdexcept>
#include <vector>

using namespace Momentum;
using namespace momentum_test;

namespace {

bool throwsOnBuild(const CharacterBuilder& builder) {
  try {
    (void)builder.build();
  } catch (const std::exception&) {
    return true;
  }
  return false;
}

}  // namespace

MOMENTUM_TEST_CASE(SkeletonHierarchyAndQueries) {
  Skeleton skeleton;
  skeleton.joints.push_back(Joint{"root", -1, Quat::identity(), Vec3{0, 0, 0}});
  skeleton.joints.push_back(Joint{"left", 0, Quat::identity(), Vec3{-1, 0, 0}});
  skeleton.joints.push_back(Joint{"right", 0, Quat::identity(), Vec3{1, 0, 0}});
  skeleton.joints.push_back(Joint{"left_leaf", 1, Quat::identity(), Vec3{0, -1, 0}});
  skeleton.validate();
  TEST_CHECK(skeleton.findJoint("root") == 0);
  TEST_CHECK(skeleton.findJoint("missing") == kInvalidJoint);
  TEST_CHECK(skeleton.isAncestor(3, 0));
  TEST_CHECK(skeleton.isAncestor(3, 1));
  TEST_CHECK(!skeleton.isAncestor(3, 2));
  TEST_CHECK(skeleton.commonAncestor(3, 2) == 0);
  const std::vector<int> children = skeleton.childrenOf(0, false);
  TEST_CHECK(children.size() == 2);
  const std::vector<int> recursive = skeleton.childrenOf(0, true);
  TEST_CHECK(recursive.size() == 3);

  Skeleton invalid;
  invalid.joints.push_back(Joint{"child", 1, Quat::identity(), Vec3{}});
  invalid.joints.push_back(Joint{"parent", -1, Quat::identity(), Vec3{}});
  bool threw = false;
  try {
    invalid.validate();
  } catch (const std::exception&) {
    threw = true;
  }
  TEST_CHECK(threw);
}

MOMENTUM_TEST_CASE(ForwardKinematicsMatchesTransformOrder) {
  const Joint joint{"child", 0, Quat::fromAxisAngle(Vec3::unitY(), 0.3), Vec3{0, 1, 0}};
  const Scalar params[7] = {0.1, 0.2, 0.3, 0.2, -0.4, 0.5, 0.75};
  JointState state;
  state.set(joint, params, nullptr, true);

  const Quat expectedRotation =
      joint.preRotation.normalized() *
      Quat::fromAxisAngle(Vec3::unitZ(), params[RZ]) *
      Quat::fromAxisAngle(Vec3::unitY(), params[RY]) *
      Quat::fromAxisAngle(Vec3::unitX(), params[RX]);
  const Vec3 expectedTranslation{0.1, 1.2, 0.3};
  const Scalar expectedScale = std::exp2(params[SC]);

  TEST_CHECK_NEAR((state.localTransform.translation - expectedTranslation).norm(), 0.0, 1e-12);
  TEST_CHECK_NEAR(state.localTransform.scale, expectedScale, 1e-12);
  const Vec3 probe{0.2, -0.5, 0.7};
  const Vec3 expectedPoint =
      expectedTranslation + expectedRotation.rotate(expectedScale * probe);
  const Vec3 actualPoint = state.transform.transformPoint(probe);
  TEST_CHECK_NEAR((actualPoint - expectedPoint).norm(), 0.0, 1e-12);
  TEST_CHECK(state.transform.isApprox(state.localTransform, 1e-12));
}

MOMENTUM_TEST_CASE(DerivativeAxesMatchFiniteDifferences) {
  const Character character = makeChainCharacter();
  const Skeleton& skeleton = character.skeleton;
  JointParameters jointParams(21, Scalar(0));
  // Set root/j1/j2 rotations with j1 scale 1 (0 log2) and j2 scale 0.45 log2.
  jointParams[7 + TX] = 0.05;
  jointParams[7 + TY] = -0.02;
  jointParams[7 + RX] = 0.3;
  jointParams[7 + RY] = -0.2;
  jointParams[7 + RZ] = 0.4;
  jointParams[7 + SC] = 0.0;
  jointParams[14 + TX] = -0.03;
  jointParams[14 + TY] = 0.06;
  jointParams[14 + RX] = -0.5;
  jointParams[14 + RY] = 0.7;
  jointParams[14 + RZ] = -0.1;
  jointParams[14 + SC] = 0.45;

  SkeletonState state(jointParams, skeleton, true);
  const Vec3 localPoint{0.2, 0.4, -0.3};
  const Vec3 point = state.jointStates[2].transform.transformPoint(localPoint);
  const Scalar eps = 1e-6;

  for (int jointIndex = 2; jointIndex >= 1; --jointIndex) {
    const JointState& js = state.jointStates[static_cast<size_t>(jointIndex)];
    const Vec3 offset = point - js.transform.translation;
    for (int p = 0; p < 7; ++p) {
      const size_t jpIndex = static_cast<size_t>(jointIndex * 7 + p);
      JointParameters plus = jointParams;
      JointParameters minus = jointParams;
      plus[jpIndex] += eps;
      minus[jpIndex] -= eps;
      SkeletonState statePlus(plus, skeleton, false);
      SkeletonState stateMinus(minus, skeleton, false);
      const Vec3 pPlus = statePlus.jointStates[2].transform.transformPoint(localPoint);
      const Vec3 pMinus = stateMinus.jointStates[2].transform.transformPoint(localPoint);
      const Vec3 numeric = (pPlus - pMinus) / (Scalar(2) * eps);
      Vec3 analytic{};
      if (p < 3) {
        analytic = js.getTranslationDerivative(p);
      } else if (p < 6) {
        analytic = js.getRotationDerivative(p - 3, offset);
      } else {
        analytic = js.getScaleDerivative(offset);
      }
      const Scalar error = (numeric - analytic).norm();
      TEST_CHECK_NEAR(error, 0.0, 1e-5);
    }
  }
}

MOMENTUM_TEST_CASE(ParameterTransformSparseMappingAndLimits) {
  Skeleton skeleton;
  skeleton.joints.push_back(Joint{"root", -1, Quat::identity(), Vec3{0, 0, 0}});
  skeleton.joints.push_back(Joint{"child", 0, Quat::identity(), Vec3{0, 1, 0}});
  skeleton.validate();
  ParameterTransform transform = ParameterTransform::empty(14);
  transform.transform.resize(14, 3);
  transform.names = {"root_rx", "child_rz", "coupled"};
  transform.transform.set(3, 0, 1.0);
  transform.transform.set(12, 2, 2.0);
  transform.transform.set(7 + 3, 1, 1.0);
  transform.offsets.assign(14, Scalar(0));
  transform.offsets[4] = 0.25;
  transform.rebuildActiveJointParams();
  ModelParameters params{0.5, -0.25, 0.125};
  const JointParameters jp = transform.apply(params);
  TEST_CHECK_NEAR(jp[3], 0.5, 1e-12);
  TEST_CHECK_NEAR(jp[4], 0.25, 1e-12);
  TEST_CHECK_NEAR(jp[10], -0.25, 1e-12);
  TEST_CHECK_NEAR(jp[12], 0.25, 1e-12);
  TEST_CHECK(transform.getParameterIdByName("child_rz") == 1);
  TEST_CHECK(transform.getParameterIdByName("missing") == -1);
  CharacterParameters characterParams;
  characterParams.pose = params;
  characterParams.offsets.assign(14, Scalar(0));
  characterParams.offsets[10] = 0.4;
  const JointParameters jp2 = transform.apply(characterParams);
  TEST_CHECK_NEAR(jp2[10], 0.15, 1e-12);

  ParameterLimits limits;
  ParameterLimit passive = ParameterLimit::minMaxJoint(1, RZ, -0.5, 0.5, true);
  limits.push_back(passive);
  ParameterLimit active = ParameterLimit::minMaxJoint(1, RX, -0.1, 0.1, false);
  limits.push_back(active);
  JointParameters clamped = jp;
  clamped[7 + RZ] = 2.0;
  clamped[7 + RX] = 5.0;
  const JointParameters result = applyPassiveJointParameterLimits(limits, clamped);
  TEST_CHECK_NEAR(result[7 + RZ], 0.5, 1e-12);
  TEST_CHECK_NEAR(result[7 + RX], 5.0, 1e-12);  // non-passive not clamped
  TEST_CHECK(isInRange(ParameterLimit::linear(0, 1, 1, 0, -1, 1), 0.5));
  TEST_CHECK(!isInRange(ParameterLimit::linear(0, 1, 1, 0, -1, 1), 2.0));
  TEST_CHECK(isInRange(ParameterLimit::linear(0, 1, 1, 0), 100.0));
}

MOMENTUM_TEST_CASE(LinearSkinningAndCharacterState) {
  Skeleton skeleton;
  skeleton.joints.push_back(Joint{"root", -1, Quat::identity(), Vec3{0, 0, 0}});
  skeleton.joints.push_back(Joint{"child", 0, Quat::identity(), Vec3{0, 1, 0}});
  skeleton.validate();
  const ParameterTransform transform = ParameterTransform::identity(skeleton.jointNames());
  std::vector<Transform> inverseBindPose(2, Transform::identity());
  inverseBindPose[1] = Transform::makeTranslation(Vec3{0, -1, 0});
  const Character character = CharacterBuilder()
                                  .setName("skinning_fixture")
                                  .setSkeleton(skeleton)
                                  .setParameterTransform(transform)
                                  .addLocator(Locator{"tip", 1, Vec3{0, 0.5, 0}})
                                  .setInverseBindPose(inverseBindPose)
                                  .build();

  ModelParameters params(14, Scalar(0));
  params[7 + static_cast<int>(RZ)] = kPi * 0.5;  // child local rotation +90 deg Z
  CharacterState state;
  state.set(character, params);
  TEST_CHECK(state.locatorPositions.size() == 1);
  const Vec3 locator = state.locatorPositions[0];
  TEST_CHECK_NEAR(locator.x, -0.5, 1e-9);
  TEST_CHECK_NEAR(locator.y, 1.0, 1e-9);
  TEST_CHECK_NEAR(locator.z, 0.0, 1e-9);

  SkinWeights skin;
  skin.jointIndices.push_back(std::array<int, 4>{1, 0, 0, 0});
  skin.weights.push_back(std::array<Scalar, 4>{1.0, 0.0, 0.0, 0.0});
  const std::vector<Vec3> skinned =
      applySSD(character.inverseBindPose, skin, {Vec3{0, 2, 0}}, state.skeletonState);
  TEST_CHECK_NEAR(skinned[0].x, -1.0, 1e-9);
  TEST_CHECK_NEAR(skinned[0].y, 1.0, 1e-9);
  TEST_CHECK_NEAR(skinned[0].z, 0.0, 1e-9);

  const std::vector<Transform> skinTransforms =
      computeSkinningTransforms(state.skeletonState, character.inverseBindPose);
  TEST_CHECK(skinTransforms.size() == 2);
  TEST_CHECK(skinTransforms[0].isApprox(Transform::identity(), 1e-9));
}

MOMENTUM_TEST_CASE(CharacterBuilderRejectsInvalidDimensions) {
  Skeleton skeleton;
  skeleton.joints.push_back(Joint{"root", -1, Quat::identity(), Vec3{0, 0, 0}});
  TEST_CHECK(throwsOnBuild(CharacterBuilder()
                                .setSkeleton(skeleton)
                                .setParameterTransform(ParameterTransform::empty(3))));
}

int main() {
  return momentum_test::runAll("test_model");
}
