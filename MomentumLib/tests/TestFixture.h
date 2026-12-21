#pragma once

#include <MomentumLib/Model/CharacterBuilder.h>
#include <MomentumLib/Model/SkeletonState.h>

#include <string>
#include <vector>

namespace momentum_test {

using namespace Momentum;

inline SkeletonState evaluateState(const Character& character,
                                   const ModelParameters& parameters) {
  JointParameters jointParams = character.parameterTransform.apply(parameters);
  jointParams = applyPassiveJointParameterLimits(character.parameterLimits, jointParams);
  SkeletonState state;
  state.set(jointParams, character.skeleton, true);
  return state;
}

/// Small 3-joint chain with rotation parameters for joints 1 and 2 (6 model params).
inline Character makeChainCharacter() {
  Skeleton skeleton;
  skeleton.joints.push_back(Joint{"root", -1, Quat::identity(), Vec3{0, 0, 0}});
  skeleton.joints.push_back(Joint{"j1", 0, Quat::identity(), Vec3{0, 1, 0}});
  skeleton.joints.push_back(Joint{"j2", 1, Quat::identity(), Vec3{0, 1, 0}});

  ParameterTransform transform = ParameterTransform::empty(21);
  transform.transform.resize(21, 6);
  transform.names = {"j1_rx", "j1_ry", "j1_rz", "j2_rx", "j2_ry", "j2_rz"};
  for (int joint = 1; joint < 3; ++joint) {
    for (int axis = 0; axis < 3; ++axis) {
      transform.transform.set(joint * 7 + static_cast<int>(RX) + axis,
                              (joint - 1) * 3 + axis, Scalar(1));
    }
  }
  transform.offsets.assign(21, Scalar(0));
  transform.rebuildActiveJointParams();

  return CharacterBuilder()
      .setName("chain_fixture")
      .setSkeleton(std::move(skeleton))
      .setParameterTransform(std::move(transform))
      .addLocator(Locator{"FloorL", 2, Vec3{0, 0, 0}})
      .build();
}

/// Small humanoid fixture (18 joints, 54 body rotation params, two floor contacts,
/// masses) used for pose/balance/constraint tests.
inline Character makeHumanoidCharacter() {
  Skeleton skeleton;
  auto addJoint = [&](const std::string& name, int parent, const Vec3& offset) {
    const int id = static_cast<int>(skeleton.joints.size());
    skeleton.joints.push_back(Joint{name, parent, Quat::identity(), offset});
    return id;
  };
  const int pelvis = addJoint("pelvis", -1, Vec3{0, 1.0, 0});
  const int spine = addJoint("spine", pelvis, Vec3{0, 0.2, 0});
  const int chest = addJoint("chest", spine, Vec3{0, 0.2, 0});
  const int head = addJoint("head", chest, Vec3{0, 0.2, 0});
  const int lLeg = addJoint("l_upper_leg", pelvis, Vec3{-0.15, -0.1, 0});
  const int lKnee = addJoint("l_lower_leg", lLeg, Vec3{0, -0.35, 0});
  const int lFoot = addJoint("l_foot", lKnee, Vec3{0, -0.35, 0});
  const int rLeg = addJoint("r_upper_leg", pelvis, Vec3{0.15, -0.1, 0});
  const int rKnee = addJoint("r_lower_leg", rLeg, Vec3{0, -0.35, 0});
  const int rFoot = addJoint("r_foot", rKnee, Vec3{0, -0.35, 0});
  const int lClav = addJoint("l_clavicle", chest, Vec3{-0.15, 0.1, 0});
  const int lArm = addJoint("l_upper_arm", lClav, Vec3{-0.2, 0, 0});
  const int lFore = addJoint("l_lower_arm", lArm, Vec3{-0.25, 0, 0});
  const int lHand = addJoint("l_hand", lFore, Vec3{-0.25, 0, 0});
  const int rClav = addJoint("r_clavicle", chest, Vec3{0.15, 0.1, 0});
  const int rArm = addJoint("r_upper_arm", rClav, Vec3{0.2, 0, 0});
  const int rFore = addJoint("r_lower_arm", rArm, Vec3{0.25, 0, 0});
  const int rHand = addJoint("r_hand", rFore, Vec3{0.25, 0, 0});
  (void)head;
  (void)rHand;

  const int jointCount = static_cast<int>(skeleton.joints.size());
  ParameterTransform transform = ParameterTransform::empty(jointCount * 7);
  transform.transform.resize(jointCount * 7, jointCount * 3);
  transform.names.resize(static_cast<size_t>(jointCount * 3));
  for (int j = 0; j < jointCount; ++j) {
    for (int axis = 0; axis < 3; ++axis) {
      const int column = j * 3 + axis;
      transform.names[static_cast<size_t>(column)] =
          skeleton.joints[static_cast<size_t>(j)].name + "_" + kJointParameterNames[RX + axis];
      transform.transform.set(j * 7 + static_cast<int>(RX) + axis, column, Scalar(1));
    }
  }
  transform.offsets.assign(static_cast<size_t>(jointCount * 7), Scalar(0));
  transform.rebuildActiveJointParams();

  auto massProps = [&](int joint, Scalar mass) {
    JointPhysicalProperties props;
    props.jointName = skeleton.joints[static_cast<size_t>(joint)].name;
    props.jointIndex = joint;
    props.mass = mass;
    return props;
  };

  CharacterBuilder builder;
  builder.setName("humanoid_fixture")
      .setSkeleton(skeleton)
      .setParameterTransform(std::move(transform))
      .addLocator(Locator{"FloorL", lFoot, Vec3{0, -0.2, 0}})
      .addLocator(Locator{"FloorR", rFoot, Vec3{0, -0.2, 0}})
      .addPhysicalProperties(massProps(pelvis, 12))
      .addPhysicalProperties(massProps(spine, 8))
      .addPhysicalProperties(massProps(chest, 15))
      .addPhysicalProperties(massProps(head, 5))
      .addPhysicalProperties(massProps(lLeg, 8))
      .addPhysicalProperties(massProps(lKnee, 4))
      .addPhysicalProperties(massProps(lFoot, 1.5))
      .addPhysicalProperties(massProps(rLeg, 8))
      .addPhysicalProperties(massProps(rKnee, 4))
      .addPhysicalProperties(massProps(rFoot, 1.5))
      .addPhysicalProperties(massProps(lClav, 2))
      .addPhysicalProperties(massProps(lArm, 3))
      .addPhysicalProperties(massProps(lFore, 2))
      .addPhysicalProperties(massProps(lHand, 1))
      .addPhysicalProperties(massProps(rClav, 2))
      .addPhysicalProperties(massProps(rArm, 3))
      .addPhysicalProperties(massProps(rFore, 2))
      .addPhysicalProperties(massProps(rHand, 1));
  return builder.build();
}

}  // namespace momentum_test
