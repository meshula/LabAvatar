#include "vrm_model.h"

#include <MomentumLib/Model/CharacterBuilder.h>
#include <MomentumLib/Model/SkeletonState.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <sstream>
#include <utility>

namespace demo {
namespace {

using Momentum::CollisionGeometry;
using Momentum::CollisionShape;
using Momentum::CollisionShapeType;
using Momentum::Joint;
using Momentum::JointParameters;
using Momentum::JointPhysicalProperties;
using Momentum::Locator;
using Momentum::Mat3;
using Momentum::Mat4;
using Momentum::ModelParameters;
using Momentum::ParameterLimit;
using Momentum::ParameterLimits;
using Momentum::ParameterTransform;
using Momentum::Quat;
using Momentum::Scalar;
using Momentum::Skeleton;
using Momentum::SkeletonState;
using Momentum::Transform;
using Momentum::Vec3;

Quat toMomentumQuat(const KawaiiPhysics::Quat& q) {
  return Quat{q.x, q.y, q.z, q.w}.normalized();
}

Vec3 toMomentumVec3(const KawaiiPhysics::Vec3& v) { return Vec3{v.x, v.y, v.z}; }

Transform inverseBindToTransform(const Mat4f& columnMajor) {
  Mat4 rowMajor = Mat4::identity();
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      rowMajor(row, col) = static_cast<Scalar>(columnMajor.m[col * 4 + row]);
    }
  }
  return Transform::fromMatrix(rowMajor);
}

}  // namespace

bool VrmModelAdapter::build(const VrmCharacter& vrm, std::string& error) {
  error.clear();
  character_ = Momentum::Character{};
  initialParameters_.clear();
  vrmBoneToJoint_.clear();
  humanoidToJoint_.clear();
  humanoidToParamBase_.clear();
  probeSummary_.clear();

  if (vrm.bones.empty()) {
    error = "VRM character has no bones";
    return false;
  }

  const int boneCount = static_cast<int>(vrm.bones.size());
  // Topological order (parent before child); VRM bones are indexed by glTF node.
  std::vector<int> order;
  order.reserve(static_cast<size_t>(boneCount));
  std::vector<int> state(static_cast<size_t>(boneCount), 0);
  auto visit = [&](auto&& self, int index) -> bool {
    if (index < 0 || index >= boneCount) return true;
    if (state[static_cast<size_t>(index)] == 2) return true;
    if (state[static_cast<size_t>(index)] == 1) {
      error = "VRM skeleton contains a parent cycle";
      return false;
    }
    state[static_cast<size_t>(index)] = 1;
    const int parent = vrm.bones[static_cast<size_t>(index)].parentBone;
    if (parent >= 0 && !self(self, parent)) return false;
    state[static_cast<size_t>(index)] = 2;
    order.push_back(index);
    return true;
  };
  for (int i = 0; i < boneCount; ++i) {
    if (!visit(visit, i)) return false;
  }

  Skeleton skeleton;
  skeleton.joints.reserve(static_cast<size_t>(boneCount));
  vrmBoneToJoint_.assign(static_cast<size_t>(boneCount), -1);
  for (size_t newIndex = 0; newIndex < order.size(); ++newIndex) {
    const int vrmIndex = order[newIndex];
    vrmBoneToJoint_[static_cast<size_t>(vrmIndex)] = static_cast<int>(newIndex);
  }
  for (size_t newIndex = 0; newIndex < order.size(); ++newIndex) {
    const int vrmIndex = order[newIndex];
    const VrmBone& source = vrm.bones[static_cast<size_t>(vrmIndex)];
    Joint joint;
    joint.name = source.name;
    joint.parent = source.parentBone >= 0 &&
                           static_cast<size_t>(source.parentBone) < vrmBoneToJoint_.size()
                       ? vrmBoneToJoint_[static_cast<size_t>(source.parentBone)]
                       : -1;
    joint.translationOffset = toMomentumVec3(source.localRest.translation);
    joint.preRotation = toMomentumQuat(source.localRest.rotation);
    skeleton.joints.push_back(std::move(joint));
  }
  skeleton.validate();
  const int jointCount = static_cast<int>(skeleton.joints.size());

  // Humanoid lookup: prefer loader's bone.humanoidName mapping; fall back to humanoid table.
  for (int vrmIndex = 0; vrmIndex < boneCount; ++vrmIndex) {
    const VrmBone& bone = vrm.bones[static_cast<size_t>(vrmIndex)];
    if (!bone.humanoidName.empty()) {
      const int joint = vrmBoneToJoint_[static_cast<size_t>(vrmIndex)];
      if (joint >= 0) humanoidToJoint_[bone.humanoidName] = joint;
    }
  }
  if (humanoidToJoint_.empty()) {
    for (const VrmHumanoidBone& h : vrm.humanoid) {
      if (h.boneIndex >= 0 && static_cast<size_t>(h.boneIndex) < vrmBoneToJoint_.size()) {
        const int joint = vrmBoneToJoint_[static_cast<size_t>(h.boneIndex)];
        if (joint >= 0 && !h.boneName.empty()) humanoidToJoint_[h.boneName] = joint;
      }
    }
  }

  // Model parameters: 3 local rotation parameters (rx, ry, rz) per body humanoid bone.
  // Exclude finger/eye detail bones to keep the real-time solve small and stable.
  auto isBodyHumanoid = [](std::string_view name) {
    return name == "hips" || name == "spine" || name == "chest" || name == "upperChest" ||
           name == "neck" || name == "head" || name == "leftShoulder" ||
           name == "rightShoulder" || name == "leftUpperArm" || name == "rightUpperArm" ||
           name == "leftLowerArm" || name == "rightLowerArm" || name == "leftHand" ||
           name == "rightHand" || name == "leftUpperLeg" || name == "rightUpperLeg" ||
           name == "leftLowerLeg" || name == "rightLowerLeg" || name == "leftFoot" ||
           name == "rightFoot" || name == "leftToes" || name == "rightToes";
  };
  std::vector<std::pair<int, std::string>> humanoidOrder;
  humanoidOrder.reserve(humanoidToJoint_.size());
  for (const auto& entry : humanoidToJoint_) {
    if (isBodyHumanoid(entry.first)) humanoidOrder.emplace_back(entry.second, entry.first);
  }
  std::sort(humanoidOrder.begin(), humanoidOrder.end());

  ParameterTransform transform = ParameterTransform::empty(jointCount * 7);
  const int numModelParams = static_cast<int>(humanoidOrder.size()) * 3;
  transform.transform.resize(jointCount * 7, numModelParams);
  transform.names.reserve(static_cast<size_t>(numModelParams));
  int column = 0;
  for (const auto& entry : humanoidOrder) {
    const int joint = entry.first;
    const std::string& name = entry.second;
    humanoidToParamBase_[name] = column;
    for (int axis = 0; axis < 3; ++axis) {
      transform.names.push_back(
          name + "_" + Momentum::kJointParameterNames[Momentum::RX + static_cast<size_t>(axis)]);
      transform.transform.set(joint * 7 + static_cast<int>(Momentum::RX) + axis, column, Scalar(1));
      ++column;
    }
  }
  transform.offsets.assign(static_cast<size_t>(jointCount * 7), Scalar(0));
  transform.rebuildActiveJointParams();

  ModelParameters initialParams(static_cast<size_t>(numModelParams), Scalar(0));
  auto setRotation = [&](const char* humanoidName, int axis, Scalar value) {
    const auto it = humanoidToParamBase_.find(humanoidName);
    if (it != humanoidToParamBase_.end()) {
      initialParams[static_cast<size_t>(it->second + axis)] = value;
    }
  };
  // Relaxed arm pose (matches the Kawaii demo's arms-down offset).
  setRotation("leftUpperArm", 2, Scalar(1.1));
  setRotation("rightUpperArm", 2, Scalar(-1.1));

  ParameterLimits limits;
  limits.reserve(humanoidOrder.size() * 3);
  for (const auto& entry : humanoidOrder) {
    const int joint = entry.first;
    for (int axis = 0; axis < 3; ++axis) {
      limits.push_back(ParameterLimit::minMaxJoint(
          static_cast<size_t>(joint),
          static_cast<size_t>(Momentum::RX) + static_cast<size_t>(axis),
          Scalar(-2.2), Scalar(2.2), false, Scalar(1)));
    }
  }

  // Zero-parameter rest component transforms for locator placement.
  JointParameters zeroJointParams(static_cast<size_t>(jointCount * 7), Scalar(0));
  SkeletonState restState;
  restState.set(zeroJointParams, skeleton, false);

  std::vector<Locator> locators;
  auto addFloorLocator = [&](const char* humanoidName, const char* locatorName) {
    const auto it = humanoidToJoint_.find(humanoidName);
    if (it == humanoidToJoint_.end()) return;
    const int joint = it->second;
    const Transform& restTransform = restState.jointStates[static_cast<size_t>(joint)].transform;
    const Scalar scale = std::abs(restTransform.scale) > Scalar(1e-12) ? restTransform.scale : Scalar(1);
    // Project the foot origin down onto the ground plane y = 0.
    const Vec3 worldDown{0, -restTransform.translation.y, 0};
    const Vec3 localOffset = restTransform.rotation.conjugate().rotate(worldDown) / scale;
    locators.push_back(Locator{locatorName, joint, localOffset});
  };
  addFloorLocator("leftFoot", "FloorL");
  addFloorLocator("rightFoot", "FloorR");

  CollisionGeometry collision;
  auto addShapeIfPresent = [&](const char* humanoidName, CollisionShapeType type,
                               Scalar radius, Scalar height, const char* shapeName) {
    const auto it = humanoidToJoint_.find(humanoidName);
    if (it == humanoidToJoint_.end()) return;
    CollisionShape shape;
    shape.name = shapeName;
    shape.type = type;
    shape.parent = it->second;
    shape.radius = radius;
    shape.height = height;
    collision.shapes.push_back(std::move(shape));
  };
  addShapeIfPresent("hips", CollisionShapeType::Sphere, 0.12, 0, "hips_sphere");
  addShapeIfPresent("head", CollisionShapeType::Sphere, 0.09, 0, "head_sphere");
  addShapeIfPresent("leftUpperLeg", CollisionShapeType::Capsule, 0.075, 0.34, "leftUpperLeg_capsule");
  addShapeIfPresent("rightUpperLeg", CollisionShapeType::Capsule, 0.075, 0.34, "rightUpperLeg_capsule");
  addShapeIfPresent("leftLowerLeg", CollisionShapeType::Capsule, 0.055, 0.34, "leftLowerLeg_capsule");
  addShapeIfPresent("rightLowerLeg", CollisionShapeType::Capsule, 0.055, 0.34, "rightLowerLeg_capsule");
  addShapeIfPresent("leftUpperArm", CollisionShapeType::Capsule, 0.045, 0.25, "leftUpperArm_capsule");
  addShapeIfPresent("rightUpperArm", CollisionShapeType::Capsule, 0.045, 0.25, "rightUpperArm_capsule");
  addShapeIfPresent("leftLowerArm", CollisionShapeType::Capsule, 0.04, 0.24, "leftLowerArm_capsule");
  addShapeIfPresent("rightLowerArm", CollisionShapeType::Capsule, 0.04, 0.24, "rightLowerArm_capsule");

  struct MassEntry {
    const char* name;
    Scalar mass;
  };
  const MassEntry massTable[] = {
      {"hips", 12.0}, {"spine", 8.0}, {"chest", 10.0}, {"upperChest", 5.0},
      {"neck", 1.0}, {"head", 5.0},
      {"leftShoulder", 2.0}, {"rightShoulder", 2.0},
      {"leftUpperArm", 3.0}, {"rightUpperArm", 3.0},
      {"leftLowerArm", 2.0}, {"rightLowerArm", 2.0},
      {"leftHand", 1.0}, {"rightHand", 1.0},
      {"leftUpperLeg", 8.0}, {"rightUpperLeg", 8.0},
      {"leftLowerLeg", 4.0}, {"rightLowerLeg", 4.0},
      {"leftFoot", 1.5}, {"rightFoot", 1.5},
      {"leftToes", 0.5}, {"rightToes", 0.5},
  };
  std::vector<JointPhysicalProperties> physicalProperties;
  for (const MassEntry& entry : massTable) {
    const auto it = humanoidToJoint_.find(entry.name);
    if (it == humanoidToJoint_.end()) continue;
    JointPhysicalProperties props;
    props.jointName = skeleton.joints[static_cast<size_t>(it->second)].name;
    props.jointIndex = it->second;
    props.mass = entry.mass;
    props.centerOfMassOffset = Vec3{};
    props.inertia = Mat3::zero();
    props.inertiaRotation = Quat::identity();
    physicalProperties.push_back(std::move(props));
  }
  if (physicalProperties.empty()) {
    for (int joint = 0; joint < jointCount; ++joint) {
      JointPhysicalProperties props;
      props.jointName = skeleton.joints[static_cast<size_t>(joint)].name;
      props.jointIndex = joint;
      props.mass = Scalar(1);
      physicalProperties.push_back(std::move(props));
    }
  }

  std::vector<Transform> inverseBindPose(static_cast<size_t>(jointCount), Transform::identity());
  if (!vrm.skins.empty()) {
    for (const VrmSkinJoint& skinJoint : vrm.skins.front().joints) {
      if (skinJoint.nodeIndex < 0 ||
          static_cast<size_t>(skinJoint.nodeIndex) >= vrmBoneToJoint_.size()) {
        continue;
      }
      const int joint = vrmBoneToJoint_[static_cast<size_t>(skinJoint.nodeIndex)];
      if (joint >= 0) {
        inverseBindPose[static_cast<size_t>(joint)] =
            inverseBindToTransform(skinJoint.inverseBind);
      }
    }
  }

  character_ = Momentum::CharacterBuilder()
                   .setName(vrm.name.empty() ? "vr_vrm" : vrm.name)
                   .setSkeleton(std::move(skeleton))
                   .setParameterTransform(std::move(transform))
                   .setLimits(std::move(limits))
                   .setLocators(std::move(locators))
                   .setCollision(std::move(collision))
                   .setPhysicalProperties(std::move(physicalProperties))
                   .setInverseBindPose(std::move(inverseBindPose))
                   .build();
  initialParameters_ = std::move(initialParams);

  std::ostringstream out;
  out << "MomentumLib model: joints=" << jointCount
      << " humanoidJoints=" << humanoidToJoint_.size()
      << " modelParams=" << numModelParams
      << " limits=" << character_.parameterLimits.size()
      << " locators=" << character_.locators.size()
      << " collisionShapes=" << character_.collision.shapes.size()
      << " physicalProperties=" << character_.physicalProperties.size()
      << " inverseBindPose=" << character_.inverseBindPose.size()
      << "\n  initial non-zero params:";
  int nonZero = 0;
  for (size_t p = 0; p < initialParameters_.size(); ++p) {
    if (std::abs(initialParameters_[p]) > 1e-12) {
      out << " " << character_.parameterTransform.names[p] << "=" << initialParameters_[p];
      ++nonZero;
    }
  }
  if (nonZero == 0) out << " none";
  out << "\n  locators:";
  for (const Locator& locator : character_.locators) {
    const Vec3 world = restState.jointStates[static_cast<size_t>(locator.parent)]
                           .transform.transformPoint(locator.offset);
    out << " " << locator.name << "@(" << std::fixed << std::setprecision(3) << world.x << ","
        << world.y << "," << world.z << ")";
  }
  probeSummary_ = out.str();
  return true;
}

int VrmModelAdapter::jointForVrmBone(int vrmBoneIndex) const {
  if (vrmBoneIndex < 0 || static_cast<size_t>(vrmBoneIndex) >= vrmBoneToJoint_.size()) return -1;
  return vrmBoneToJoint_[static_cast<size_t>(vrmBoneIndex)];
}

int VrmModelAdapter::jointForHumanoid(std::string_view humanoidName) const {
  const auto it = humanoidToJoint_.find(std::string(humanoidName));
  return it == humanoidToJoint_.end() ? -1 : it->second;
}

int VrmModelAdapter::parameterBaseForHumanoid(std::string_view humanoidName) const {
  const auto it = humanoidToParamBase_.find(std::string(humanoidName));
  return it == humanoidToParamBase_.end() ? -1 : it->second;
}

VrmModelInfo VrmModelAdapter::info() const {
  VrmModelInfo info;
  info.jointCount = static_cast<int>(character_.skeleton.joints.size());
  info.modelParameterCount = character_.parameterTransform.numModelParameters();
  info.limitCount = static_cast<int>(character_.parameterLimits.size());
  info.locatorCount = static_cast<int>(character_.locators.size());
  info.collisionShapeCount = static_cast<int>(character_.collision.shapes.size());
  info.physicalPropertyCount = static_cast<int>(character_.physicalProperties.size());
  info.humanoidJointCount = static_cast<int>(humanoidToJoint_.size());
  for (const JointPhysicalProperties& props : character_.physicalProperties) {
    info.totalMass += props.mass;
  }
  return info;
}

}  // namespace demo
