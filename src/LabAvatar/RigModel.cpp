#include <LabAvatar/JointLimits.h>
#include <LabAvatar/RigModel.h>

#include <LabAvatar/RcsfMapping.h>

#include <MomentumLib/Common/Checks.h>
#include <MomentumLib/Model/CharacterBuilder.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <string_view>
#include <unordered_map>
#include <utility>

namespace LabAvatar {

namespace {

using namespace Momentum;

constexpr const char* kBodyHumanoidNames[] = {
    "hips",           "spine",          "chest",          "upperChest",
    "neck",           "head",           "leftShoulder",   "rightShoulder",
    "leftUpperArm",   "rightUpperArm",  "leftLowerArm",   "rightLowerArm",
    "leftHand",       "rightHand",      "leftUpperLeg",   "rightUpperLeg",
    "leftLowerLeg",   "rightLowerLeg",  "leftFoot",       "rightFoot",
    "leftToes",       "rightToes",
};

bool startsWith(std::string_view value, std::string_view prefix) {
  return value.size() >= prefix.size() && value.substr(0, prefix.size()) == prefix;
}

bool endsWith(std::string_view value, std::string_view suffix) {
  return value.size() >= suffix.size() &&
         value.substr(value.size() - suffix.size()) == suffix;
}

AccessoryGroup groupForName(std::string_view name) {
  if (name.find("Hair") != std::string_view::npos) return AccessoryGroup::Hair;
  if (name.find("Skirt") != std::string_view::npos) return AccessoryGroup::Skirt;
  if (name.find("Sleeve") != std::string_view::npos) return AccessoryGroup::Sleeve;
  if (name.find("Bust") != std::string_view::npos) return AccessoryGroup::Bust;
  return AccessoryGroup::Other;
}

}  // namespace

const char* toString(BoneCategory category) {
  switch (category) {
    case BoneCategory::Anatomical: return "anatomical";
    case BoneCategory::RigidExtra: return "rigid-extra";
    case BoneCategory::Structural: return "structural";
    case BoneCategory::AccessoryRoot: return "accessory-root";
    case BoneCategory::AccessorySimulated: return "accessory-simulated";
  }
  return "unknown";
}

const char* toString(AccessoryGroup group) {
  switch (group) {
    case AccessoryGroup::None: return "none";
    case AccessoryGroup::Hair: return "hair";
    case AccessoryGroup::Skirt: return "skirt";
    case AccessoryGroup::Sleeve: return "sleeve";
    case AccessoryGroup::Bust: return "bust";
    case AccessoryGroup::Other: return "other";
  }
  return "unknown";
}

bool RigModel::isDefaultAccessoryRootName(std::string_view name) {
  return startsWith(name, "J_Sec_") || startsWith(name, "HairJoint");
}

bool RigModel::build(const RigSource& source, std::string& error) {
  error.clear();
  sourceName_ = source.name;
  boneInfo_.clear();
  chains_.clear();
  momentumJointToBone_.clear();
  restLocal_.clear();
  restComponent_.clear();
  initialParameters_.clear();
  character_ = Character{};

  const int n = static_cast<int>(source.bones.size());
  if (n == 0) {
    error = "source rig has no bones";
    return false;
  }
  // Parent-before-child is required for source indices; roots may appear anywhere only if parent==-1.

  // Validate hierarchy + rest transforms.
  restLocal_.resize(static_cast<size_t>(n));
  restComponent_.resize(static_cast<size_t>(n));
  std::vector<std::vector<int>> children(static_cast<size_t>(n));
  for (int i = 0; i < n; ++i) {
    const SourceBone& bone = source.bones[static_cast<size_t>(i)];
    if (bone.name.empty()) {
      error = "bone " + std::to_string(i) + " has empty name";
      return false;
    }
    if (bone.parent != -1) {
      if (bone.parent < 0 || bone.parent >= i) {
        error = "bone '" + bone.name + "' parent " + std::to_string(bone.parent) +
                " violates parent-before-child ordering at index " + std::to_string(i);
        return false;
      }
      children[static_cast<size_t>(bone.parent)].push_back(i);
    }
    Transform local;
    local.translation = bone.translation;
    local.rotation = bone.rotation.normalized();
    local.scale = std::abs(bone.scale) > kEpsilon ? bone.scale : 1;
    if (!local.allFinite()) {
      error = "bone '" + bone.name + "' has non-finite rest transform";
      return false;
    }
    restLocal_[static_cast<size_t>(i)] = local;
    restComponent_[static_cast<size_t>(i)] =
        bone.parent == -1 ? local : restComponent_[static_cast<size_t>(bone.parent)] * local;
  }

  const RcsfMapping& mapping = RcsfMapping::instance();
  boneInfo_.resize(static_cast<size_t>(n));
  std::vector<BoneCategory> categories(static_cast<size_t>(n), BoneCategory::RigidExtra);

  // Deterministic classification (parent-before-child).
  for (int i = 0; i < n; ++i) {
    const SourceBone& bone = source.bones[static_cast<size_t>(i)];
    BoneCategory category = BoneCategory::RigidExtra;
    if (bone.parent >= 0) {
      const BoneCategory parentCategory = categories[static_cast<size_t>(bone.parent)];
      if (parentCategory == BoneCategory::AccessoryRoot ||
          parentCategory == BoneCategory::AccessorySimulated) {
        category = BoneCategory::AccessorySimulated;
      }
    }
    if (category == BoneCategory::RigidExtra) {
      // Any VRM humanoid semantic bone is anatomical even if RCSF lacks a row for an older
      // revision alias (e.g. VRM 0.x leftThumbIntermediate/rightThumbIntermediate).
      if (!bone.humanoidName.empty()) {
        category = BoneCategory::Anatomical;
      } else if (isDefaultAccessoryRootName(bone.name)) {
        category = BoneCategory::AccessoryRoot;
      } else if (bone.parent == -1) {
        category = BoneCategory::Structural;
      } else if (bone.hasMesh && bone.humanoidName.empty()) {
        category = BoneCategory::Structural;
      } else if (startsWith(bone.name, "J_Adj_") || endsWith(bone.name, "_end") ||
                 endsWith(bone.name, "_null")) {
        category = BoneCategory::RigidExtra;
      } else {
        category = BoneCategory::RigidExtra;  // fail-safe: never accidentally simulate unknown nodes
      }
    }
    categories[static_cast<size_t>(i)] = category;
    BoneInfo& info = boneInfo_[static_cast<size_t>(i)];
    info.bone = i;
    info.name = bone.name;
    info.humanoidName = bone.humanoidName;
    info.category = category;
    info.parent = bone.parent;
    if (category == BoneCategory::Anatomical) {
      const int canonicalIndex = mapping.findVrm(bone.humanoidName);
      if (canonicalIndex >= 0) {
        info.canonicalJoint = std::string(mapping.canonicalName(static_cast<size_t>(canonicalIndex)));
      }
    }
  }

  // Accessory chains: topmost accessory roots and their descendant subtrees.
  for (int i = 0; i < n; ++i) {
    if (categories[static_cast<size_t>(i)] != BoneCategory::AccessoryRoot) continue;
    AccessoryChain chain;
    chain.id = static_cast<int>(chains_.size());
    chain.rootBone = i;
    chain.driverBone = source.bones[static_cast<size_t>(i)].parent;
    chain.name = source.bones[static_cast<size_t>(i)].name;
    chain.group = groupForName(chain.name);
    if (chain.driverBone < 0) {
      error = "accessory root '" + chain.name + "' has no Momentum driver parent";
      return false;
    }
    const BoneCategory driverCategory = categories[static_cast<size_t>(chain.driverBone)];
    if (driverCategory == BoneCategory::AccessoryRoot ||
        driverCategory == BoneCategory::AccessorySimulated) {
      error = "accessory root '" + chain.name + "' parent is accessory";
      return false;
    }
    chain.rootRestRelative = restComponent_[static_cast<size_t>(chain.driverBone)].inverse() *
                             restComponent_[static_cast<size_t>(i)];
    // Collect entire accessory subtree in source/topological order.
    std::vector<int> stack{i};
    while (!stack.empty()) {
      const int current = stack.back();
      stack.pop_back();
      chain.nodes.push_back(current);
      for (auto it = children[static_cast<size_t>(current)].rbegin();
           it != children[static_cast<size_t>(current)].rend(); ++it) {
        if (categories[static_cast<size_t>(*it)] != BoneCategory::AccessorySimulated) {
          error = "non-accessory child under accessory node '" +
                  source.bones[static_cast<size_t>(*it)].name + "'";
          return false;
        }
        stack.push_back(*it);
      }
    }
    std::sort(chain.nodes.begin(), chain.nodes.end());
    for (size_t segment = 0; segment < chain.nodes.size(); ++segment) {
      const int node = chain.nodes[segment];
      BoneInfo& info = boneInfo_[static_cast<size_t>(node)];
      info.chainId = chain.id;
      info.chainSegment = static_cast<int>(segment);
      info.driverBone = chain.driverBone;
      info.accessoryGroup = chain.group;
    }
    chains_.push_back(std::move(chain));
  }
  // Accessory roots may have been assigned chain segment 0 above; any orphan accessory propagated?
  for (int i = 0; i < n; ++i) {
    if (boneInfo_[static_cast<size_t>(i)].category == BoneCategory::AccessorySimulated &&
        boneInfo_[static_cast<size_t>(i)].chainId < 0) {
      error = "accessory node '" + boneInfo_[static_cast<size_t>(i)].name +
              "' has no accessory root ancestor";
      return false;
    }
  }

  // Momentum skeleton: all non-accessory source nodes in source order.
  Skeleton skeleton;
  momentumJointToBone_.clear();
  for (int i = 0; i < n; ++i) {
    const BoneCategory category = categories[static_cast<size_t>(i)];
    if (category == BoneCategory::AccessoryRoot ||
        category == BoneCategory::AccessorySimulated) {
      continue;
    }
    const SourceBone& sourceBone = source.bones[static_cast<size_t>(i)];
    Joint joint;
    joint.name = sourceBone.name;
    if (sourceBone.parent >= 0) {
      const int parentJoint = boneInfo_[static_cast<size_t>(sourceBone.parent)].momentumJoint;
      if (parentJoint < 0) {
        error = "non-accessory bone '" + sourceBone.name + "' has accessory parent";
        return false;
      }
      joint.parent = parentJoint;
    } else {
      joint.parent = -1;
    }
    joint.translationOffset = sourceBone.translation;
    joint.preRotation = sourceBone.rotation.normalized();
    const int jointIndex = static_cast<int>(skeleton.joints.size());
    skeleton.joints.push_back(std::move(joint));
    boneInfo_[static_cast<size_t>(i)].momentumJoint = jointIndex;
    momentumJointToBone_.push_back(i);
  }
  skeleton.validate();

  // Model parameters: 3 local rotation params per present body humanoid joint.
  const int jointCount = static_cast<int>(skeleton.joints.size());
  std::unordered_map<std::string, int> humanoidToBone;
  for (int i = 0; i < n; ++i) {
    if (!boneInfo_[static_cast<size_t>(i)].humanoidName.empty()) {
      humanoidToBone[boneInfo_[static_cast<size_t>(i)].humanoidName] = i;
    }
  }
  struct Control {
    int bone = -1;
    int joint = -1;
    std::string name;
    int columnBase = -1;
  };
  std::vector<Control> controls;
  for (const char* name : kBodyHumanoidNames) {
    const auto it = humanoidToBone.find(name);
    if (it == humanoidToBone.end()) continue;
    const BoneInfo& info = boneInfo_[static_cast<size_t>(it->second)];
    if (info.momentumJoint < 0) continue;
    controls.push_back(Control{it->second, info.momentumJoint, name, -1});
  }
  ParameterTransform transform = ParameterTransform::empty(jointCount * 7);
  const int numParams = static_cast<int>(controls.size()) * 3;
  transform.transform.resize(jointCount * 7, numParams);
  transform.names.reserve(static_cast<size_t>(numParams));
  int column = 0;
  for (Control& control : controls) {
    control.columnBase = column;
    boneInfo_[static_cast<size_t>(control.bone)].hasMomentumParams = true;
    for (int axis = 0; axis < 3; ++axis) {
      transform.names.push_back(control.name + "_" + kJointParameterNames[RX + static_cast<size_t>(axis)]);
      transform.transform.set(control.joint * 7 + static_cast<int>(RX) + axis, column, Scalar(1));
      ++column;
    }
  }
  transform.offsets.assign(static_cast<size_t>(jointCount * 7), Scalar(0));
  transform.rebuildActiveJointParams();

  ModelParameters initial(static_cast<size_t>(numParams), Scalar(0));
  auto setParam = [&](std::string_view controlName, int axis, Scalar value) {
    for (const Control& control : controls) {
      if (control.name == controlName) {
        initial[static_cast<size_t>(control.columnBase + axis)] = value;
        return;
      }
    }
  };
  setParam("leftUpperArm", 2, Scalar(1.1));
  setParam("rightUpperArm", 2, Scalar(-1.1));

  ParameterLimits limits;
  limits.reserve(controls.size() * 3);
  for (const Control& control : controls) {
    const HumanoidJointLimits anatomical = anatomicalJointLimits(control.name);
    // All 22 body humanoid controls have MHR-derived anatomical bounds. Keep the
    // previous generic bounds as a fail-safe for any future/unrecognized control.
    const JointAxisLimits bounds = anatomical.available
                                       ? anatomical.bounds
                                       : JointAxisLimits{{-2.2, -2.2, -2.2}, {2.2, 2.2, 2.2}};
    for (int axis = 0; axis < 3; ++axis) {
      limits.push_back(ParameterLimit::minMaxJoint(
          static_cast<size_t>(control.joint),
          static_cast<size_t>(RX) + static_cast<size_t>(axis),
          static_cast<Scalar>(bounds.min[static_cast<size_t>(axis)]),
          static_cast<Scalar>(bounds.max[static_cast<size_t>(axis)]),
          false, Scalar(1)));
    }
  }

  // Rest state of Momentum skeleton at zero params for locators.
  JointParameters zeroJp(static_cast<size_t>(jointCount * 7), Scalar(0));
  SkeletonState restState;
  restState.set(zeroJp, skeleton, false);

  std::vector<Locator> locators;
  auto addFloorLocator = [&](const char* humanoidName, const char* locatorName) {
    const auto it = humanoidToBone.find(humanoidName);
    if (it == humanoidToBone.end()) return;
    const int jointIndex = boneInfo_[static_cast<size_t>(it->second)].momentumJoint;
    if (jointIndex < 0) return;
    const Transform& restTransform = restState.jointStates[static_cast<size_t>(jointIndex)].transform;
    const Scalar scale = std::abs(restTransform.scale) > Scalar(1e-12) ? restTransform.scale : Scalar(1);
    const Vec3 worldDown{0, -restTransform.translation.y, 0};
    const Vec3 localOffset = restTransform.rotation.conjugate().rotate(worldDown) / scale;
    locators.push_back(Locator{locatorName, jointIndex, localOffset});
  };
  addFloorLocator("leftFoot", "FloorL");
  addFloorLocator("rightFoot", "FloorR");

  CollisionGeometry collision;
  auto addShapeIfPresent = [&](const char* humanoidName, CollisionShapeType type,
                               Scalar radius, Scalar height, const char* shapeName) {
    const auto it = humanoidToBone.find(humanoidName);
    if (it == humanoidToBone.end()) return;
    const int jointIndex = boneInfo_[static_cast<size_t>(it->second)].momentumJoint;
    if (jointIndex < 0) return;
    CollisionShape shape;
    shape.name = shapeName;
    shape.type = type;
    shape.parent = jointIndex;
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
    const auto it = humanoidToBone.find(entry.name);
    if (it == humanoidToBone.end()) continue;
    const BoneInfo& info = boneInfo_[static_cast<size_t>(it->second)];
    if (info.momentumJoint < 0) continue;
    JointPhysicalProperties props;
    props.jointName = info.name;
    props.jointIndex = info.momentumJoint;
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

  character_ = CharacterBuilder()
                   .setName(source.name.empty() ? "rig_source" : source.name)
                   .setSkeleton(std::move(skeleton))
                   .setParameterTransform(std::move(transform))
                   .setLimits(std::move(limits))
                   .setLocators(std::move(locators))
                   .setCollision(std::move(collision))
                   .setPhysicalProperties(std::move(physicalProperties))
                   .build();
  initialParameters_ = std::move(initial);
  return true;
}

int RigModel::boneIndexForName(std::string_view name) const {
  for (const BoneInfo& info : boneInfo_) {
    if (info.name == name) return info.bone;
  }
  return -1;
}

int RigModel::chainForBone(int bone) const {
  if (bone < 0 || static_cast<size_t>(bone) >= boneInfo_.size()) return -1;
  return boneInfo_[static_cast<size_t>(bone)].chainId;
}

RigCounts RigModel::counts() const {
  RigCounts counts;
  counts.totalBones = static_cast<int>(boneInfo_.size());
  counts.chainCount = static_cast<int>(chains_.size());
  counts.momentumJoints = momentumJointCount();
  counts.momentumParameters = character_.parameterTransform.numModelParameters();
  for (const BoneInfo& info : boneInfo_) {
    switch (info.category) {
      case BoneCategory::Anatomical:
        ++counts.anatomical;
        if (info.hasMomentumParams) ++counts.anatomicalParameterized;
        break;
      case BoneCategory::RigidExtra:
        ++counts.rigidExtra;
        break;
      case BoneCategory::Structural:
        ++counts.structural;
        break;
      case BoneCategory::AccessoryRoot:
        ++counts.accessoryRoots;
        ++counts.accessoryTotal;
        break;
      case BoneCategory::AccessorySimulated:
        ++counts.accessorySimulated;
        ++counts.accessoryTotal;
        break;
    }
  }
  return counts;
}

SkeletonState evaluateMomentumState(const RigModel& model,
                                    const ModelParameters& parameters) {
  const Character& character = model.character();
  JointParameters jointParams = character.parameterTransform.apply(parameters);
  jointParams = applyPassiveJointParameterLimits(character.parameterLimits, jointParams);
  SkeletonState state;
  state.set(jointParams, character.skeleton, true);
  return state;
}

}  // namespace LabAvatar
