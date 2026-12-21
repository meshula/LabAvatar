#include "KawaiiBridge.h"

#include <MomentumLib/Common/Checks.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>

namespace Momentum::KawaiiBridge {

KawaiiPhysics::Vec3 toKawaii(const Vec3& value) { return {value.x, value.y, value.z}; }

KawaiiPhysics::Quat toKawaii(const Quat& value) { return {value.x, value.y, value.z, value.w}; }

KawaiiPhysics::Transform toKawaii(const Transform& value) {
  KawaiiPhysics::Transform out;
  out.translation = toKawaii(value.translation);
  out.rotation = toKawaii(value.rotation);
  out.scale = {value.scale, value.scale, value.scale};
  return out;
}

Vec3 fromKawaii(const KawaiiPhysics::Vec3& value) { return {value.x, value.y, value.z}; }

Quat fromKawaii(const KawaiiPhysics::Quat& value) {
  return {value.x, value.y, value.z, value.w};
}

Transform fromKawaii(const KawaiiPhysics::Transform& value) {
  Transform out;
  out.translation = fromKawaii(value.translation);
  out.rotation = fromKawaii(value.rotation).normalized();
  out.scale = (value.scale.x + value.scale.y + value.scale.z) / Scalar(3);
  if (std::abs(out.scale) <= kEpsilon) out.scale = 1;
  return out;
}

KawaiiPhysics::GroundHit FlatGroundProvider::sampleGround(
    uint64_t queryingEntity, const KawaiiPhysics::Transform& componentToWorld) const {
  (void)queryingEntity;
  (void)componentToWorld;
  KawaiiPhysics::GroundHit hit;
  if (!enabled) {
    return hit;
  }
  hit.hit = true;
  hit.noGround = false;
  hit.location = {0.0, height, 0.0};
  hit.normal = normal;
  return hit;
}

bool PoseAdapter::init(const Character& character) {
  character_ = &character;
  character.skeleton.validate();
  restLocal_.clear();
  local_.clear();
  component_.clear();
  nameToIndex_.clear();
  const size_t n = character.skeleton.joints.size();
  restLocal_.reserve(n);
  nameToIndex_.reserve(n);
  for (size_t i = 0; i < n; ++i) {
    const Joint& joint = character.skeleton.joints[i];
    Transform rest;
    rest.translation = joint.translationOffset;
    rest.rotation = joint.preRotation.normalized();
    rest.scale = 1;
    restLocal_.push_back(rest);
    nameToIndex_[joint.name] = static_cast<KawaiiPhysics::BoneIndex>(i);
  }
  resetToRest();
  return !character.skeleton.joints.empty();
}

void PoseAdapter::resetToRest() {
  local_ = restLocal_;
  componentDirty_ = true;
}

void PoseAdapter::setFromCharacterState(const Character& character, const SkeletonState& state) {
  if (character_ == nullptr) {
    init(character);
  }
  MOMENTUM_VALID_ARGUMENT(state.jointStates.size() == restLocal_.size(),
                          "SkeletonState joint count does not match PoseAdapter skeleton");
  local_.resize(state.jointStates.size());
  component_.resize(state.jointStates.size());
  for (size_t i = 0; i < state.jointStates.size(); ++i) {
    local_[i] = state.jointStates[i].localTransform;
    local_[i].rotation = local_[i].rotation.normalized();
    component_[i] = state.jointStates[i].transform;
    component_[i].rotation = component_[i].rotation.normalized();
  }
  componentDirty_ = false;
}

void PoseAdapter::ensureComponents() const {
  if (!componentDirty_) {
    return;
  }
  const size_t n = local_.size();
  component_.resize(n);
  for (size_t i = 0; i < n; ++i) {
    const KawaiiPhysics::BoneIndex parentBone = parent(static_cast<KawaiiPhysics::BoneIndex>(i));
    if (parentBone >= 0 && static_cast<size_t>(parentBone) < i) {
      component_[i] = component_[static_cast<size_t>(parentBone)] * local_[i];
    } else if (parentBone >= 0 && static_cast<size_t>(parentBone) < n) {
      component_[i] = component_[static_cast<size_t>(parentBone)] * local_[i];
    } else {
      component_[i] = local_[i];
    }
    component_[i].rotation = component_[i].rotation.normalized();
  }
  componentDirty_ = false;
}

void PoseAdapter::applyComponentOutputs(const std::vector<KawaiiPhysics::BoneTransform>& outputs) {
  if (character_ == nullptr) {
    return;
  }
  ensureComponents();
  for (const KawaiiPhysics::BoneTransform& output : outputs) {
    if (output.bone >= 0 && static_cast<size_t>(output.bone) < component_.size()) {
      component_[static_cast<size_t>(output.bone)] = fromKawaii(output.transform);
    }
  }
  for (const KawaiiPhysics::BoneTransform& output : outputs) {
    const KawaiiPhysics::BoneIndex bone = output.bone;
    if (bone < 0 || static_cast<size_t>(bone) >= local_.size()) continue;
    const KawaiiPhysics::BoneIndex parentBone = parent(bone);
    Transform local = component_[static_cast<size_t>(bone)];
    if (parentBone >= 0 && static_cast<size_t>(parentBone) < component_.size()) {
      local = component_[static_cast<size_t>(parentBone)].inverse() * local;
    }
    local.rotation = local.rotation.normalized();
    local_[static_cast<size_t>(bone)] = local;
  }
  componentDirty_ = false;
}

void PoseAdapter::writeBackToSkeletonState(SkeletonState& state) const {
  ensureComponents();
  MOMENTUM_VALID_ARGUMENT(state.jointStates.size() == local_.size(),
                          "SkeletonState joint count does not match PoseAdapter skeleton");
  for (size_t i = 0; i < local_.size(); ++i) {
    state.jointStates[i].localTransform = local_[i];
    state.jointStates[i].transform = component_[i];
    state.jointStates[i].derivDirty = true;
  }
}

const std::vector<Transform>& PoseAdapter::componentTransforms() const {
  ensureComponents();
  return component_;
}

int PoseAdapter::boneCount() const {
  return character_ != nullptr ? static_cast<int>(character_->skeleton.joints.size()) : 0;
}

std::string_view PoseAdapter::boneName(KawaiiPhysics::BoneIndex bone) const {
  if (character_ == nullptr || bone < 0 ||
      static_cast<size_t>(bone) >= character_->skeleton.joints.size()) {
    return {};
  }
  return character_->skeleton.joints[static_cast<size_t>(bone)].name;
}

KawaiiPhysics::BoneIndex PoseAdapter::parent(KawaiiPhysics::BoneIndex bone) const {
  if (character_ == nullptr || bone < 0 ||
      static_cast<size_t>(bone) >= character_->skeleton.joints.size()) {
    return KawaiiPhysics::kInvalidBone;
  }
  const int parentIndex =
      character_->skeleton.joints[static_cast<size_t>(bone)].parent;
  return parentIndex == kInvalidJoint ? KawaiiPhysics::kInvalidBone
                                      : static_cast<KawaiiPhysics::BoneIndex>(parentIndex);
}

KawaiiPhysics::Transform PoseAdapter::refPoseLocal(KawaiiPhysics::BoneIndex bone) const {
  if (bone < 0 || static_cast<size_t>(bone) >= restLocal_.size()) {
    return KawaiiPhysics::Transform::identity();
  }
  return toKawaii(restLocal_[static_cast<size_t>(bone)]);
}

KawaiiPhysics::BoneIndex PoseAdapter::findBone(std::string_view name) const {
  const auto it = nameToIndex_.find(std::string(name));
  return it == nameToIndex_.end() ? KawaiiPhysics::kInvalidBone : it->second;
}

KawaiiPhysics::Transform PoseAdapter::getLocalSpace(KawaiiPhysics::BoneIndex bone) const {
  if (bone < 0 || static_cast<size_t>(bone) >= local_.size()) {
    return KawaiiPhysics::Transform::identity();
  }
  return toKawaii(local_[static_cast<size_t>(bone)]);
}

void PoseAdapter::setLocalSpace(KawaiiPhysics::BoneIndex bone,
                                const KawaiiPhysics::Transform& transform) {
  if (bone < 0 || static_cast<size_t>(bone) >= local_.size()) return;
  local_[static_cast<size_t>(bone)] = fromKawaii(transform);
  componentDirty_ = true;
}

KawaiiPhysics::Transform PoseAdapter::getComponentSpace(KawaiiPhysics::BoneIndex bone) const {
  ensureComponents();
  if (bone < 0 || static_cast<size_t>(bone) >= component_.size()) {
    return KawaiiPhysics::Transform::identity();
  }
  return toKawaii(component_[static_cast<size_t>(bone)]);
}

void PoseAdapter::setComponentSpace(KawaiiPhysics::BoneIndex bone,
                                    const KawaiiPhysics::Transform& transform) {
  if (bone < 0 || static_cast<size_t>(bone) >= local_.size()) return;
  const KawaiiPhysics::BoneIndex parentBone = parent(bone);
  Transform component = fromKawaii(transform);
  Transform local = component;
  if (parentBone >= 0) {
    const Transform parentComponent = fromKawaii(getComponentSpace(parentBone));
    local = parentComponent.inverse() * component;
  }
  local.rotation = local.rotation.normalized();
  local_[static_cast<size_t>(bone)] = local;
  componentDirty_ = true;
}

bool PhysicsBridge::initialize(const Character& character,
                               PoseAdapter& pose,
                               const BridgeConfig& config,
                               std::string& error) {
  ready_ = false;
  error.clear();
  if (character.skeleton.joints.empty()) {
    error = "cannot initialize physics bridge with empty skeleton";
    return false;
  }
  if (pose.character() == nullptr && !pose.init(character)) {
    error = "failed to initialize PoseAdapter";
    return false;
  }

  node_ = KawaiiPhysics::PhysicsNode{};
  const std::string rootName = config.rootBone.empty() ? character.skeleton.joints.front().name
                                                       : config.rootBone;
  node_.rootBone.name = rootName;
  node_.rootBone.index = static_cast<KawaiiPhysics::BoneIndex>(
      character.skeleton.findJointOrThrow(rootName));
  for (const std::string& name : config.additionalRootBones) {
    KawaiiPhysics::RootBoneSetting setting;
    setting.rootBone.name = name;
    setting.rootBone.index = static_cast<KawaiiPhysics::BoneIndex>(
        character.skeleton.findJointOrThrow(name));
    node_.additionalRootBones.push_back(setting);
  }
  for (const std::string& name : config.excludeBones) {
    KawaiiPhysics::BoneReference ref;
    ref.name = name;
    node_.excludeBones.push_back(ref);
  }
  node_.simulationSpace = KawaiiPhysics::SimulationSpace::ComponentSpace;
  node_.physicsSettings = config.physicsSettings;
  node_.gravity = config.gravity;
  node_.useWorldSpaceGravity = true;
  node_.useDefaultGravityZProjectSetting = false;
  node_.targetFramerate = config.targetFramerate;
  node_.timeScale = config.timeScale;
  node_.sphericalLimits = config.sphericalLimits;
  node_.capsuleLimits = config.capsuleLimits;
  node_.boneConstraints = config.boneConstraints;
  node_.useSharedCollision = false;
  node_.useSimpleWorldCollision = config.useSimpleWorldCollision;
  node_.simpleWorldCollisionGroundCollision = config.groundCollision;
  node_.enableWind = config.enableWind;
  node_.windScale = config.windScale;

  settings_ = KawaiiPhysics::SimulationSettings{};
  settings_.useFixedSubstepping = config.useFixedSubstepping;
  settings_.maxSubsteps = config.maxSubsteps;
  settings_.worldGravity = config.gravity;
  ground_.enabled = config.groundCollision;
  ground_.height = 0;
  ground_.normal = {0, 1, 0};
  groundCollision_ = config.groundCollision;

  services_ = KawaiiPhysics::Services{};
  services_.settings = &settings_;
  services_.groundProvider = &ground_;

  if (!node_.initialize(pose, services_)) {
    error = "failed to initialize KawaiiPhysics::PhysicsNode";
    return false;
  }
  node_.resetDynamics();
  ready_ = true;
  return true;
}

void PhysicsBridge::resetDynamics() {
  if (ready_) node_.resetDynamics();
}

void PhysicsBridge::setGround(bool enabled, double height, const KawaiiPhysics::Vec3& normal) {
  ground_.enabled = enabled;
  ground_.height = height;
  ground_.normal = normal.lengthSquared() > 1e-12 ? normal.normalized() : KawaiiPhysics::Vec3{0, 1, 0};
  groundCollision_ = enabled;
  if (ready_) {
    node_.simpleWorldCollisionGroundCollision = enabled;
  }
}

void PhysicsBridge::setGravity(const KawaiiPhysics::Vec3& gravity) {
  settings_.worldGravity = gravity;
  if (ready_) node_.gravity = gravity;
}

bool PhysicsBridge::step(PoseAdapter& pose,
                         double timeSeconds,
                         double deltaTime,
                         std::vector<KawaiiPhysics::BoneTransform>* outOutputs) {
  if (!ready_) return false;
  KawaiiPhysics::FrameTime frameTime;
  frameTime.deltaTime = deltaTime;
  frameTime.timeSeconds = timeSeconds;
  KawaiiPhysics::ComponentMotion motion;
  KawaiiPhysics::PreUpdateContext preUpdate;
  preUpdate.skeleton = &pose;
  preUpdate.time = frameTime;
  preUpdate.motion = motion;
  preUpdate.services = &services_;
  node_.preUpdate(preUpdate);

  KawaiiPhysics::EvaluationContext evaluation;
  evaluation.skeleton = &pose;
  evaluation.pose = &pose;
  evaluation.time = frameTime;
  evaluation.motion = motion;
  evaluation.services = &services_;
  std::vector<KawaiiPhysics::BoneTransform> outputs;
  const bool ok = node_.evaluate(evaluation, outputs);
  pose.applyComponentOutputs(outputs);
  if (outOutputs != nullptr) {
    *outOutputs = outputs;
  }
  return ok;
}

}  // namespace Momentum::KawaiiBridge
