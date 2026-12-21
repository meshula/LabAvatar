#include <LabAvatar/ReconciledPose.h>

#include <MomentumLib/Common/Checks.h>

#include <cmath>
#include <string>

namespace LabAvatar {

KawaiiPhysics::Vec3 toKawaii(const Momentum::Vec3& value) {
  return {value.x, value.y, value.z};
}

KawaiiPhysics::Quat toKawaii(const Momentum::Quat& value) {
  return {value.x, value.y, value.z, value.w};
}

KawaiiPhysics::Transform toKawaii(const Momentum::Transform& value) {
  KawaiiPhysics::Transform out;
  out.translation = toKawaii(value.translation);
  out.rotation = toKawaii(value.rotation);
  out.scale = {value.scale, value.scale, value.scale};
  return out;
}

Momentum::Vec3 fromKawaii(const KawaiiPhysics::Vec3& value) {
  return {value.x, value.y, value.z};
}

Momentum::Quat fromKawaii(const KawaiiPhysics::Quat& value) {
  return Momentum::Quat{value.x, value.y, value.z, value.w}.normalized();
}

Momentum::Transform fromKawaii(const KawaiiPhysics::Transform& value) {
  Momentum::Transform out;
  out.translation = fromKawaii(value.translation);
  out.rotation = fromKawaii(value.rotation);
  out.scale = (value.scale.x + value.scale.y + value.scale.z) / Momentum::Scalar(3);
  if (std::abs(out.scale) <= Momentum::kEpsilon) out.scale = 1;
  return out;
}

bool ReconciledPose::init(const RigModel& model) {
  model_ = &model;
  nameToIndex_.clear();
  const int n = model.boneCount();
  baseLocal_ = model.restLocal();
  baseComponent_ = model.restComponent();
  liveComponent_ = baseComponent_;
  momentumComponentByBone_ = baseComponent_;
  for (int i = 0; i < n; ++i) {
    nameToIndex_[model.boneInfo()[static_cast<size_t>(i)].name] = i;
  }
  rejectedOutputCount_ = 0;
  return n > 0;
}

void ReconciledPose::reset() {
  if (model_ == nullptr) return;
  baseLocal_ = model_->restLocal();
  baseComponent_ = model_->restComponent();
  liveComponent_ = baseComponent_;
  momentumComponentByBone_ = baseComponent_;
  rejectedOutputCount_ = 0;
}

void ReconciledPose::recomputeBaseComponents() {
  if (model_ == nullptr) return;
  const int n = model_->boneCount();
  const auto& info = model_->boneInfo();
  for (int i = 0; i < n; ++i) {
    const BoneInfo& bone = info[static_cast<size_t>(i)];
    if (bone.category == BoneCategory::AccessoryRoot ||
        bone.category == BoneCategory::AccessorySimulated) {
      continue;
    }
    baseComponent_[static_cast<size_t>(i)] =
        bone.parent < 0 ? baseLocal_[static_cast<size_t>(i)]
                        : baseComponent_[static_cast<size_t>(bone.parent)] *
                              baseLocal_[static_cast<size_t>(i)];
    baseComponent_[static_cast<size_t>(i)].rotation =
        baseComponent_[static_cast<size_t>(i)].rotation.normalized();
  }
  // Explicitly drive each accessory chain root from its Momentum driver bone, then build the
  // accessory rest chain below it. Accessory nodes are not in the Momentum skeleton.
  for (const AccessoryChain& chain : model_->chains()) {
    const Momentum::Transform& driverComponent =
        momentumComponentByBone_[static_cast<size_t>(chain.driverBone)];
    baseComponent_[static_cast<size_t>(chain.rootBone)] =
        driverComponent * chain.rootRestRelative;
    baseComponent_[static_cast<size_t>(chain.rootBone)].rotation =
        baseComponent_[static_cast<size_t>(chain.rootBone)].rotation.normalized();
    for (size_t index = 1; index < chain.nodes.size(); ++index) {
      const int node = chain.nodes[index];
      const BoneInfo& bone = info[static_cast<size_t>(node)];
      const int parent = bone.parent;
      baseComponent_[static_cast<size_t>(node)] =
          parent >= 0 ? baseComponent_[static_cast<size_t>(parent)] *
                            baseLocal_[static_cast<size_t>(node)]
                      : baseLocal_[static_cast<size_t>(node)];
      baseComponent_[static_cast<size_t>(node)].rotation =
          baseComponent_[static_cast<size_t>(node)].rotation.normalized();
    }
  }
}

void ReconciledPose::applyMomentumState(const RigModel& model, const Momentum::SkeletonState& state) {
  if (model_ == nullptr || model_ != &model) {
    init(model);
  }
  const auto& info = model.boneInfo();
  for (size_t i = 0; i < info.size(); ++i) {
    const BoneInfo& bone = info[i];
    if (bone.category == BoneCategory::AccessoryRoot ||
        bone.category == BoneCategory::AccessorySimulated) {
      continue;
    }
    MOMENTUM_VALID_ARGUMENT(bone.momentumJoint >= 0 &&
                                static_cast<size_t>(bone.momentumJoint) <
                                    state.jointStates.size(),
                            "Momentum joint index out of range for bone '", bone.name, "'");
    const Momentum::JointState& jointState =
        state.jointStates[static_cast<size_t>(bone.momentumJoint)];
    baseLocal_[i] = jointState.localTransform;
    baseLocal_[i].rotation = baseLocal_[i].rotation.normalized();
    momentumComponentByBone_[i] = jointState.transform;
    momentumComponentByBone_[i].rotation = momentumComponentByBone_[i].rotation.normalized();
  }
  recomputeBaseComponents();
  liveComponent_ = baseComponent_;
  rejectedOutputCount_ = 0;
}

void ReconciledPose::setLiveFromBase() { liveComponent_ = baseComponent_; }

void ReconciledPose::applyAccessoryOutputs(
    const RigModel& model, const std::vector<KawaiiPhysics::BoneTransform>& outputs) {
  if (model_ == nullptr || model_ != &model) init(model);
  const auto& info = model.boneInfo();
  for (const KawaiiPhysics::BoneTransform& output : outputs) {
    if (output.bone < 0 || static_cast<size_t>(output.bone) >= info.size()) {
      ++rejectedOutputCount_;
      continue;
    }
    const BoneInfo& bone = info[static_cast<size_t>(output.bone)];
    if (bone.category != BoneCategory::AccessorySimulated || bone.chainId < 0) {
      // Never allow Kawaii outputs to overwrite anatomical, rigid, structural or driven roots.
      ++rejectedOutputCount_;
      continue;
    }
    Momentum::Transform transform = fromKawaii(output.transform);
    if (!transform.allFinite()) {
      ++rejectedOutputCount_;
      continue;
    }
    liveComponent_[static_cast<size_t>(output.bone)] = transform;
  }
}

int ReconciledPose::boneCount() const {
  return model_ != nullptr ? model_->boneCount() : 0;
}

std::string_view ReconciledPose::boneName(KawaiiPhysics::BoneIndex bone) const {
  if (model_ == nullptr || bone < 0 || bone >= model_->boneCount()) return {};
  return model_->boneInfo()[static_cast<size_t>(bone)].name;
}

KawaiiPhysics::BoneIndex ReconciledPose::parent(KawaiiPhysics::BoneIndex bone) const {
  if (model_ == nullptr || bone < 0 || bone >= model_->boneCount()) {
    return KawaiiPhysics::kInvalidBone;
  }
  const int parentBone = model_->boneInfo()[static_cast<size_t>(bone)].parent;
  return parentBone < 0 ? KawaiiPhysics::kInvalidBone : parentBone;
}

KawaiiPhysics::Transform ReconciledPose::refPoseLocal(KawaiiPhysics::BoneIndex bone) const {
  if (model_ == nullptr || bone < 0 || bone >= model_->boneCount()) {
    return KawaiiPhysics::Transform::identity();
  }
  return toKawaii(model_->restLocal()[static_cast<size_t>(bone)]);
}

KawaiiPhysics::BoneIndex ReconciledPose::findBone(std::string_view name) const {
  const auto it = nameToIndex_.find(std::string(name));
  return it == nameToIndex_.end() ? KawaiiPhysics::kInvalidBone : it->second;
}

KawaiiPhysics::Transform ReconciledPose::getLocalSpace(KawaiiPhysics::BoneIndex bone) const {
  if (bone < 0 || static_cast<size_t>(bone) >= baseLocal_.size()) {
    return KawaiiPhysics::Transform::identity();
  }
  return toKawaii(baseLocal_[static_cast<size_t>(bone)]);
}

void ReconciledPose::setLocalSpace(KawaiiPhysics::BoneIndex bone,
                                   const KawaiiPhysics::Transform& transform) {
  if (bone < 0 || static_cast<size_t>(bone) >= baseLocal_.size()) return;
  baseLocal_[static_cast<size_t>(bone)] = fromKawaii(transform);
  recomputeBaseComponents();
}

KawaiiPhysics::Transform ReconciledPose::getComponentSpace(KawaiiPhysics::BoneIndex bone) const {
  if (bone < 0 || static_cast<size_t>(bone) >= baseComponent_.size()) {
    return KawaiiPhysics::Transform::identity();
  }
  return toKawaii(baseComponent_[static_cast<size_t>(bone)]);
}

void ReconciledPose::setComponentSpace(KawaiiPhysics::BoneIndex bone,
                                       const KawaiiPhysics::Transform& transform) {
  if (bone < 0 || static_cast<size_t>(bone) >= baseLocal_.size()) return;
  const Momentum::Transform component = fromKawaii(transform);
  const KawaiiPhysics::BoneIndex parentBone = parent(bone);
  Momentum::Transform local = component;
  if (parentBone >= 0) {
    local = baseComponent_[static_cast<size_t>(parentBone)].inverse() * component;
  }
  local.rotation = local.rotation.normalized();
  baseLocal_[static_cast<size_t>(bone)] = local;
  recomputeBaseComponents();
}

}  // namespace LabAvatar
