#include <LabAvatar/AccessoryPhysics.h>

#include <MomentumLib/Common/Checks.h>

#include <KawaiiPhysics/Integration/Evaluation.h>
#include <KawaiiPhysics/Integration/Ground.h>
#include <KawaiiPhysics/Library/AnimNode_KawaiiPhysics.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsExternalForce_ProceduralWind.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsWindPresetDataAsset.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <utility>

namespace LabAvatar {

namespace {

class FlatGround final : public KawaiiPhysics::GroundProvider {
 public:
  bool enabled = true;
  double height = 0;
  KawaiiPhysics::Vec3 normal{0, 1, 0};

  KawaiiPhysics::GroundHit sampleGround(
      uint64_t queryingEntity, const KawaiiPhysics::Transform& componentToWorld) const override {
    (void)queryingEntity;
    (void)componentToWorld;
    KawaiiPhysics::GroundHit hit;
    if (!enabled) return hit;
    hit.hit = true;
    hit.noGround = false;
    hit.location = {0.0, height, 0.0};
    hit.normal = normal;
    return hit;
  }
};

KawaiiPhysics::PhysicsSettings profileFor(AccessoryGroup group) {
  KawaiiPhysics::PhysicsSettings settings;
  settings.worldDampingLocation = 0.85f;
  settings.worldDampingRotation = 0.85f;
  settings.radius = 0.015f;
  settings.limitAngleMode = KawaiiPhysics::LimitAngleMode::Cone;
  switch (group) {
    case AccessoryGroup::Hair:
      settings.damping = 0.25f;
      settings.stiffness = 0.35f;
      settings.radius = 0.015f;
      settings.limitAngle = 35.0f;
      break;
    case AccessoryGroup::Skirt:
      settings.damping = 0.18f;
      settings.stiffness = 0.12f;
      settings.radius = 0.015f;
      settings.limitAngle = 45.0f;
      break;
    case AccessoryGroup::Sleeve:
    case AccessoryGroup::Bust:
      settings.damping = 0.20f;
      settings.stiffness = 0.30f;
      settings.radius = 0.010f;
      settings.limitAngle = 30.0f;
      break;
    default:
      settings.damping = 0.20f;
      settings.stiffness = 0.20f;
      settings.radius = 0.015f;
      settings.limitAngle = 40.0f;
      break;
  }
  return settings;
}

const char* groupKey(AccessoryGroup group) { return toString(group); }

}  // namespace

struct AccessoryPhysics::Impl {
  struct GroupNode {
    AccessoryGroup group = AccessoryGroup::Other;
    std::vector<int> chainIds;
    std::vector<int> rootBones;
    int simulatedBones = 0;
    KawaiiPhysics::PhysicsNode node;
    KawaiiPhysics::ExternalForceProceduralWind* windForce = nullptr;
  };

  KawaiiPhysics::SimulationSettings settings;
  KawaiiPhysics::Services services;
  FlatGround ground;
  std::vector<std::unique_ptr<GroupNode>> groups;
  bool ready = false;
  bool groundEnabled = true;
  double groundHeight = 0;
  double windStrength = 0.0;
  Momentum::Vec3 gravity{0, -9.8, 0};
  Momentum::Vec3 groundNormal{0, 1, 0};

  static void applyWindParams(GroupNode& group, double strength);
};

void AccessoryPhysics::Impl::applyWindParams(GroupNode& group, double strengthIn) {
  if (group.windForce == nullptr) return;
  const double strength = std::clamp(strengthIn, 0.0, 1.0);
  KawaiiPhysics::ProceduralWindDynamicParams params;
  params.overrideIsEnabled = true;
  params.isEnabled = strength > 0.0;
  if (strength > 0.0) {
    KawaiiPhysics::WindPresetLibrary::resolvePresetParamsByKey(
        nullptr, "KawaiiPhysics.WindPreset.Strong", params);
    // Presets are authored in upstream-scale units; VRM meters use a 0.10 scale
    // (Kawaii demo's 0.03 scale is very subtle on hair with VRM drag damping):
    // strength=1 is "Strong" and ~0.25 is a gentle breeze.
    const float scale = 0.10f * static_cast<float>(strength);
    params.constantForce *= scale;
    params.swayForce *= scale;
    params.rippleForce *= scale;
    params.randomForce *= scale;
    params.overrideIsEnabled = true;
    params.isEnabled = true;
  }
  group.windForce->applyDynamicParams(params);
  group.windForce->enabled = strength > 0.0;
}

AccessoryPhysics::AccessoryPhysics() : impl_(std::make_unique<Impl>()) {}
AccessoryPhysics::~AccessoryPhysics() = default;

bool AccessoryPhysics::initialize(const RigModel& model,
                                  ReconciledPose& pose,
                                  std::string& error) {
  error.clear();
  impl_->ready = false;
  impl_->groups.clear();
  if (model.boneCount() == 0 || model.chains().empty()) {
    error = "rig model has no accessory chains to simulate";
    return false;
  }

  impl_->settings = KawaiiPhysics::SimulationSettings{};
  impl_->settings.useFixedSubstepping = true;
  impl_->settings.maxSubsteps = 4;
  impl_->settings.worldGravity = toKawaii(impl_->gravity);
  impl_->ground.enabled = impl_->groundEnabled;
  impl_->ground.height = impl_->groundHeight;
  impl_->ground.normal = toKawaii(impl_->groundNormal);
  impl_->services = KawaiiPhysics::Services{};
  impl_->services.settings = &impl_->settings;
  impl_->services.groundProvider = &impl_->ground;

  std::map<int, std::vector<const AccessoryChain*>> byGroup;
  for (const AccessoryChain& chain : model.chains()) {
    byGroup[static_cast<int>(chain.group)].push_back(&chain);
  }

  for (const auto& entry : byGroup) {
    auto groupNode = std::make_unique<Impl::GroupNode>();
    groupNode->group = static_cast<AccessoryGroup>(entry.first);
    const AccessoryGroup group = groupNode->group;
    for (const AccessoryChain* chain : entry.second) {
      groupNode->chainIds.push_back(chain->id);
      groupNode->rootBones.push_back(chain->rootBone);
      groupNode->simulatedBones += std::max(0, static_cast<int>(chain->nodes.size()) - 1);
    }
    const std::vector<int>& roots = groupNode->rootBones;
    const auto& info = model.boneInfo();
    auto setReference = [&](KawaiiPhysics::BoneReference& ref, int bone, const char* role) -> bool {
      if (bone < 0 || static_cast<size_t>(bone) >= info.size()) {
        error = std::string("invalid ") + role + " bone index";
        return false;
      }
      if (info[static_cast<size_t>(bone)].category != BoneCategory::AccessoryRoot) {
        error = std::string(role) + " '" + info[static_cast<size_t>(bone)].name +
                "' is not an accessory root";
        return false;
      }
      ref.name = info[static_cast<size_t>(bone)].name;
      ref.index = bone;
      return true;
    };
    if (roots.empty() || !setReference(groupNode->node.rootBone, roots.front(), "root")) {
      if (error.empty()) error = "empty accessory group";
      return false;
    }
    for (size_t i = 1; i < roots.size(); ++i) {
      KawaiiPhysics::RootBoneSetting setting;
      if (!setReference(setting.rootBone, roots[i], "additional root")) return false;
      groupNode->node.additionalRootBones.push_back(std::move(setting));
    }
    groupNode->node.simulationSpace = KawaiiPhysics::SimulationSpace::ComponentSpace;
    groupNode->node.gravity = toKawaii(impl_->gravity);
    groupNode->node.useWorldSpaceGravity = true;
    groupNode->node.useDefaultGravityZProjectSetting = false;
    groupNode->node.targetFramerate = 60;
    groupNode->node.timeScale = 1.0f;
    groupNode->node.physicsSettings = profileFor(group);
    groupNode->node.useSimpleWorldCollision = true;
    groupNode->node.simpleWorldCollisionGroundCollision = impl_->groundEnabled;
    groupNode->node.useSharedCollision = false;
    groupNode->node.enableWind = false;

    auto windForce = std::make_unique<KawaiiPhysics::ExternalForceProceduralWind>();
    windForce->windDirection = KawaiiPhysics::Vec3{1.0, 0.05, -0.35};
    windForce->seed = 17;
    windForce->enabled = false;
    groupNode->windForce = windForce.get();
    groupNode->node.addExternalForce(std::move(windForce));

    if (!groupNode->node.initialize(pose, impl_->services)) {
      error = std::string("KawaiiPhysics::PhysicsNode initialize failed for accessory group ") +
              groupKey(group);
      return false;
    }
    impl_->groups.push_back(std::move(groupNode));
  }
  impl_->ready = true;
  setWindStrength(impl_->windStrength);
  return true;
}

void AccessoryPhysics::reset() {
  for (auto& group : impl_->groups) {
    if (!group) continue;
    if (group->windForce != nullptr) {
      group->windForce->resetRuntimeState();
      Impl::applyWindParams(*group, impl_->windStrength);
    }
    group->node.resetDynamics();
  }
}

void AccessoryPhysics::setGroupStiffness(AccessoryGroup group, double stiffness) {
  const float value = static_cast<float>(std::clamp(stiffness, 0.0, 1.0));
  for (auto& entry : impl_->groups) {
    if (entry && entry->group == group) entry->node.physicsSettings.stiffness = value;
  }
}

void AccessoryPhysics::setGroupDamping(AccessoryGroup group, double damping) {
  const float value = static_cast<float>(std::clamp(damping, 0.0, 1.0));
  for (auto& entry : impl_->groups) {
    if (entry && entry->group == group) entry->node.physicsSettings.damping = value;
  }
}

void AccessoryPhysics::setGroupRadius(AccessoryGroup group, double radius) {
  if (!(radius > 0.0) || !std::isfinite(radius)) return;
  const float value = static_cast<float>(std::clamp(radius, 0.001, 0.2));
  for (auto& entry : impl_->groups) {
    if (entry && entry->group == group) entry->node.physicsSettings.radius = value;
  }
}

void AccessoryPhysics::setWindStrength(double strength) {
  impl_->windStrength = std::isfinite(strength) ? std::clamp(strength, 0.0, 1.0) : 0.0;
  for (auto& entry : impl_->groups) {
    if (entry) Impl::applyWindParams(*entry, impl_->windStrength);
  }
}

double AccessoryPhysics::windStrength() const { return impl_->windStrength; }

void AccessoryPhysics::setGround(bool enabled, double height, const Momentum::Vec3& normal) {
  impl_->groundEnabled = enabled;
  impl_->groundHeight = height;
  impl_->groundNormal = normal.norm() > Momentum::kEpsilon ? normal.normalized()
                                                           : Momentum::Vec3{0, 1, 0};
  impl_->ground.enabled = enabled;
  impl_->ground.height = height;
  impl_->ground.normal = toKawaii(impl_->groundNormal);
  for (auto& group : impl_->groups) {
    if (group) {
      group->node.simpleWorldCollisionGroundCollision = enabled;
    }
  }
}

void AccessoryPhysics::setGravity(const Momentum::Vec3& gravity) {
  impl_->gravity = gravity;
  impl_->settings.worldGravity = toKawaii(gravity);
  for (auto& group : impl_->groups) {
    if (group) group->node.gravity = toKawaii(gravity);
  }
}

bool AccessoryPhysics::step(const RigModel& model,
                            ReconciledPose& pose,
                            double timeSeconds,
                            double deltaTime,
                            std::vector<KawaiiPhysics::BoneTransform>* outOutputs,
                            const KawaiiPhysics::ComponentMotion* motion) {
  if (!impl_->ready) return false;
  KawaiiPhysics::FrameTime frameTime;
  frameTime.deltaTime = deltaTime;
  frameTime.timeSeconds = timeSeconds;
  const KawaiiPhysics::ComponentMotion identityMotion;
  const KawaiiPhysics::ComponentMotion& frameMotion = motion != nullptr ? *motion : identityMotion;
  const auto& info = model.boneInfo();
  std::vector<KawaiiPhysics::BoneTransform> filteredOutputs;
  bool ok = true;
  for (auto& group : impl_->groups) {
    if (!group) continue;
    KawaiiPhysics::PreUpdateContext preUpdate;
    preUpdate.skeleton = &pose;
    preUpdate.time = frameTime;
    preUpdate.motion = frameMotion;
    preUpdate.services = &impl_->services;
    group->node.preUpdate(preUpdate);

    KawaiiPhysics::EvaluationContext evaluation;
    evaluation.skeleton = &pose;
    evaluation.pose = &pose;
    evaluation.time = frameTime;
    evaluation.motion = frameMotion;
    evaluation.services = &impl_->services;
    std::vector<KawaiiPhysics::BoneTransform> outputs;
    const bool groupOk = group->node.evaluate(evaluation, outputs);
    ok = ok && groupOk;
    for (const KawaiiPhysics::BoneTransform& output : outputs) {
      if (output.bone < 0 || static_cast<size_t>(output.bone) >= info.size()) continue;
      const BoneInfo& bone = info[static_cast<size_t>(output.bone)];
      // Roots are driven kinematically by Momentum; accept only accessory simulated descendants.
      if (bone.category != BoneCategory::AccessorySimulated) continue;
      filteredOutputs.push_back(output);
    }
  }
  pose.setLiveFromBase();
  pose.applyAccessoryOutputs(model, filteredOutputs);
  if (outOutputs != nullptr) {
    *outOutputs = std::move(filteredOutputs);
  }
  return ok;
}

bool AccessoryPhysics::isReady() const { return impl_->ready; }

std::vector<AccessoryPhysics::GroupSummary> AccessoryPhysics::groupSummaries() const {
  std::vector<GroupSummary> result;
  for (const auto& group : impl_->groups) {
    if (!group) continue;
    GroupSummary summary;
    summary.group = group->group;
    summary.chainCount = static_cast<int>(group->chainIds.size());
    summary.simulatedBones = group->simulatedBones;
    summary.roots = static_cast<int>(group->rootBones.size());
    summary.stiffness = group->node.physicsSettings.stiffness;
    summary.damping = group->node.physicsSettings.damping;
    summary.radius = group->node.physicsSettings.radius;
    summary.limitAngle = group->node.physicsSettings.limitAngle;
    result.push_back(summary);
  }
  return result;
}

}  // namespace LabAvatar
