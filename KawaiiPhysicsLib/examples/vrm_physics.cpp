#include "vrm_physics.h"

#include <KawaiiPhysics/Library/KawaiiPhysicsWindPresetDataAsset.h>

#include <algorithm>
#include <cmath>

namespace demo {
namespace {

using KawaiiPhysics::BoneIndex;
using KawaiiPhysics::Quat;
using KawaiiPhysics::Transform;
using KawaiiPhysics::Vec3;

std::string lowerCopy(std::string_view text) {
    std::string result(text);
    for (char& c : result) {
        if (c >= 'A' && c <= 'Z') {
            c = static_cast<char>(c - 'A' + 'a');
        }
    }
    return result;
}

bool containsSkirt(std::string_view name) {
    return lowerCopy(name).find("skirt") != std::string::npos;
}

Quat axisX(double angle) { return Quat::fromAxisAngle(Vec3::axisX(), angle); }
Quat axisY(double angle) { return Quat::fromAxisAngle(Vec3::axisY(), angle); }
Quat axisZ(double angle) { return Quat::fromAxisAngle(Vec3::axisZ(), angle); }

const char* const kWindPresetNames[] = {"off", "breeze", "strong", "storm"};
const char* const kWindPresetKeys[] = {
    "",
    "KawaiiPhysics.WindPreset.Breeze",
    "KawaiiPhysics.WindPreset.Strong",
    "KawaiiPhysics.WindPreset.Storm",
};

} // namespace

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
    hit.normal = {0.0, 1.0, 0.0};
    return hit;
}

bool VrmPose::init(const VrmCharacter& character) {
    character_ = &character;
    restLocal_.clear();
    restLocal_.reserve(character.bones.size());
    nameToIndex_.clear();
    for (size_t index = 0; index < character.bones.size(); ++index) {
        restLocal_.push_back(character.bones[index].localRest);
        nameToIndex_[character.bones[index].name] = static_cast<BoneIndex>(index);
    }
    resetToRest();
    return !character.bones.empty();
}

void VrmPose::resetToRest() {
    local_ = restLocal_;
    componentDirty_ = true;
}

void VrmPose::applyProceduralAnimation(double timeSeconds) {
    resetToRest();
    if (!character_) {
        return;
    }

    // Two-second sway/walk cycle: hip sway + bob/yaw/roll, alternating leg
    // swing (moves the front/back skirt roots attached to the upper legs),
    // counter-rotating torso and relaxed arms that swing with the step.
    const double omega = 2.0 * KawaiiPhysics::kPi / 2.4;
    const double phase = timeSeconds * omega;
    const double sway = std::sin(phase);
    const double doublePhase = 2.0 * phase;
    const double bob = std::sin(doublePhase);

    const BoneIndex hips = humanoidNode("hips");
    if (hips >= 0) {
        setLocalTranslationOffset(hips, {
            0.035 * sway,
            0.018 * bob - 0.010 * std::sin(doublePhase + 0.7),
            0.018 * std::sin(phase + 1.1),
        });
        const Quat rotation = axisY(0.26 * sway + 0.05 * std::sin(doublePhase)) *
                              axisX(0.04 * std::sin(doublePhase + 0.6)) *
                              axisZ(0.07 * bob);
        setLocalRotationOffset(hips, rotation);
    }

    const BoneIndex leftUpperLeg = humanoidNode("leftUpperLeg");
    const BoneIndex rightUpperLeg = humanoidNode("rightUpperLeg");
    const double legSwing = 0.42 * sway;
    if (leftUpperLeg >= 0) {
        setLocalRotationOffset(leftUpperLeg, axisX(legSwing));
    }
    if (rightUpperLeg >= 0) {
        setLocalRotationOffset(rightUpperLeg, axisX(-legSwing));
    }
    const BoneIndex leftLowerLeg = humanoidNode("leftLowerLeg");
    const BoneIndex rightLowerLeg = humanoidNode("rightLowerLeg");
    if (leftLowerLeg >= 0) {
        setLocalRotationOffset(leftLowerLeg, axisX(-0.24 * std::max(0.0, sway)));
    }
    if (rightLowerLeg >= 0) {
        setLocalRotationOffset(rightLowerLeg, axisX(-0.24 * std::max(0.0, -sway)));
    }

    if (const BoneIndex spine = humanoidNode("spine"); spine >= 0) {
        setLocalRotationOffset(spine, axisY(-0.10 * sway) * axisZ(-0.03 * bob));
    }
    if (const BoneIndex chest = humanoidNode("chest"); chest >= 0) {
        setLocalRotationOffset(chest, axisY(-0.08 * sway) * axisZ(-0.02 * bob));
    }
    if (const BoneIndex upperChest = humanoidNode("upperChest"); upperChest >= 0) {
        setLocalRotationOffset(upperChest, axisY(-0.04 * sway));
    }
    if (const BoneIndex head = humanoidNode("head"); head >= 0) {
        setLocalRotationOffset(head, axisY(-0.04 * sway) * axisX(-0.03 * bob));
    }

    // Relax the T-pose arms downward and add a gentle counter-swing.
    const double armDown = 1.10;
    if (const BoneIndex leftUpperArm = humanoidNode("leftUpperArm"); leftUpperArm >= 0) {
        setLocalRotationOffset(leftUpperArm, axisZ(armDown) * axisX(0.16 * sway));
    }
    if (const BoneIndex rightUpperArm = humanoidNode("rightUpperArm"); rightUpperArm >= 0) {
        setLocalRotationOffset(rightUpperArm, axisZ(-armDown) * axisX(-0.16 * sway));
    }
}

void VrmPose::applyComponentOutputs(const std::vector<KawaiiPhysics::BoneTransform>& outputs) {
    if (!character_) {
        return;
    }
    ensureComponents();
    for (const KawaiiPhysics::BoneTransform& output : outputs) {
        if (output.bone >= 0 && static_cast<size_t>(output.bone) < component_.size()) {
            component_[static_cast<size_t>(output.bone)] = output.transform;
        }
    }
    for (const KawaiiPhysics::BoneTransform& output : outputs) {
        const BoneIndex bone = output.bone;
        if (bone < 0 || static_cast<size_t>(bone) >= local_.size()) {
            continue;
        }
        const BoneIndex parentBone = parent(bone);
        Transform local = output.transform;
        if (parentBone >= 0 && static_cast<size_t>(parentBone) < component_.size()) {
            local = component_[static_cast<size_t>(parentBone)].inverse() * output.transform;
        }
        local.rotation = local.rotation.normalized();
        local_[static_cast<size_t>(bone)] = local;
    }
    componentDirty_ = true;
}

void VrmPose::setLocalRotationOffset(BoneIndex bone, const Quat& offset) {
    if (bone < 0 || static_cast<size_t>(bone) >= local_.size()) {
        return;
    }
    Transform& transform = local_[static_cast<size_t>(bone)];
    transform.rotation = (transform.rotation * offset).normalized();
    componentDirty_ = true;
}

void VrmPose::setLocalTranslationOffset(BoneIndex bone, const Vec3& offset) {
    if (bone < 0 || static_cast<size_t>(bone) >= local_.size()) {
        return;
    }
    local_[static_cast<size_t>(bone)].translation += offset;
    componentDirty_ = true;
}

void VrmPose::ensureComponents() const {
    if (!componentDirty_) {
        return;
    }
    if (!character_) {
        component_.clear();
        componentDirty_ = false;
        return;
    }
    const size_t count = local_.size();
    component_.resize(count);
    std::vector<uint8_t> resolved(count, 0);

    // Resolve each bone by walking up to the root; parent transforms are
    // cached as soon as they are encountered.
    std::vector<BoneIndex> stack;
    stack.reserve(32);
    for (size_t index = 0; index < count; ++index) {
        if (resolved[index]) {
            continue;
        }
        stack.clear();
        BoneIndex current = static_cast<BoneIndex>(index);
        while (current >= 0 && static_cast<size_t>(current) < count &&
               !resolved[static_cast<size_t>(current)]) {
            stack.push_back(current);
            current = parent(current);
        }
        while (!stack.empty()) {
            const BoneIndex bone = stack.back();
            stack.pop_back();
            const size_t boneIndex = static_cast<size_t>(bone);
            const BoneIndex parentBone = parent(bone);
            if (parentBone >= 0 && static_cast<size_t>(parentBone) < count) {
                component_[boneIndex] =
                    component_[static_cast<size_t>(parentBone)] * local_[boneIndex];
            } else {
                component_[boneIndex] = local_[boneIndex];
            }
            component_[boneIndex].rotation = component_[boneIndex].rotation.normalized();
            resolved[boneIndex] = 1;
        }
    }
    componentDirty_ = false;
}

const std::vector<Transform>& VrmPose::componentTransforms() const {
    ensureComponents();
    return component_;
}

int32_t VrmPose::humanoidNode(std::string_view name) const {
    return character_ ? character_->findHumanoidNode(std::string(name)) : -1;
}

int VrmPose::boneCount() const {
    return character_ ? static_cast<int>(character_->bones.size()) : 0;
}

std::string_view VrmPose::boneName(BoneIndex bone) const {
    if (!character_ || bone < 0 || static_cast<size_t>(bone) >= character_->bones.size()) {
        return {};
    }
    return character_->bones[static_cast<size_t>(bone)].name;
}

BoneIndex VrmPose::parent(BoneIndex bone) const {
    if (!character_ || bone < 0 || static_cast<size_t>(bone) >= character_->bones.size()) {
        return KawaiiPhysics::kInvalidBone;
    }
    return character_->bones[static_cast<size_t>(bone)].parentBone;
}

Transform VrmPose::refPoseLocal(BoneIndex bone) const {
    if (!character_ || bone < 0 || static_cast<size_t>(bone) >= character_->bones.size()) {
        return Transform::identity();
    }
    return character_->bones[static_cast<size_t>(bone)].localRest;
}

BoneIndex VrmPose::findBone(std::string_view name) const {
    const auto it = nameToIndex_.find(std::string(name));
    return it == nameToIndex_.end() ? KawaiiPhysics::kInvalidBone : it->second;
}

Transform VrmPose::getLocalSpace(BoneIndex bone) const {
    if (bone < 0 || static_cast<size_t>(bone) >= local_.size()) {
        return Transform::identity();
    }
    return local_[static_cast<size_t>(bone)];
}

void VrmPose::setLocalSpace(BoneIndex bone, const Transform& transform) {
    if (bone < 0 || static_cast<size_t>(bone) >= local_.size()) {
        return;
    }
    local_[static_cast<size_t>(bone)] = transform;
    componentDirty_ = true;
}

Transform VrmPose::getComponentSpace(BoneIndex bone) const {
    ensureComponents();
    if (bone < 0 || static_cast<size_t>(bone) >= component_.size()) {
        return Transform::identity();
    }
    return component_[static_cast<size_t>(bone)];
}

void VrmPose::setComponentSpace(BoneIndex bone, const Transform& transform) {
    if (bone < 0 || static_cast<size_t>(bone) >= local_.size()) {
        return;
    }
    const BoneIndex parentBone = parent(bone);
    Transform local = transform;
    if (parentBone >= 0) {
        local = getComponentSpace(parentBone).inverse() * transform;
    }
    local.rotation = local.rotation.normalized();
    local_[static_cast<size_t>(bone)] = local;
    componentDirty_ = true;
}

bool CharacterPhysics::init(const VrmCharacter& character, VrmPose& pose, std::string& error) {
    ready_ = false;
    chainCount_ = 0;
    chainBoneCount_ = 0;
    error.clear();

    std::vector<BoneIndex> roots;
    for (size_t index = 0; index < character.bones.size(); ++index) {
        const VrmBone& bone = character.bones[index];
        if (!containsSkirt(bone.name)) {
            continue;
        }
        ++chainBoneCount_;
        const BoneIndex parentBone = bone.parentBone;
        const bool parentIsSkirt =
            parentBone >= 0 && static_cast<size_t>(parentBone) < character.bones.size() &&
            containsSkirt(character.bones[static_cast<size_t>(parentBone)].name);
        if (!parentIsSkirt) {
            roots.push_back(static_cast<BoneIndex>(index));
        }
    }
    if (roots.empty()) {
        error = "no skirt/dress bones found in skeleton";
        return false;
    }
    std::sort(roots.begin(), roots.end());

    node_ = KawaiiPhysics::PhysicsNode{};
    node_.rootBone.name = character.bones[static_cast<size_t>(roots.front())].name;
    for (size_t index = 1; index < roots.size(); ++index) {
        KawaiiPhysics::RootBoneSetting setting;
        setting.rootBone.name = character.bones[static_cast<size_t>(roots[index])].name;
        node_.additionalRootBones.push_back(setting);
    }
    node_.simulationSpace = KawaiiPhysics::SimulationSpace::ComponentSpace;
    node_.gravity = {0.0, -9.8, 0.0};
    node_.useWorldSpaceGravity = true;
    node_.useDefaultGravityZProjectSetting = false;
    node_.targetFramerate = 60;
    node_.timeScale = 1.0f;

    // Coordinate mapping from VRM/glTF (meters, Y-up, -Z forward) to core
    // limits: driving-bone offsets are authored in the driving bone's local
    // frame. Capsule limits have their long axis along local Z, so rotate Z
    // onto local Y/up to align leg capsules with the VRM legs.
    const auto boneNameForHumanoid = [&character](std::string_view humanoidName) -> std::string {
        const int32_t nodeIndex = character.findHumanoidNode(std::string(humanoidName));
        if (nodeIndex >= 0 && static_cast<size_t>(nodeIndex) < character.bones.size()) {
            return character.bones[static_cast<size_t>(nodeIndex)].name;
        }
        return {};
    };
    const Quat capsuleUpAxis = Quat::fromAxisAngle(Vec3::axisX(), -KawaiiPhysics::kPi * 0.5);
    auto addCapsule = [&](const std::string& drivingBone, const Vec3& offsetLocation,
                          float radius, float length) {
        if (drivingBone.empty()) {
            return;
        }
        KawaiiPhysics::CapsuleLimit capsule;
        capsule.drivingBone.name = drivingBone;
        capsule.offsetLocation = offsetLocation;
        capsule.offsetRotation = capsuleUpAxis;
        capsule.radius = radius;
        capsule.length = length;
        capsule.sourceType = KawaiiPhysics::CollisionSourceType::AnimNode;
        node_.capsuleLimits.push_back(capsule);
    };
    const std::string hipsName = boneNameForHumanoid("hips");
    if (!hipsName.empty()) {
        KawaiiPhysics::SphericalLimit pelvis;
        pelvis.drivingBone.name = hipsName;
        pelvis.offsetLocation = {0.0, 0.0, 0.0};
        pelvis.radius = 0.125f;
        pelvis.limitType = KawaiiPhysics::SphericalLimitType::Outer;
        pelvis.sourceType = KawaiiPhysics::CollisionSourceType::AnimNode;
        node_.sphericalLimits.push_back(pelvis);
    }
    addCapsule(boneNameForHumanoid("leftUpperLeg"), {0.0, -0.185, 0.0}, 0.075f, 0.34f);
    addCapsule(boneNameForHumanoid("rightUpperLeg"), {0.0, -0.185, 0.0}, 0.075f, 0.34f);
    addCapsule(boneNameForHumanoid("leftLowerLeg"), {0.0, -0.20, 0.0}, 0.055f, 0.34f);
    addCapsule(boneNameForHumanoid("rightLowerLeg"), {0.0, -0.20, 0.0}, 0.055f, 0.34f);

    // Keep the hem ring coherent: distance constraints between neighboring
    // skirt chains at the mid and terminal bones. Chain order is derived from
    // the rest-pose root positions around the hips (front/right/back/left).
    const auto rootOfSkirtBone = [&character](BoneIndex bone) -> BoneIndex {
        BoneIndex current = bone;
        while (current >= 0 && static_cast<size_t>(current) < character.bones.size() &&
               containsSkirt(character.bones[static_cast<size_t>(current)].name)) {
            const BoneIndex parent = character.bones[static_cast<size_t>(current)].parentBone;
            if (parent < 0 || static_cast<size_t>(parent) >= character.bones.size() ||
                !containsSkirt(character.bones[static_cast<size_t>(parent)].name)) {
                return current;
            }
            current = parent;
        }
        return KawaiiPhysics::kInvalidBone;
    };
    Vec3 ringCenter{};
    if (const int32_t hipsNode = character.findHumanoidNode("hips");
        hipsNode >= 0 && static_cast<size_t>(hipsNode) < character.bones.size()) {
        ringCenter = character.bones[static_cast<size_t>(hipsNode)].componentRest.translation;
    }
    std::vector<BoneIndex> ringRoots = roots;
    std::sort(ringRoots.begin(), ringRoots.end(), [&](BoneIndex a, BoneIndex b) {
        const Vec3 pa = character.bones[static_cast<size_t>(a)].componentRest.translation - ringCenter;
        const Vec3 pb = character.bones[static_cast<size_t>(b)].componentRest.translation - ringCenter;
        const double aa = std::atan2(pa.z, pa.x);
        const double ab = std::atan2(pb.z, pb.x);
        return aa < ab;
    });
    if (ringRoots.size() >= 2) {
        std::vector<std::string> midNames(ringRoots.size());
        std::vector<std::string> endNames(ringRoots.size());
        for (size_t ringIndex = 0; ringIndex < ringRoots.size(); ++ringIndex) {
            const BoneIndex root = ringRoots[ringIndex];
            for (size_t boneIndex = 0; boneIndex < character.bones.size(); ++boneIndex) {
                const VrmBone& bone = character.bones[boneIndex];
                if (!containsSkirt(bone.name) ||
                    rootOfSkirtBone(static_cast<BoneIndex>(boneIndex)) != root) {
                    continue;
                }
                if (bone.name.size() >= 4 &&
                    bone.name.compare(bone.name.size() - 4, 4, "_end") == 0) {
                    endNames[ringIndex] = bone.name;
                } else if (!bone.name.empty() && bone.name.back() == '2') {
                    midNames[ringIndex] = bone.name;
                }
            }
        }
        const size_t count = ringRoots.size();
        for (size_t ringIndex = 0; ringIndex < count; ++ringIndex) {
            const size_t next = (ringIndex + 1) % count;
            if (!midNames[ringIndex].empty() && !midNames[next].empty()) {
                KawaiiPhysics::ModifyBoneConstraint constraint;
                constraint.bone1.name = midNames[ringIndex];
                constraint.bone2.name = midNames[next];
                constraint.complianceType = KawaiiPhysics::ComplianceType::Leather;
                node_.boneConstraints.push_back(constraint);
            }
            if (!endNames[ringIndex].empty() && !endNames[next].empty()) {
                KawaiiPhysics::ModifyBoneConstraint constraint;
                constraint.bone1.name = endNames[ringIndex];
                constraint.bone2.name = endNames[next];
                constraint.complianceType = KawaiiPhysics::ComplianceType::Leather;
                node_.boneConstraints.push_back(constraint);
            }
        }
    }

    settings_ = KawaiiPhysics::SimulationSettings{};
    settings_.useFixedSubstepping = true;
    settings_.maxSubsteps = 4;
    settings_.worldGravity = {0.0, -9.8, 0.0};
    groundProvider_.enabled = true;
    groundProvider_.height = 0.0;
    services_ = KawaiiPhysics::Services{};
    services_.settings = &settings_;
    services_.groundProvider = &groundProvider_;
    node_.useSimpleWorldCollision = true;
    node_.simpleWorldCollisionGroundCollision = true;

    auto wind = std::make_unique<KawaiiPhysics::ExternalForceProceduralWind>();
    wind->windDirection = {1.0, 0.05, -0.35};
    wind->seed = 17;
    wind->enabled = false;
    proceduralWind_ = wind.get();
    node_.addExternalForce(std::move(wind));
    windPresetIndex_ = 0;
    windPresetName_ = "off";

    KawaiiPhysics::PhysicsSettings& physics = node_.physicsSettings;
    physics.damping = 0.12f;
    physics.stiffness = 0.10f;
    physics.worldDampingLocation = 0.85f;
    physics.worldDampingRotation = 0.85f;
    physics.radius = 0.02f; // meters (2 cm) for later collision volumes
    physics.limitAngleMode = KawaiiPhysics::LimitAngleMode::Cone;
    physics.limitAngle = 45.0f;

    if (!node_.initialize(pose, services_)) {
        error = "failed to initialize skirt physics node";
        return false;
    }
    chainCount_ = roots.size();
    ready_ = true;
    return true;
}

bool CharacterPhysics::setWindPreset(std::string_view presetName) {
    if (!proceduralWind_) {
        return false;
    }
    std::string name = lowerCopy(presetName);
    int presetIndex = -1;
    for (int index = 0; index < 4; ++index) {
        if (name == kWindPresetNames[index]) {
            presetIndex = index;
            break;
        }
    }
    if (presetIndex < 0) {
        return false;
    }
    KawaiiPhysics::ProceduralWindDynamicParams params;
    if (presetIndex > 0) {
        if (!KawaiiPhysics::WindPresetLibrary::resolvePresetParamsByKey(
                nullptr, kWindPresetKeys[presetIndex], params)) {
            return false;
        }
        // Preset forces are authored in upstream-scale units; the demo runs in
        // VRM meters. Scale force magnitudes so Breeze is gentle, Strong/Storm
        // progressively saturate the cone limit instead of all clipping at it.
        constexpr float kMeterWindScale = 0.03f;
        params.constantForce *= kMeterWindScale;
        params.swayForce *= kMeterWindScale;
        params.rippleForce *= kMeterWindScale;
        params.randomForce *= kMeterWindScale;
    }
    params.overrideIsEnabled = true;
    params.isEnabled = presetIndex > 0;
    // Apply directly: PhysicsNode skips preApply() for disabled forces, so a
    // queued toggle from off->on would never be consumed by preApply().
    proceduralWind_->applyDynamicParams(params);
    windPresetIndex_ = presetIndex;
    windPresetName_ = name;
    return true;
}

void CharacterPhysics::cycleWindPreset() {
    const int next = (windPresetIndex_ + 1) % 4;
    setWindPreset(kWindPresetNames[next]);
}

void CharacterPhysics::triggerGust(float strength) {
    if (proceduralWind_) {
        proceduralWind_->requestGust(strength, 0.25f, 0.8f, 0.4f, false);
    }
}

void CharacterPhysics::setGroundEnabled(bool enabled) {
    groundProvider_.enabled = enabled;
}

void CharacterPhysics::step(VrmPose& pose, double timeSeconds, double deltaTime) {
    if (!ready_) {
        return;
    }
    // 1) Procedural animation pose.
    pose.applyProceduralAnimation(timeSeconds);
    // 2-3) Physics step and output application.
    stepPosed(pose, timeSeconds, deltaTime);
}

void CharacterPhysics::stepPosed(VrmPose& pose, double timeSeconds, double deltaTime) {
    if (!ready_) {
        return;
    }
    // 2) Physics step.
    KawaiiPhysics::FrameTime frameTime;
    frameTime.deltaTime = deltaTime;
    frameTime.timeSeconds = timeSeconds;
    KawaiiPhysics::ComponentMotion motion; // component/world stay identity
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
    node_.evaluate(evaluation, outputs);

    // 3) Apply physics component-space outputs for final skin matrices.
    pose.applyComponentOutputs(outputs);
}

} // namespace demo
