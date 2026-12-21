#pragma once

#include "vrm_character.h"

#include <KawaiiPhysics/Integration/Evaluation.h>
#include <KawaiiPhysics/Integration/Ground.h>
#include <KawaiiPhysics/Integration/Pose.h>
#include <KawaiiPhysics/Integration/Skeleton.h>
#include <KawaiiPhysics/Library/AnimNode_KawaiiPhysics.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsExternalForce_ProceduralWind.h>

#include <cstdint>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace demo {

// Adapter exposing the loaded VRM skeleton to KawaiiPhysics. Local transforms
// are stored in VRM/glTF space (meters, Y-up, character facing -Z); physics is
// configured in the same units by CharacterPhysics. Component transforms are
// recomputed lazily from the local pose.
class VrmPose final : public KawaiiPhysics::SkeletonView, public KawaiiPhysics::PoseBuffer {
public:
    bool init(const VrmCharacter& character);

    void resetToRest();
    void applyProceduralAnimation(double timeSeconds);
    void applyComponentOutputs(const std::vector<KawaiiPhysics::BoneTransform>& outputs);

    const std::vector<KawaiiPhysics::Transform>& componentTransforms() const;
    int32_t humanoidNode(std::string_view name) const;

    // SkeletonView
    int boneCount() const override;
    std::string_view boneName(KawaiiPhysics::BoneIndex bone) const override;
    KawaiiPhysics::BoneIndex parent(KawaiiPhysics::BoneIndex bone) const override;
    KawaiiPhysics::Transform refPoseLocal(KawaiiPhysics::BoneIndex bone) const override;
    KawaiiPhysics::BoneIndex findBone(std::string_view name) const override;

    // PoseBuffer
    KawaiiPhysics::Transform getLocalSpace(KawaiiPhysics::BoneIndex bone) const override;
    void setLocalSpace(KawaiiPhysics::BoneIndex bone, const KawaiiPhysics::Transform& transform) override;
    KawaiiPhysics::Transform getComponentSpace(KawaiiPhysics::BoneIndex bone) const override;
    void setComponentSpace(KawaiiPhysics::BoneIndex bone, const KawaiiPhysics::Transform& transform) override;

private:
    void ensureComponents() const;
    void setLocalRotationOffset(KawaiiPhysics::BoneIndex bone, const KawaiiPhysics::Quat& offset);
    void setLocalTranslationOffset(KawaiiPhysics::BoneIndex bone, const KawaiiPhysics::Vec3& offset);

    const VrmCharacter* character_ = nullptr;
    std::vector<KawaiiPhysics::Transform> restLocal_;
    std::vector<KawaiiPhysics::Transform> local_;
    mutable std::vector<KawaiiPhysics::Transform> component_;
    mutable bool componentDirty_ = true;
    std::unordered_map<std::string, KawaiiPhysics::BoneIndex> nameToIndex_;
};

// Flat ground plane in VRM/glTF world space (Y-up). Used by PhysicsNode's
// ground collision path via preUpdate().
class FlatGroundProvider final : public KawaiiPhysics::GroundProvider {
public:
    bool enabled = true;
    double height = 0.0;

    KawaiiPhysics::GroundHit sampleGround(uint64_t queryingEntity,
                                          const KawaiiPhysics::Transform& componentToWorld) const override;
};

// Owns the portable KawaiiPhysics node configured for the VRM skirt/dress
// chains plus demo Services. Per-step order is: procedural pose -> preUpdate ->
// evaluate -> apply component-space outputs back to the pose.
class CharacterPhysics {
public:
    bool init(const VrmCharacter& character, VrmPose& pose, std::string& error);
    void step(VrmPose& pose, double timeSeconds, double deltaTime);
    // Advance physics from a pose already written by the caller (recorded clip,
    // manual animation, etc.) without applying the procedural animation.
    void stepPosed(VrmPose& pose, double timeSeconds, double deltaTime);

    // Wind presets: "off", "breeze", "strong", "storm".
    bool setWindPreset(std::string_view presetName);
    void cycleWindPreset();
    const std::string& windPresetName() const { return windPresetName_; }
    void triggerGust(float strength = 8.0f);

    // Flat ground-plane collision controls.
    void setGroundEnabled(bool enabled);
    bool groundEnabled() const { return groundProvider_.enabled; }
    void setGroundHeight(double height) { groundProvider_.height = height; }
    double groundHeight() const { return groundProvider_.height; }

    bool isReady() const { return ready_; }
    size_t chainCount() const { return chainCount_; }
    size_t chainBoneCount() const { return chainBoneCount_; }
    const KawaiiPhysics::PhysicsNode& node() const { return node_; }
    KawaiiPhysics::PhysicsNode& node() { return node_; }

private:
    KawaiiPhysics::SimulationSettings settings_{};
    KawaiiPhysics::Services services_{};
    KawaiiPhysics::PhysicsNode node_{};
    FlatGroundProvider groundProvider_{};
    KawaiiPhysics::ExternalForceProceduralWind* proceduralWind_ = nullptr;
    int windPresetIndex_ = 0; // 0 off, 1 breeze, 2 strong, 3 storm
    std::string windPresetName_ = "off";
    bool ready_ = false;
    size_t chainCount_ = 0;
    size_t chainBoneCount_ = 0;
};

} // namespace demo
