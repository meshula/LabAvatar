#pragma once

#include <MomentumLib/Model/Character.h>
#include <MomentumLib/Model/SkeletonState.h>

#include <KawaiiPhysics/Integration/Evaluation.h>
#include <KawaiiPhysics/Integration/Ground.h>
#include <KawaiiPhysics/Integration/Pose.h>
#include <KawaiiPhysics/Integration/Skeleton.h>
#include <KawaiiPhysics/Library/AnimNode_KawaiiPhysics.h>

#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace Momentum::KawaiiBridge {

KawaiiPhysics::Vec3 toKawaii(const Vec3& value);
KawaiiPhysics::Quat toKawaii(const Quat& value);
KawaiiPhysics::Transform toKawaii(const Transform& value);
Vec3 fromKawaii(const KawaiiPhysics::Vec3& value);
Quat fromKawaii(const KawaiiPhysics::Quat& value);
Transform fromKawaii(const KawaiiPhysics::Transform& value);

/// Flat horizontal ground provider for the optional bridge demo/tests.
class FlatGroundProvider final : public KawaiiPhysics::GroundProvider {
 public:
  bool enabled = true;
  double height = 0;
  KawaiiPhysics::Vec3 normal{0, 1, 0};

  KawaiiPhysics::GroundHit sampleGround(uint64_t queryingEntity,
                                        const KawaiiPhysics::Transform& componentToWorld) const override;
};

/// Implements KawaiiPhysics SkeletonView/PoseBuffer over a Momentum Character skeleton and
/// stores current local/component transforms for kinematic <-> physics handoff.
class PoseAdapter final : public KawaiiPhysics::SkeletonView, public KawaiiPhysics::PoseBuffer {
 public:
  bool init(const Character& character);

  void resetToRest();
  void setFromCharacterState(const Character& character, const SkeletonState& state);
  void applyComponentOutputs(const std::vector<KawaiiPhysics::BoneTransform>& outputs);
  void writeBackToSkeletonState(SkeletonState& state) const;

  [[nodiscard]] const std::vector<Transform>& localTransforms() const { return local_; }
  [[nodiscard]] const std::vector<Transform>& componentTransforms() const;
  [[nodiscard]] const std::vector<Transform>& restLocalTransforms() const { return restLocal_; }
  [[nodiscard]] const Character* character() const { return character_; }

  // SkeletonView
  [[nodiscard]] int boneCount() const override;
  [[nodiscard]] std::string_view boneName(KawaiiPhysics::BoneIndex bone) const override;
  [[nodiscard]] KawaiiPhysics::BoneIndex parent(KawaiiPhysics::BoneIndex bone) const override;
  [[nodiscard]] KawaiiPhysics::Transform refPoseLocal(
      KawaiiPhysics::BoneIndex bone) const override;
  [[nodiscard]] KawaiiPhysics::BoneIndex findBone(std::string_view name) const override;

  // PoseBuffer
  [[nodiscard]] KawaiiPhysics::Transform getLocalSpace(
      KawaiiPhysics::BoneIndex bone) const override;
  void setLocalSpace(KawaiiPhysics::BoneIndex bone,
                     const KawaiiPhysics::Transform& transform) override;
  [[nodiscard]] KawaiiPhysics::Transform getComponentSpace(
      KawaiiPhysics::BoneIndex bone) const override;
  void setComponentSpace(KawaiiPhysics::BoneIndex bone,
                         const KawaiiPhysics::Transform& transform) override;

 private:
  void ensureComponents() const;

  const Character* character_ = nullptr;
  std::vector<Transform> restLocal_;
  std::vector<Transform> local_;
  mutable std::vector<Transform> component_;
  mutable bool componentDirty_ = true;
  std::unordered_map<std::string, KawaiiPhysics::BoneIndex> nameToIndex_;
};

/// Configuration for a whole-character/ragdoll Kawaii PhysicsNode driven by Momentum state.
struct BridgeConfig {
  std::string rootBone;  ///< empty -> skeleton root joint 0
  std::vector<std::string> additionalRootBones;
  std::vector<std::string> excludeBones;
  KawaiiPhysics::PhysicsSettings physicsSettings{};
  KawaiiPhysics::Vec3 gravity{0, -9.8, 0};
  int targetFramerate = 60;
  float timeScale = 1.0f;
  bool useFixedSubstepping = true;
  int maxSubsteps = 4;
  bool useSimpleWorldCollision = true;
  bool groundCollision = true;
  bool enableWind = false;
  float windScale = 1.0f;
  std::vector<KawaiiPhysics::SphericalLimit> sphericalLimits;
  std::vector<KawaiiPhysics::CapsuleLimit> capsuleLimits;
  std::vector<KawaiiPhysics::ModifyBoneConstraint> boneConstraints;
};

/// Owns a Kawaii PhysicsNode + services/ground for deterministic physics-aware/ragdoll steps.
class PhysicsBridge {
 public:
  bool initialize(const Character& character,
                  PoseAdapter& pose,
                  const BridgeConfig& config,
                  std::string& error);
  [[nodiscard]] bool isReady() const { return ready_; }

  void resetDynamics();
  void setGround(bool enabled, double height, const KawaiiPhysics::Vec3& normal = {0, 1, 0});
  void setGravity(const KawaiiPhysics::Vec3& gravity);

  bool step(PoseAdapter& pose,
            double timeSeconds,
            double deltaTime,
            std::vector<KawaiiPhysics::BoneTransform>* outOutputs = nullptr);

  [[nodiscard]] KawaiiPhysics::PhysicsNode& node() { return node_; }
  [[nodiscard]] const KawaiiPhysics::PhysicsNode& node() const { return node_; }
  [[nodiscard]] KawaiiPhysics::Services& services() { return services_; }
  [[nodiscard]] KawaiiPhysics::SimulationSettings& settings() { return settings_; }
  [[nodiscard]] const KawaiiPhysics::SimulationSettings& settings() const { return settings_; }
  [[nodiscard]] FlatGroundProvider& ground() { return ground_; }

 private:
  KawaiiPhysics::PhysicsNode node_;
  KawaiiPhysics::SimulationSettings settings_;
  KawaiiPhysics::Services services_;
  FlatGroundProvider ground_;
  bool ready_ = false;
  bool groundCollision_ = true;
};

}  // namespace Momentum::KawaiiBridge
