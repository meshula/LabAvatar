#pragma once

#include <LabAvatar/RigModel.h>

#include <KawaiiPhysics/Integration/Pose.h>
#include <KawaiiPhysics/Integration/Skeleton.h>
#include <KawaiiPhysics/Library/CoreTypes.h>

#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace LabAvatar {

KawaiiPhysics::Vec3 toKawaii(const Momentum::Vec3& value);
KawaiiPhysics::Quat toKawaii(const Momentum::Quat& value);
KawaiiPhysics::Transform toKawaii(const Momentum::Transform& value);
Momentum::Vec3 fromKawaii(const KawaiiPhysics::Vec3& value);
Momentum::Quat fromKawaii(const KawaiiPhysics::Quat& value);
Momentum::Transform fromKawaii(const KawaiiPhysics::Transform& value);

/// Holds the Momentum anatomical base pose + root-driven accessory base pose (PoseBuffer), and
/// the live composited transforms (Momentum anatomical + Kawaii accessory outputs), indexed by
/// source/VRM bone index.
class ReconciledPose final : public KawaiiPhysics::SkeletonView, public KawaiiPhysics::PoseBuffer {
 public:
  bool init(const RigModel& model);

  void reset();
  /// Copies Momentum anatomical transforms for non-accessory bones, recomputes base components
  /// (driving accessory roots from their Momentum driver bone + rest-relative offset), and
  /// resets live composite transforms to base.
  void applyMomentumState(const RigModel& model, const Momentum::SkeletonState& state);
  /// Starts live transforms from the current base pose.
  void setLiveFromBase();
  /// Applies only accessory simulated-descendant outputs from Kawaii; anatomical/root outputs are
  /// rejected. Must be called after setLiveFromBase() for the current frame.
  void applyAccessoryOutputs(const RigModel& model,
                             const std::vector<KawaiiPhysics::BoneTransform>& outputs);

  [[nodiscard]] const std::vector<Momentum::Transform>& baseLocal() const { return baseLocal_; }
  [[nodiscard]] const std::vector<Momentum::Transform>& baseComponent() const {
    return baseComponent_;
  }
  [[nodiscard]] const std::vector<Momentum::Transform>& liveComponent() const {
    return liveComponent_;
  }
  [[nodiscard]] const std::vector<Momentum::Transform>& momentumComponentByBone() const {
    return momentumComponentByBone_;
  }
  [[nodiscard]] int rejectedOutputCount() const { return rejectedOutputCount_; }
  [[nodiscard]] const RigModel* model() const { return model_; }

  // Kawaii SkeletonView
  [[nodiscard]] int boneCount() const override;
  [[nodiscard]] std::string_view boneName(KawaiiPhysics::BoneIndex bone) const override;
  [[nodiscard]] KawaiiPhysics::BoneIndex parent(KawaiiPhysics::BoneIndex bone) const override;
  [[nodiscard]] KawaiiPhysics::Transform refPoseLocal(
      KawaiiPhysics::BoneIndex bone) const override;
  [[nodiscard]] KawaiiPhysics::BoneIndex findBone(std::string_view name) const override;

  // Kawaii PoseBuffer (returns the animated/base pose, not previous physics outputs)
  [[nodiscard]] KawaiiPhysics::Transform getLocalSpace(
      KawaiiPhysics::BoneIndex bone) const override;
  void setLocalSpace(KawaiiPhysics::BoneIndex bone,
                     const KawaiiPhysics::Transform& transform) override;
  [[nodiscard]] KawaiiPhysics::Transform getComponentSpace(
      KawaiiPhysics::BoneIndex bone) const override;
  void setComponentSpace(KawaiiPhysics::BoneIndex bone,
                         const KawaiiPhysics::Transform& transform) override;

 private:
  void recomputeBaseComponents();

  const RigModel* model_ = nullptr;
  std::vector<Momentum::Transform> baseLocal_;
  std::vector<Momentum::Transform> baseComponent_;
  std::vector<Momentum::Transform> liveComponent_;
  std::vector<Momentum::Transform> momentumComponentByBone_;
  std::unordered_map<std::string, int> nameToIndex_;
  int rejectedOutputCount_ = 0;
};

}  // namespace LabAvatar
