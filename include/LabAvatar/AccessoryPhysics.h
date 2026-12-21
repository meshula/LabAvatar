#pragma once

#include <LabAvatar/ReconciledPose.h>
#include <LabAvatar/RigModel.h>

#include <KawaiiPhysics/Integration/Evaluation.h>
#include <KawaiiPhysics/Integration/Skeleton.h>

#include <memory>
#include <string>
#include <vector>

namespace LabAvatar {

/// Owns root-driven Kawaii physics nodes for accessory chains. Each group has one PhysicsNode
/// whose root/additionalRootBones are accessory chain roots driven from Momentum anatomical bones
/// through ReconciledPose's base pose; only accessory descendants are simulated.
class AccessoryPhysics {
 public:
  struct GroupSummary {
    AccessoryGroup group = AccessoryGroup::None;
    int chainCount = 0;
    int simulatedBones = 0;
    int roots = 0;
    double stiffness = 0;
    double damping = 0;
    double radius = 0;
    double limitAngle = 0;
  };

  AccessoryPhysics();
  ~AccessoryPhysics();
  AccessoryPhysics(const AccessoryPhysics&) = delete;
  AccessoryPhysics& operator=(const AccessoryPhysics&) = delete;

  bool initialize(const RigModel& model, ReconciledPose& pose, std::string& error);
  void reset();
  void setGround(bool enabled, double height, const Momentum::Vec3& normal = {0, 1, 0});
  void setGravity(const Momentum::Vec3& gravity);

  /// Runtime spring tuning (e.g. from VRM springBone data or UI sliders). Applies to every
  /// PhysicsNode of the given accessory group; stiffness/damping are clamped to [0, 1].
  void setGroupStiffness(AccessoryGroup group, double stiffness);
  void setGroupDamping(AccessoryGroup group, double damping);
  void setGroupRadius(AccessoryGroup group, double radius);

  /// Procedural wind force strength in [0, 1] (0 disables wind). Uses the same seeded
  /// ProceduralWind force on each group; strong-at-1 / gentle-breeze-around-0.25 scaling.
  void setWindStrength(double strength);
  [[nodiscard]] double windStrength() const;

  /// Updates base pose from current pose (already applied by caller), steps each group node with
  /// the base PoseBuffer, and writes filtered accessory-descendant outputs into pose.live.
  /// Optional motion maps component/avatar space to world (placement + previous-frame follow)
  /// so world gravity/wind convert into component space while the avatar moves along a path.
  bool step(const RigModel& model,
            ReconciledPose& pose,
            double timeSeconds,
            double deltaTime,
            std::vector<KawaiiPhysics::BoneTransform>* outOutputs = nullptr,
            const KawaiiPhysics::ComponentMotion* motion = nullptr);

  [[nodiscard]] bool isReady() const;
  [[nodiscard]] std::vector<GroupSummary> groupSummaries() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace LabAvatar
