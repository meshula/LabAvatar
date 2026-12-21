#pragma once

#include <cstddef>
#include <string_view>
#include <vector>

namespace LabAvatar {

/// One canonical RCSF row with VRM/Momentum mappings (empty = format has no equivalent).
struct CanonicalJoint {
  std::size_t index = 0;
  std::string_view canonicalName;
  std::string_view vrmHumanoidName;
  std::string_view momentumJointSpec;  ///< May contain '/' or comma separated grouped names.

  [[nodiscard]] bool hasVrm() const { return !vrmHumanoidName.empty(); }
  [[nodiscard]] bool hasMomentum() const { return !momentumJointSpec.empty(); }
};

/// Compact offline mapping derived from reference/LabRCSF/skels
/// (CC BY-SA 4.0; see LabAvatar/THIRD_PARTY/LabRCSF.md).
class RcsfMapping {
 public:
  static const RcsfMapping& instance();

  [[nodiscard]] const std::vector<CanonicalJoint>& joints() const { return joints_; }
  [[nodiscard]] std::size_t canonicalCount() const { return joints_.size(); }
  [[nodiscard]] std::size_t vrmMappedCount() const { return vrmMappedCount_; }
  [[nodiscard]] std::size_t momentumMappedCount() const { return momentumMappedCount_; }

  /// Returns canonical row index or -1.
  [[nodiscard]] int findCanonical(std::string_view canonicalName) const;
  [[nodiscard]] int findVrm(std::string_view vrmHumanoidName) const;
  [[nodiscard]] int findMomentum(std::string_view momentumJointName) const;

  [[nodiscard]] std::string_view canonicalName(std::size_t index) const;
  [[nodiscard]] std::string_view vrmName(std::size_t index) const;
  [[nodiscard]] std::string_view momentumSpec(std::size_t index) const;
  [[nodiscard]] std::vector<std::string_view> momentumNamesFor(std::size_t index) const;

  [[nodiscard]] static std::string_view sourceCommit();

 private:
  RcsfMapping();

  std::vector<CanonicalJoint> joints_;
  std::size_t vrmMappedCount_ = 0;
  std::size_t momentumMappedCount_ = 0;
};

}  // namespace LabAvatar
