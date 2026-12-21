#pragma once

#include <LabAvatar/ReconciledPose.h>
#include <LabAvatar/RigModel.h>

#include <string>
#include <utility>
#include <vector>

namespace LabAvatar {

struct InvariantResult {
  std::string name;
  bool passed = false;
  double value = 0;
  double tolerance = 0;
  std::string detail;
};

struct RegionDisplacement {
  std::string region;
  double maxDisplacement = 0;
  int bone = -1;
};

struct DiagnosticsSnapshot {
  RigCounts counts;
  int chainCount = 0;
  int rejectedOutputs = 0;
  double anatomicalAuthorityError = 0;
  double rootFollowTranslationError = 0;
  double rootFollowRotationError = 0;
  double faceEyeRigidityError = 0;
  double anatomicalRigidityError = 0;
  double accessoryMotionMax = 0;
  double accessoryRootMotionMax = 0;
  std::vector<RegionDisplacement> regions;
  std::vector<InvariantResult> invariants;

  [[nodiscard]] bool allInvariantsPass() const;
};

class Diagnostics {
 public:
  static DiagnosticsSnapshot compute(const RigModel& model, const ReconciledPose& pose);
  static std::string formatProbe(const RigModel& model,
                                 const ReconciledPose& pose,
                                 const DiagnosticsSnapshot& snapshot);
  static std::string formatChainSummary(const RigModel& model);
};

}  // namespace LabAvatar
