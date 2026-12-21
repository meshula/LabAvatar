#pragma once

#include <LabAvatar/Diagnostics.h>
#include <LabAvatar/ReconciledPose.h>
#include <LabAvatar/RigModel.h>

#include <MomentumLib/Pose/BalanceSolver.h>

#include <string>

namespace rigdemo {

struct OverlayExtras {
  std::string mode;
  const Momentum::ModelParameters* parameters = nullptr;
  bool hasTarget = false;
  Momentum::Vec3 target{};
  bool targetHovered = false;
  bool targetDragging = false;
  bool hasBalance = false;
  Momentum::BalanceDiagnostics balance;
};

struct OverlayState {
  bool showSkeleton = true;
  bool showRestGhost = false;
  bool showWorkspace = true;
  bool showLimits = false;
};

void drawOverlay(const LabAvatar::RigModel& model,
                 const LabAvatar::ReconciledPose& pose,
                 const LabAvatar::DiagnosticsSnapshot& diagnostics,
                 const OverlayExtras& extras,
                 const OverlayState& state);

}  // namespace rigdemo
