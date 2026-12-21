#include <LabAvatar/JointLimits.h>

namespace LabAvatar {

namespace {

constexpr JointAxisLimits makeLimits(double rxMin,
                                     double rxMax,
                                     double ryMin,
                                     double ryMax,
                                     double rzMin,
                                     double rzMax) {
  return JointAxisLimits{{rxMin, ryMin, rzMin}, {rxMax, ryMax, rzMax}};
}

// MHR rest skeleton arms hang in an A-pose. The upper-arm bone (MHR l_uparm -> l_lowarm)
// is depressed ~0.833 rad below horizontal; VRM T-pose starts horizontal. This offset
// converts MHR uparm elevation (ry range [-1.0, 1.2]) into VRM upper-arm rz bounds.
constexpr double kMhrArmRestDrop = 0.833;

// MHR pose limits (radians) from reference/MHR/assets/compact_v6_1.model [Limits],
// converted to VRM T-pose local axes:
//   torso/head: MHR twist -> VRM +ry, MHR bend (forward +) -> VRM -rx,
//               MHR lean -> VRM -rz
//   spine totals [-0.5, 1.5] bend, +/-0.9 twist, +/-0.7 lean are partitioned
//   across spine/chest/upperChest (40% / 40% / 20%).
//   arms: MHR uparm_twist -> -rx, MHR uparm_rz (forward flexion) -> +/-ry,
//         MHR uparm_ry (elevation) -> rz with A-pose rest offset and left/right mirror.
//   legs: MHR upleg_rz (extension +) -> -rx, upleg_twist -> mirrored ry,
//         upleg_ry (adduction +) -> mirrored rz, knee_bend (flexion +) -> -rx.
//   feet/toes: ankle foot_bend -> rx, subtalar foot_lean0 -> mirrored rz,
//              ball_bend -> -rx; other axes are MHR-locked hinges/zero DOFs.
struct Entry {
  const char* humanoidName;
  JointAxisLimits bounds;
};

constexpr Entry kEntries[] = {
    // MHR root (hips) has no stored limits; retain generous global-orientation bounds.
    {"hips", makeLimits(-2.2, 2.2, -2.2, 2.2, -2.2, 2.2)},

    // MHR spine totals: bend [-0.5, 1.5] -> rx [-1.5, 0.5]; twist +/-0.9; lean +/-0.7.
    {"spine", makeLimits(-0.60, 0.20, -0.36, 0.36, -0.28, 0.28)},
    {"chest", makeLimits(-0.60, 0.20, -0.36, 0.36, -0.28, 0.28)},
    {"upperChest", makeLimits(-0.30, 0.10, -0.18, 0.18, -0.14, 0.14)},

    // MHR neck: bend [-0.6, 0.5] -> rx [-0.5, 0.6]; twist +/-0.8; lean +/-0.5.
    {"neck", makeLimits(-0.50, 0.60, -0.80, 0.80, -0.50, 0.50)},
    // MHR head: bend [-0.4, 0.4]; twist +/-0.8; lean +/-0.3.
    {"head", makeLimits(-0.40, 0.40, -0.80, 0.80, -0.30, 0.30)},

    // MHR clavicle: rx locked 0; ry elevation [0, 0.5]; rz protraction +/-0.3.
    {"leftShoulder", makeLimits(0.0, 0.0, -0.30, 0.30, -0.50, 0.0)},
    {"rightShoulder", makeLimits(0.0, 0.0, -0.30, 0.30, 0.0, 0.50)},

    // MHR uparm: twist [-1.5, 1.8] -> rx [-1.8, 1.5];
    // uparm_rz flexion [-1.2, 2.0] -> left ry [-2.0, 1.2], right ry [-1.2, 2.0];
    // uparm_ry elevation [-1.0, 1.2] shifted by kMhrArmRestDrop into rz.
    {"leftUpperArm",
     makeLimits(-1.80, 1.50, -2.00, 1.20, kMhrArmRestDrop - 1.20, kMhrArmRestDrop + 1.00)},
    {"rightUpperArm",
     makeLimits(-1.80, 1.50, -1.20, 2.00, -1.00 - kMhrArmRestDrop, 1.20 - kMhrArmRestDrop)},

    // MHR lowarm: twist [-2.2, 1.0] -> rx [-1.0, 2.2]; elbow_bend [-0.5, 2.0]
    // -> left ry [-2.0, 0.5], right ry [-0.5, 2.0]; elbow side-bend locked.
    {"leftLowerArm", makeLimits(-1.00, 2.20, -2.00, 0.50, 0.0, 0.0)},
    {"rightLowerArm", makeLimits(-1.00, 2.20, -0.50, 2.00, 0.0, 0.0)},

    // MHR wrist has no independent rx (forearm twist is on lowerArm rx); wrist_ry/rz
    // limits [-1.2, 1.5] and [-2.2, 1.5] mirror left/right.
    {"leftHand", makeLimits(0.0, 0.0, -1.50, 1.20, -2.20, 1.50)},
    {"rightHand", makeLimits(0.0, 0.0, -1.20, 1.50, -1.50, 2.20)},

    // MHR upleg: rz [-2.5, 1.0] (extension +) -> rx [-1.0, 2.5];
    // twist [-1.5, 0.8] -> mirrored ry; ry [-1.6, 0.6] (adduction +) -> mirrored rz.
    {"leftUpperLeg", makeLimits(-1.00, 2.50, -0.80, 1.50, -1.60, 0.60)},
    {"rightUpperLeg", makeLimits(-1.00, 2.50, -1.50, 0.80, -0.60, 1.60)},

    // MHR knee_bend [0, 2.8] -> rx [-2.8, 0]; lowleg_twist [-1.0, 1.2] -> ry;
    // knee side-bend locked.
    {"leftLowerLeg", makeLimits(-2.80, 0.0, -1.20, 1.00, 0.0, 0.0)},
    {"rightLowerLeg", makeLimits(-2.80, 0.0, -1.00, 1.20, 0.0, 0.0)},

    // MHR foot_bend +/-1.0 -> rx; foot_lean0 [-1.0, 0.6] -> mirrored rz;
    // foot yaw/no independent DOF locked.
    {"leftFoot", makeLimits(-1.00, 1.00, 0.0, 0.0, -1.00, 0.60)},
    {"rightFoot", makeLimits(-1.00, 1.00, 0.0, 0.0, -0.60, 1.00)},

    // MHR ball_bend [-0.7, 0.3] -> rx [-0.3, 0.7]; other toe axes locked.
    {"leftToes", makeLimits(-0.30, 0.70, 0.0, 0.0, 0.0, 0.0)},
    {"rightToes", makeLimits(-0.30, 0.70, 0.0, 0.0, 0.0, 0.0)},
};

}  // namespace

HumanoidJointLimits anatomicalJointLimits(std::string_view humanoidName) {
  for (const Entry& entry : kEntries) {
    if (humanoidName == entry.humanoidName) {
      return HumanoidJointLimits{true, entry.bounds};
    }
  }
  return {};
}

}  // namespace LabAvatar
