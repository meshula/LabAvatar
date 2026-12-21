#include <LabAvatar/Diagnostics.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <map>
#include <sstream>

namespace LabAvatar {

namespace {

using namespace Momentum;

double quatAngle(const Quat& aIn, const Quat& bIn) {
  const Quat a = aIn.normalized();
  const Quat b = bIn.normalized();
  double dot = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
  dot = std::clamp(std::abs(dot), 0.0, 1.0);
  return 2.0 * std::acos(dot);
}

double translationError(const Transform& a, const Transform& b) {
  return (a.translation - b.translation).norm();
}

bool isFaceEyeBone(const BoneInfo& info) {
  return info.humanoidName == "leftEye" || info.humanoidName == "rightEye" ||
         info.humanoidName == "jaw" || info.name.find("FaceEye") != std::string::npos ||
         info.name.find("FaceEyeSet") != std::string::npos;
}

const char* regionForBone(const BoneInfo& info) {
  switch (info.category) {
    case BoneCategory::RigidExtra:
      return isFaceEyeBone(info) ? "face_eyes" : "rigid_extras";
    case BoneCategory::Structural:
      return "structural";
    case BoneCategory::AccessoryRoot:
    case BoneCategory::AccessorySimulated:
      switch (info.accessoryGroup) {
        case AccessoryGroup::Hair: return "hair";
        case AccessoryGroup::Skirt: return "skirt";
        case AccessoryGroup::Sleeve: return "sleeve";
        case AccessoryGroup::Bust: return "bust";
        default: return "accessory_other";
      }
    case BoneCategory::Anatomical:
      if (isFaceEyeBone(info)) return "face_eyes";
      if (info.humanoidName == "head") return "head";
      if (info.humanoidName == "hips" || info.humanoidName == "spine" ||
          info.humanoidName == "chest" || info.humanoidName == "upperChest" ||
          info.humanoidName == "neck") {
        return "torso";
      }
      if (info.humanoidName.find("Arm") != std::string::npos ||
          info.humanoidName.find("Hand") != std::string::npos ||
          info.humanoidName.find("Shoulder") != std::string::npos ||
          info.humanoidName.find("Index") != std::string::npos ||
          info.humanoidName.find("Middle") != std::string::npos ||
          info.humanoidName.find("Ring") != std::string::npos ||
          info.humanoidName.find("Pinky") != std::string::npos ||
          info.humanoidName.find("Little") != std::string::npos ||
          info.humanoidName.find("Thumb") != std::string::npos) {
        return "arms";
      }
      if (info.humanoidName.find("Leg") != std::string::npos ||
          info.humanoidName.find("Foot") != std::string::npos ||
          info.humanoidName.find("Toes") != std::string::npos) {
        return "legs";
      }
      return "other";
  }
  return "other";
}

std::string formatDouble(double value) {
  std::ostringstream out;
  out << std::setprecision(8) << value;
  return out.str();
}

}  // namespace

bool DiagnosticsSnapshot::allInvariantsPass() const {
  for (const InvariantResult& result : invariants) {
    if (!result.passed) return false;
  }
  return true;
}

DiagnosticsSnapshot Diagnostics::compute(const RigModel& model, const ReconciledPose& pose) {
  DiagnosticsSnapshot snapshot;
  snapshot.counts = model.counts();
  snapshot.chainCount = static_cast<int>(model.chains().size());
  snapshot.rejectedOutputs = pose.rejectedOutputCount();

  const auto& info = model.boneInfo();
  const auto& live = pose.liveComponent();
  const auto& base = pose.baseComponent();
  const auto& momentum = pose.momentumComponentByBone();
  const auto& rest = model.restComponent();
  const auto& restLocal = model.restLocal();

  double anatomicalAuthority = 0;
  double anatomicalRigidity = 0;
  double faceEyeRigidity = 0;
  double accessoryMotion = 0;
  double accessoryRootMotion = 0;
  std::map<std::string, RegionDisplacement> regionMap;

  for (size_t i = 0; i < info.size(); ++i) {
    const BoneInfo& bone = info[i];
    const Transform& liveT = live[i];
    const Transform& baseT = base[i];
    const Transform& restT = rest[i];

    const bool accessory = bone.category == BoneCategory::AccessoryRoot ||
                           bone.category == BoneCategory::AccessorySimulated;
    if (!accessory) {
      const Transform& momentumT = momentum[i];
      anatomicalAuthority = std::max(
          anatomicalAuthority,
          std::max(translationError(liveT, momentumT), quatAngle(liveT.rotation, momentumT.rotation)));
      // Rigid anatomical/helper bones must preserve parent-relative rest transform.
      if (bone.category == BoneCategory::RigidExtra ||
          (bone.category == BoneCategory::Anatomical && !bone.hasMomentumParams)) {
        if (bone.parent >= 0) {
          const Transform parentInv = live[static_cast<size_t>(bone.parent)].inverse();
          const Transform relative = parentInv * liveT;
          const Transform restRelative = restLocal[i];
          const double error =
              std::max(translationError(relative, restRelative),
                       quatAngle(relative.rotation, restRelative.rotation));
          anatomicalRigidity = std::max(anatomicalRigidity, error);
          if (isFaceEyeBone(bone)) faceEyeRigidity = std::max(faceEyeRigidity, error);
        }
      }
    } else {
      const double motion =
          std::max(translationError(liveT, baseT), quatAngle(liveT.rotation, baseT.rotation));
      if (bone.category == BoneCategory::AccessoryRoot) {
        accessoryRootMotion = std::max(accessoryRootMotion, motion);
      } else {
        accessoryMotion = std::max(accessoryMotion, motion);
      }
    }

    const double displacement = (liveT.translation - restT.translation).norm();
    const std::string region = regionForBone(bone);
    RegionDisplacement& entry = regionMap[region];
    entry.region = region;
    if (entry.bone < 0 || displacement > entry.maxDisplacement) {
      entry.maxDisplacement = displacement;
      entry.bone = static_cast<int>(i);
    }
  }

  double rootFollowTranslation = 0;
  double rootFollowRotation = 0;
  for (const AccessoryChain& chain : model.chains()) {
    if (chain.driverBone < 0 || chain.rootBone < 0) continue;
    const Transform expected =
        momentum[static_cast<size_t>(chain.driverBone)] * chain.rootRestRelative;
    const Transform& rootLive = live[static_cast<size_t>(chain.rootBone)];
    rootFollowTranslation =
        std::max(rootFollowTranslation, translationError(rootLive, expected));
    rootFollowRotation =
        std::max(rootFollowRotation, quatAngle(rootLive.rotation, expected.rotation));
  }

  snapshot.anatomicalAuthorityError = anatomicalAuthority;
  snapshot.rootFollowTranslationError = rootFollowTranslation;
  snapshot.rootFollowRotationError = rootFollowRotation;
  snapshot.anatomicalRigidityError = anatomicalRigidity;
  snapshot.faceEyeRigidityError = faceEyeRigidity;
  snapshot.accessoryMotionMax = accessoryMotion;
  snapshot.accessoryRootMotionMax = accessoryRootMotion;
  for (auto& entry : regionMap) snapshot.regions.push_back(entry.second);

  auto addInvariant = [&](std::string name, double value, double tolerance, bool extraPass,
                          std::string detail = {}) {
    InvariantResult result;
    result.name = std::move(name);
    result.value = value;
    result.tolerance = tolerance;
    result.passed = value <= tolerance && extraPass;
    result.detail = std::move(detail);
    snapshot.invariants.push_back(std::move(result));
  };
  addInvariant("anatomical_authority", anatomicalAuthority, 1e-9, true);
  addInvariant("root_follow_translation", rootFollowTranslation, 1e-6,
               snapshot.counts.accessoryRoots > 0);
  addInvariant("root_follow_rotation", rootFollowRotation, 1e-6,
               snapshot.counts.accessoryRoots > 0);
  addInvariant("face_eye_rigidity", faceEyeRigidity, 1e-6, true);
  addInvariant("anatomical_rigidity", anatomicalRigidity, 1e-6, true);
  addInvariant("accessory_root_motion", accessoryRootMotion, 1e-9, true,
               "roots must stay equal to driven Momentum base");
  addInvariant("rejected_physics_outputs", static_cast<double>(snapshot.rejectedOutputs), 0.0,
               true);
  return snapshot;
}

std::string Diagnostics::formatChainSummary(const RigModel& model) {
  std::ostringstream out;
  out << "chains=" << model.chains().size() << "\n";
  for (const AccessoryChain& chain : model.chains()) {
    const BoneInfo& rootInfo = model.boneInfo()[static_cast<size_t>(chain.rootBone)];
    const BoneInfo& driverInfo = model.boneInfo()[static_cast<size_t>(chain.driverBone)];
    out << "  chain[" << chain.id << "] group=" << toString(chain.group)
        << " root=" << rootInfo.name << " driver=" << driverInfo.name
        << " nodes=" << chain.nodes.size() << " simulated="
        << std::max(0, static_cast<int>(chain.nodes.size()) - 1) << "\n";
  }
  return out.str();
}

std::string Diagnostics::formatProbe(const RigModel& model,
                                     const ReconciledPose& pose,
                                     const DiagnosticsSnapshot& snapshot) {
  (void)pose;
  std::ostringstream out;
  out << "LabAvatar diagnostics:\n";
  out << "  counts: total=" << snapshot.counts.totalBones
      << " anatomical=" << snapshot.counts.anatomical
      << " (parameterized=" << snapshot.counts.anatomicalParameterized << ")"
      << " rigidExtra=" << snapshot.counts.rigidExtra
      << " structural=" << snapshot.counts.structural
      << " accessoryRoots=" << snapshot.counts.accessoryRoots
      << " accessorySimulated=" << snapshot.counts.accessorySimulated
      << " chains=" << snapshot.counts.chainCount
      << " momentumJoints=" << snapshot.counts.momentumJoints
      << " momentumParams=" << snapshot.counts.momentumParameters << "\n";
  out << Diagnostics::formatChainSummary(model);
  out << "  invariants:\n";
  for (const InvariantResult& result : snapshot.invariants) {
    out << "    [" << (result.passed ? "PASS" : "FAIL") << "] " << result.name
        << " value=" << formatDouble(result.value) << " tol=" << formatDouble(result.tolerance);
    if (!result.detail.empty()) out << " (" << result.detail << ")";
    out << "\n";
  }
  out << "  errors: anatomicalAuthority=" << formatDouble(snapshot.anatomicalAuthorityError)
      << " rootFollowTrans=" << formatDouble(snapshot.rootFollowTranslationError)
      << " rootFollowRot=" << formatDouble(snapshot.rootFollowRotationError)
      << " faceEyeRigidity=" << formatDouble(snapshot.faceEyeRigidityError)
      << " anatomicalRigidity=" << formatDouble(snapshot.anatomicalRigidityError)
      << " accessoryMotionMax=" << formatDouble(snapshot.accessoryMotionMax)
      << " accessoryRootMotionMax=" << formatDouble(snapshot.accessoryRootMotionMax)
      << " rejectedOutputs=" << snapshot.rejectedOutputs << "\n";
  out << "  regions:";
  for (const RegionDisplacement& region : snapshot.regions) {
    out << " " << region.region << "=" << formatDouble(region.maxDisplacement);
  }
  out << "\n";
  return out.str();
}

}  // namespace LabAvatar
