#define GL_SILENCE_DEPRECATION
#define RGFWDEF

#if defined(LABGL_BACKEND_METAL) || defined(LABGL_BACKEND_VULKAN)
#  define RGFW_NO_GL_HEADER
#else
#  define RGFW_OPENGL
#  define RGFW_NO_GL_HEADER
#endif

#include "overlay.h"

#include "showcase_host.h"

#include <LabAvatar/JointLimits.h>

#include <labgl/labgl_dispatch.h>
#include <labgl/labgl_redefine.h>

#include <algorithm>
#include <cmath>
#include <string>

namespace rigdemo {

namespace {

using namespace Momentum;
using namespace LabAvatar;

struct Color {
  float r;
  float g;
  float b;
};

constexpr Color kAnatomical{0.20f, 0.85f, 1.00f};
constexpr Color kRigid{0.35f, 1.00f, 0.45f};
constexpr Color kStructural{0.55f, 0.58f, 0.65f};
constexpr Color kAccessoryRoot{1.00f, 0.75f, 0.10f};
constexpr Color kAccessorySimulated{1.00f, 0.25f, 0.75f};
constexpr Color kDriverLink{1.00f, 0.20f, 0.15f};
constexpr Color kRestGhost{0.30f, 0.35f, 0.48f};
constexpr Color kTarget{1.00f, 0.25f, 0.25f};
constexpr Color kContact{1.00f, 1.00f, 1.00f};
constexpr Color kCom{1.00f, 0.20f, 0.20f};
constexpr Color kProjectedCom{1.00f, 0.65f, 0.15f};
constexpr Color kComTarget{0.20f, 1.00f, 0.35f};
constexpr Color kSupportCentroid{0.20f, 0.95f, 0.95f};
constexpr Color kLimitX{1.00f, 0.35f, 0.55f};
constexpr Color kLimitY{0.95f, 0.85f, 0.25f};
constexpr Color kLimitZ{0.55f, 0.62f, 1.00f};
constexpr Color kLimitCurrent{1.00f, 1.00f, 1.00f};
constexpr Color kLimitViolation{1.00f, 0.20f, 0.20f};

void glVertex(const Vec3& v) {
  glVertex3f(static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z));
}

void drawLine(const Vec3& a, const Vec3& b, const Color& color) {
  glColor3f(color.r, color.g, color.b);
  glVertex(a);
  glVertex(b);
}

void drawCross(const Vec3& p, double size, const Color& color) {
  drawLine(p - Vec3{size, 0, 0}, p + Vec3{size, 0, 0}, color);
  drawLine(p - Vec3{0, size, 0}, p + Vec3{0, size, 0}, color);
  drawLine(p - Vec3{0, 0, size}, p + Vec3{0, 0, size}, color);
}

Color categoryColor(BoneCategory category) {
  switch (category) {
    case BoneCategory::Anatomical: return kAnatomical;
    case BoneCategory::RigidExtra: return kRigid;
    case BoneCategory::Structural: return kStructural;
    case BoneCategory::AccessoryRoot: return kAccessoryRoot;
    case BoneCategory::AccessorySimulated: return kAccessorySimulated;
  }
  return kStructural;
}

Color limitAxisColor(size_t axis) {
  switch (axis) {
    case 0: return kLimitX;
    case 1: return kLimitY;
    default: return kLimitZ;
  }
}

Vec3 localAxisUnit(size_t axis) {
  switch (axis) {
    case 0: return Vec3::unitX();
    case 1: return Vec3::unitY();
    default: return Vec3::unitZ();
  }
}

Vec3 rotateAroundAxis(const Vec3& v, const Vec3& axis, double radians) {
  return Quat::fromAxisAngle(axis, radians).rotate(v);
}

void drawLimitArcs(const RigModel& model,
                   const ReconciledPose& pose,
                   const OverlayExtras& extras) {
  const auto& info = model.boneInfo();
  const auto& live = pose.liveComponent();
  const auto& momentum = pose.momentumComponentByBone();
  const Momentum::Character& character = model.character();
  const auto& skeleton = character.skeleton;
  const auto& transform = character.parameterTransform;
  const std::vector<int>& momentumJointToBone = model.momentumJointToBone();
  const ModelParameters* parameters = extras.parameters;

  for (size_t boneIndex = 0; boneIndex < info.size(); ++boneIndex) {
    const BoneInfo& bone = info[boneIndex];
    if (bone.category != BoneCategory::Anatomical || !bone.hasMomentumParams ||
        bone.momentumJoint < 0 || bone.humanoidName.empty()) {
      continue;
    }
    // Hips keeps the generic root-orientation fallback rather than MHR anatomical bounds.
    if (bone.humanoidName == "hips") continue;
    const HumanoidJointLimits limits = anatomicalJointLimits(bone.humanoidName);
    if (!limits.available) continue;

    const size_t jointIndex = static_cast<size_t>(bone.momentumJoint);
    if (jointIndex >= skeleton.joints.size()) continue;
    const Joint& joint = skeleton.joints[jointIndex];

    Transform parentWorld;
    if (joint.parent >= 0 && static_cast<size_t>(joint.parent) < momentumJointToBone.size()) {
      const int parentSource = momentumJointToBone[static_cast<size_t>(joint.parent)];
      if (parentSource >= 0 && static_cast<size_t>(parentSource) < momentum.size()) {
        parentWorld = momentum[static_cast<size_t>(parentSource)];
      }
    } else if (bone.parent >= 0 && static_cast<size_t>(bone.parent) < live.size()) {
      parentWorld = live[static_cast<size_t>(bone.parent)];
    }

    // Pick a representative child bone direction in this joint's local frame. If the
    // joint is a leaf (e.g. toes), fall back to the incoming parent->joint direction.
    Vec3 localReference{};
    double referenceLength = 0;
    for (size_t childIndex = 0; childIndex < skeleton.joints.size(); ++childIndex) {
      const Joint& child = skeleton.joints[childIndex];
      if (child.parent != bone.momentumJoint) continue;
      const double length = child.translationOffset.norm();
      if (length > referenceLength) {
        referenceLength = length;
        localReference = child.translationOffset;
      }
    }
    if (referenceLength <= 1e-6) {
      localReference = joint.preRotation.conjugate().rotate(joint.translationOffset);
      referenceLength = localReference.norm();
    }
    if (referenceLength <= 1e-6) continue;

    const Vec3 center = live[boneIndex].translation;
    const double radius = std::clamp(referenceLength * 0.36, 0.045, 0.125);
    const Quat preRotation = joint.preRotation.normalized();
    const Quat parentRotation = parentWorld.rotation.normalized();

    for (size_t axis = 0; axis < 3; ++axis) {
      const double low = limits.bounds.min[axis];
      const double high = limits.bounds.max[axis];
      if (!(high - low > 1e-4)) continue;

      const Vec3 axisWorld =
          parentRotation.rotate(preRotation.rotate(localAxisUnit(axis))).normalized();
      if (axisWorld.norm() < 0.5) continue;

      Vec3 zeroDirection =
          parentRotation.rotate(preRotation.rotate(localReference)).normalized();
      Vec3 planeDirection = zeroDirection - axisWorld * zeroDirection.dot(axisWorld);
      if (planeDirection.norm() < 1e-4) {
        // Twist axis is parallel to the bone: use a perpendicular local frame axis
        // as the zero-angle reference so the full twist range is still visible.
        const Vec3 fallbackLocal = localAxisUnit((axis + 1) % 3);
        zeroDirection =
            parentRotation.rotate(preRotation.rotate(fallbackLocal)).normalized();
        planeDirection = zeroDirection - axisWorld * zeroDirection.dot(axisWorld);
      }
      if (planeDirection.norm() < 1e-4) continue;
      planeDirection = planeDirection.normalized();

      const Color color = limitAxisColor(axis);
      const int segments =
          std::clamp(static_cast<int>(std::ceil((high - low) / 0.12)), 8, 48);

      glLineWidth(1.5f);
      glBegin(GL_LINES);
      Vec3 previous = center +
                      rotateAroundAxis(planeDirection, axisWorld, low) * radius;
      for (int segment = 1; segment <= segments; ++segment) {
        const double angle =
            low + (high - low) * static_cast<double>(segment) / static_cast<double>(segments);
        const Vec3 point =
            center + rotateAroundAxis(planeDirection, axisWorld, angle) * radius;
        drawLine(previous, point, color);
        previous = point;
      }
      const Vec3 lowDir = rotateAroundAxis(planeDirection, axisWorld, low);
      const Vec3 highDir = rotateAroundAxis(planeDirection, axisWorld, high);
      drawLine(center + lowDir * (radius * 0.86), center + lowDir * (radius * 1.12), color);
      drawLine(center + highDir * (radius * 0.86), center + highDir * (radius * 1.12), color);
      glEnd();

      if (parameters == nullptr) continue;
      const std::string parameterName =
          bone.humanoidName + "_" + kJointParameterNames[RX + axis];
      const int parameterIndex = transform.getParameterIdByName(parameterName);
      if (parameterIndex < 0 ||
          static_cast<size_t>(parameterIndex) >= parameters->size()) {
        continue;
      }
      const double currentAngle = (*parameters)[static_cast<size_t>(parameterIndex)];
      const bool inRange = currentAngle >= low - 1e-6 && currentAngle <= high + 1e-6;
      const Vec3 currentDir =
          rotateAroundAxis(planeDirection, axisWorld, currentAngle);
      const Color markerColor = inRange ? kLimitCurrent : kLimitViolation;
      glLineWidth(2.5f);
      glBegin(GL_LINES);
      drawLine(center + currentDir * (radius * 0.88),
               center + currentDir * (radius * 1.14), markerColor);
      glEnd();
    }
  }
}

}  // namespace

void drawOverlay(const RigModel& model,
                 const ReconciledPose& pose,
                 const DiagnosticsSnapshot& diagnostics,
                 const OverlayExtras& extras,
                 const OverlayState& state) {
  (void)diagnostics;
  if (!state.showSkeleton && !state.showRestGhost && !state.showWorkspace &&
      !state.showLimits) {
    return;
  }
  const auto& info = model.boneInfo();
  const auto& live = pose.liveComponent();
  const auto& rest = model.restComponent();

  glDisable(GL_DEPTH_TEST);

  if (state.showRestGhost) {
    glLineWidth(1.0f);
    glBegin(GL_LINES);
    for (size_t i = 0; i < info.size(); ++i) {
      const int parent = info[i].parent;
      if (parent < 0) continue;
      drawLine(rest[static_cast<size_t>(parent)].translation, rest[i].translation, kRestGhost);
    }
    glEnd();
  }

  if (state.showSkeleton) {
    glLineWidth(2.0f);
    glBegin(GL_LINES);
    for (size_t i = 0; i < info.size(); ++i) {
      const int parent = info[i].parent;
      if (parent < 0) continue;
      const Color color = categoryColor(info[i].category);
      drawLine(live[static_cast<size_t>(parent)].translation, live[i].translation, color);
    }
    // Driver links: Momentum anatomical driver -> accessory chain root.
    glLineWidth(3.0f);
    for (const AccessoryChain& chain : model.chains()) {
      if (chain.driverBone < 0 || chain.rootBone < 0) continue;
      drawLine(live[static_cast<size_t>(chain.driverBone)].translation,
               live[static_cast<size_t>(chain.rootBone)].translation, kDriverLink);
    }
    glEnd();

    glLineWidth(2.0f);
    glBegin(GL_LINES);
    for (size_t i = 0; i < info.size(); ++i) {
      const Color color = categoryColor(info[i].category);
      const double size = info[i].category == BoneCategory::AccessoryRoot ? 0.035
                         : info[i].category == BoneCategory::AccessorySimulated ? 0.018
                                                                                : 0.022;
      drawCross(live[i].translation, size, color);
    }
    glEnd();
  }

  if (state.showLimits) {
    drawLimitArcs(model, pose, extras);
  }

  if (state.showWorkspace) {
    glLineWidth(2.5f);
    glBegin(GL_LINES);
    if (extras.hasTarget) {
      Color targetColor = kTarget;
      double targetSize = 0.06;
      if (extras.targetDragging) {
        targetColor = Color{1.00f, 0.75f, 0.10f};
        targetSize = 0.085;
      } else if (extras.targetHovered) {
        targetColor = Color{1.00f, 1.00f, 1.00f};
        targetSize = 0.075;
      }
      drawCross(extras.target, targetSize, targetColor);
    }
    if (extras.hasBalance) {
      const auto& b = extras.balance;
      for (const SupportContact& contact : b.contacts) {
        drawCross(contact.position, 0.04, kContact);
      }
      drawCross(b.centerOfMass, 0.05, kCom);
      drawCross(b.projectedCenterOfMass, 0.045, kProjectedCom);
      drawCross(b.comTarget, 0.05, kComTarget);
      drawCross(b.supportCentroid, 0.05, kSupportCentroid);
      drawLine(b.centerOfMass, b.projectedCenterOfMass, kProjectedCom);
      drawLine(b.projectedCenterOfMass, b.comTarget, kComTarget);
    }
    glEnd();
  }

  glLineWidth(1.0f);
  glEnable(GL_DEPTH_TEST);
  glColor3f(1.0f, 1.0f, 1.0f);
}

}  // namespace rigdemo
