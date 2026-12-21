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

#include <labgl/labgl_dispatch.h>
#include <labgl/labgl_redefine.h>

#include <cmath>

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

}  // namespace

void drawOverlay(const RigModel& model,
                 const ReconciledPose& pose,
                 const DiagnosticsSnapshot& diagnostics,
                 const OverlayExtras& extras,
                 const OverlayState& state) {
  (void)diagnostics;
  if (!state.showSkeleton && !state.showRestGhost && !state.showWorkspace) return;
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
