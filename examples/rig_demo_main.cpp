// rig_demo_main.cpp — LabAvatar LabGL showcase demo.
//
// Momentum poses the anatomical rig; KawaiiPhysics simulates accessory chains whose roots are
// driven by Momentum anatomical driver bones. A diagnostic overlay visualizes the separation.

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
#include "ui_kit.h"
#include "vrm_character.h"
#include "vrm_renderer.h"

#include <LabAvatar/AccessoryPhysics.h>
#include <LabAvatar/Diagnostics.h>
#include <LabAvatar/RcsfMapping.h>
#include <LabAvatar/ReconciledPose.h>
#include <LabAvatar/RigModel.h>
#include <LabAvatar/VrmSpring.h>

#include <MomentumLib/Model/SkeletonState.h>
#include <MomentumLib/Pose/BalanceSolver.h>
#include <MomentumLib/Pose/PoseSolver.h>

#include <KawaiiPhysics/Library/CoreTypes.h>

#include <LabCamera/LabCamera.h>
#include <LabCamera/LabCameraHitTest.h>
#include <LabCamera/LabCameraInteraction.h>

#include <labgl/labgl_image.h>
#if __has_include(<labgl/labgl_paths.h>)
#  include <labgl/labgl_paths.h>
#elif __has_include(<labgl_paths.h>)
#  include <labgl_paths.h>
#endif

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace {

constexpr float kOrbitSpeed = 2.0f;
constexpr float kPanTiltSpeed = 1.0f;
constexpr float kCraneSpeed = 2.5f;
constexpr float kDollySpeed = 0.1f;

enum class DemoMode { Rest = 0, Pose = 1, Balance = 2, Motion = 3 };

const char* modeName(DemoMode mode) {
  switch (mode) {
    case DemoMode::Rest: return "rest";
    case DemoMode::Pose: return "pose";
    case DemoMode::Balance: return "balance";
    case DemoMode::Motion: return "motion";
  }
  return "rest";
}

bool parseModeName(const std::string& name, DemoMode& outMode) {
  if (name == "rest") { outMode = DemoMode::Rest; return true; }
  if (name == "pose") { outMode = DemoMode::Pose; return true; }
  if (name == "balance") { outMode = DemoMode::Balance; return true; }
  if (name == "motion" || name == "sway") { outMode = DemoMode::Motion; return true; }
  return false;
}

bool g_stillFailed = false;
bool g_noAnimation = false;
bool g_paused = false;
std::string g_stillPath;
float g_animTime = 0.0f;
float g_characterYawRadians = 0.0f;
float g_characterSpinRateDeg = 0.0f;
double g_sceneTime = 0.0;
double g_preRollTime = 0.0;
double g_groundHeight = 0.0;
bool g_groundEnabled = true;
std::string g_vrmPath;
bool g_probe = false;
bool g_probeVrm = false;
bool g_noVrm = false;
bool g_physicsEnabled = true;
std::string g_modeRequested = "balance";
DemoMode g_demoMode = DemoMode::Balance;
bool g_modeConfigured = false;

bool g_overlayEnabled = true;
bool g_overlayRestGhost = false;
bool g_overlayWorkspace = true;
bool g_overlayLimits = false;

double g_windStrength = 0.0;         // 0..1 procedural wind strength
double g_hairStiffness = 0.0;        // current Kawaii stiffness value (from VRM profile)
double g_skirtStiffness = 0.0;
double g_requestedWind = 0.0;
double g_requestedHairStiffness = -1.0;
double g_requestedSkirtStiffness = -1.0;
std::string g_loadedVrmPath;
LabAvatar::VrmSpringData g_vrmSprings;
std::map<LabAvatar::AccessoryGroup, LabAvatar::SpringGroupProfile> g_springProfiles;
std::string g_springSourceLabel = "springs: defaults";
bool g_hasCustomTarget = false;
Momentum::Vec3 g_customTarget{};

int g_activeSlider = -1;  // 0 wind, 1 hair, 2 skirt
bool g_draggingTarget = false;
lc_v3f g_dragPlanePoint{0.0f, 0.0f, 0.0f};
lc_v3f g_dragPlaneNormal{0.0f, 0.0f, -1.0f};
Momentum::Vec3 g_dragOffset{};

bool g_characterLoaded = false;
bool g_modelReady = false;
bool g_poseReady = false;
bool g_accessoryReady = false;
bool g_rendererReady = false;

demo::VrmCharacter g_character;
demo::VrmRenderer g_renderer;
LabAvatar::RigSource g_source;
LabAvatar::RigModel g_model;
LabAvatar::ReconciledPose g_pose;
LabAvatar::AccessoryPhysics g_accessoryPhysics;
LabAvatar::DiagnosticsSnapshot g_diagnostics;
Momentum::ModelParameters g_initialParams;
Momentum::ModelParameters g_activeParams;
Momentum::PoseSolveResult g_poseSolveResult;
Momentum::BalanceDiagnostics g_balanceDiagnostics;
bool g_hasPoseResult = false;
bool g_hasBalanceDiagnostics = false;
bool g_hasReachTarget = false;
int g_reachHandJoint = -1;
int g_reachHandBone = -1;
Momentum::Vec3 g_reachHandStart{};
Momentum::Vec3 g_reachTarget{};
double g_lastSolveMs = 0.0;
double g_preRollMs = 0.0;
rigdemo::OverlayExtras g_overlayExtras;

lc_camera g_camera{};
lc::InteractionController g_controller;
lc::DefaultHitTester g_hitTester;
lc::InteractionMode g_mode = lc::InteractionMode::Orbit;
bool g_autoOrbit = true;
bool g_mouseDown = false;
float g_mouseX = 0.0f;
float g_mouseY = 0.0f;
std::unique_ptr<lc::Gesture> g_activeGesture;

void syncRendererSkinning();

void printUsage() {
  std::printf(
      "rig_demo_gl / rig_demo_mtl — LabAvatar LabGL demo\n"
      "\n"
      "Usage:\n"
      "  rig_demo_gl [options]\n"
      "\n"
      "Options:\n"
      "  --still PATH       render the first frame to a PNG and exit\n"
      "  --no-animation     disable camera auto-orbit, spin and animation stepping\n"
      "  --vrm PATH         load a VRM character (default from LABAVATAR_DEMO_VRM)\n"
      "  --no-vrm           skip VRM character loading\n"
      "  --mode NAME        rest, pose, balance (default), motion/sway\n"
      "  --time SEC         deterministic 1/60s pre-roll before first frame/probe\n"
      "  --no-physics       do not step Kawaii accessory physics (rigid rooted accessories)\n"
      "  --no-ground        disable ground collision/display\n"
      "  --ground-height Y  ground plane height in VRM meters (default 0.0)\n"
      "  --overlay          enable diagnostic overlay (default)\n"
      "  --no-overlay       disable diagnostic overlay\n"
      "  --rest-ghost       show rest/ghost skeleton in overlay\n"
      "  --no-workspace     hide targets/contacts/CoM markers in overlay\n"
      "  --limits           show joint limit arcs in overlay (or press L)\n"
      "  --probe            load/build/solve/pre-roll, print reconciliation diagnostics, exit\n"
      "  --probe-vrm        load VRM, print character statistics, exit\n"
      "  --wind F           procedural wind strength 0..1 (default 0, slider in UI)\n"
      "  --hair-stiffness F override Kawaii hair stiffness 0..1 (default from VRM spring data)\n"
      "  --skirt-stiffness F override Kawaii skirt stiffness 0..1 (default from VRM spring data)\n"
      "  --target X,Y,Z     override the initial reach constraint target (VRM meters)\n"
      "  --yaw DEG, --spin DEG/SEC\n"
      "  --help, -h         print this help\n"
      "\n"
      "Controls:\n"
      "  left-drag camera interact, scroll dolly\n"
      "  drag red target cross (pose/balance modes) on the view-aligned plane to move constraint\n"
      "  UI sliders: wind strength, hair stiffness, skirt stiffness (when overlay is on)\n"
      "  O / D / C / P      camera Orbit / Dolly / Crane / PanTilt\n"
      "  Left / Right       yaw character +/-15 degrees; T toggle turntable spin\n"
      "  0 / 1 / 2 / 3      modes: rest / pose / balance / motion\n"
      "  M                  cycle modes\n"
      "  V                  toggle diagnostic overlay + control panel\n"
      "  B                  toggle rest/ghost skeleton\n"
      "  X                  toggle workspace/physics markers\n"
      "  L                  toggle joint limit arcs\n"
      "  G                  toggle ground collision/display\n"
      "  Space              pause/resume; R reset camera/yaw; Esc/Q quit\n"
      "\n"
      "Overlay legend: cyan=anatomical Momentum, green=rigid/face/eye/helpers,\n"
      "gray=structural, yellow=accessory root, magenta=accessory simulated,\n"
      "red lines=accessory driver->root links, red cross=target/CoM, green=CoM target,\n"
      "cyan cross=support centroid, white=contacts,\n"
      "limit arcs: pink=X axis, yellow=Y axis, blue=Z axis; white tick=current angle,\n"
      "red tick=current angle outside limit.\n");
}

LabAvatar::RigSource makeRigSource(const demo::VrmCharacter& vrm) {
  LabAvatar::RigSource source;
  source.name = vrm.name;
  std::vector<bool> hasMesh(vrm.bones.size(), false);
  for (const demo::VrmSubmesh& submesh : vrm.submeshes) {
    if (submesh.nodeIndex >= 0 && static_cast<size_t>(submesh.nodeIndex) < hasMesh.size()) {
      hasMesh[static_cast<size_t>(submesh.nodeIndex)] = true;
    }
  }
  source.bones.reserve(vrm.bones.size());
  for (size_t i = 0; i < vrm.bones.size(); ++i) {
    const demo::VrmBone& bone = vrm.bones[i];
    LabAvatar::SourceBone out;
    out.name = bone.name;
    out.parent = bone.parentBone;
    out.translation = {bone.localRest.translation.x, bone.localRest.translation.y,
                       bone.localRest.translation.z};
    out.rotation = {bone.localRest.rotation.x, bone.localRest.rotation.y,
                    bone.localRest.rotation.z, bone.localRest.rotation.w};
    out.scale = (bone.localRest.scale.x + bone.localRest.scale.y + bone.localRest.scale.z) / 3.0;
    out.humanoidName = bone.humanoidName;
    out.isSkinJoint = bone.isSkinJoint;
    out.hasMesh = hasMesh[i];
    source.bones.push_back(std::move(out));
  }
  return source;
}

void lcMatToFloat16(const lc_m44f& m, float out[16]) {
  out[0] = m.x.x; out[1] = m.x.y; out[2] = m.x.z; out[3] = m.x.w;
  out[4] = m.y.x; out[5] = m.y.y; out[6] = m.y.z; out[7] = m.y.w;
  out[8] = m.z.x; out[9] = m.z.y; out[10] = m.z.z; out[11] = m.z.w;
  out[12] = m.w.x; out[13] = m.w.y; out[14] = m.w.z; out[15] = m.w.w;
}

void setupCamera(const lc_camera& cam, int width, int height) {
  const float aspect = height > 0 ? static_cast<float>(width) / static_cast<float>(height) : 1.0f;
  const lc_m44f projection = lc_camera_perspective(&cam, aspect);
  const lc_m44f view = lc_mount_gl_view_transform(&cam.mount);
  float projectionFloat[16];
  float viewFloat[16];
  lcMatToFloat16(projection, projectionFloat);
  lcMatToFloat16(view, viewFloat);
  glMatrixMode(GL_PROJECTION);
  glLoadMatrixf(projectionFloat);
  glMatrixMode(GL_MODELVIEW);
  glLoadMatrixf(viewFloat);
}

void resetCamera() {
  lc_camera_set_defaults(&g_camera);
  g_camera.optics.focal_length.mm = 32.0f;
  g_camera.optics.znear = 0.05f;
  g_camera.optics.zfar = 500.0f;
  g_camera.optics.focus_distance.m = 4.0f;
  lc_v3f target = {0.0f, 0.0f, 0.0f};
  lc_v3f eye = {1.8f, 1.4f, 4.0f};
  if (g_rendererReady) {
    const KawaiiPhysics::Vec3 center = g_renderer.center();
    const double radius = g_renderer.radius();
    target = {static_cast<float>(center.x), static_cast<float>(center.y),
              static_cast<float>(center.z)};
    const double distance = radius * 2.8;
    eye = {static_cast<float>(center.x + radius * 0.15),
           static_cast<float>(center.y + radius * 0.10),
           static_cast<float>(center.z - distance)};
    g_camera.optics.focal_length.mm = 32.0f;
    g_camera.optics.znear = 0.02f;
    g_camera.optics.zfar = 200.0f;
    g_camera.optics.focus_distance.m = static_cast<float>(distance);
  }
  lc_mount_look_at(&g_camera.mount, eye, target, lc_v3f{0.0f, 1.0f, 0.0f});
  g_controller = lc::InteractionController();
  g_controller.setWorldUpConstraint(lc_v3f{0.0f, 1.0f, 0.0f});
  g_controller.setOrbitCenterConstraint(target);
  g_controller.setSpeeds(kOrbitSpeed, kPanTiltSpeed, kCraneSpeed, kDollySpeed);
  g_mode = lc::InteractionMode::Orbit;
  g_mouseDown = false;
  g_activeGesture.reset();
  g_autoOrbit = true;
}

void setColorForFace(int face) {
  static const float colors[6][3] = {
      {0.90f, 0.25f, 0.25f}, {0.25f, 0.85f, 0.35f}, {0.30f, 0.45f, 0.95f},
      {0.90f, 0.85f, 0.25f}, {0.25f, 0.85f, 0.90f}, {0.85f, 0.35f, 0.85f},
  };
  glColor3f(colors[face % 6][0], colors[face % 6][1], colors[face % 6][2]);
}

void drawCube(const KawaiiPhysics::Quat& rotation) {
  static const KawaiiPhysics::Vec3 vertices[8] = {
      {-0.5, -0.5, -0.5}, {0.5, -0.5, -0.5}, {0.5, 0.5, -0.5}, {-0.5, 0.5, -0.5},
      {-0.5, -0.5, 0.5},  {0.5, -0.5, 0.5},  {0.5, 0.5, 0.5},  {-0.5, 0.5, 0.5},
  };
  static const int faces[6][4] = {
      {0, 1, 2, 3}, {4, 5, 6, 7}, {0, 4, 7, 3},
      {1, 5, 6, 2}, {3, 2, 6, 7}, {0, 1, 5, 4},
  };
  glBegin(GL_QUADS);
  for (int face = 0; face < 6; ++face) {
    setColorForFace(face);
    for (int corner = 0; corner < 4; ++corner) {
      const KawaiiPhysics::Vec3 rotated =
          rotation.rotateVector(vertices[faces[face][corner]]);
      glVertex3f(static_cast<float>(rotated.x), static_cast<float>(rotated.y),
                 static_cast<float>(rotated.z));
    }
  }
  glEnd();
}

void drawGroundGrid() {
  if (!g_groundEnabled) return;
  const float groundY = static_cast<float>(g_groundHeight) - 0.002f;
  const float extent = g_rendererReady ? static_cast<float>(g_renderer.radius() * 6.0) : 10.0f;
  glColor3f(0.20f, 0.30f, 0.42f);
  glBegin(GL_LINES);
  for (int i = -10; i <= 10; ++i) {
    const float f = extent * static_cast<float>(i) / 10.0f;
    glVertex3f(f, groundY, -extent);
    glVertex3f(f, groundY, extent);
    glVertex3f(-extent, groundY, f);
    glVertex3f(extent, groundY, f);
  }
  glEnd();
}

void updateAutoOrbit(LabglShowcase& s, float dt) {
  if (!g_autoOrbit || g_mouseDown || g_paused || g_noAnimation || !g_stillPath.empty()) return;
  const float stepDt = dt > 0.0f ? dt : (1.0f / 60.0f);
  const float width = s.fbW > 0 ? static_cast<float>(s.fbW) : 1.0f;
  const float height = s.fbH > 0 ? static_cast<float>(s.fbH) : 1.0f;
  const float screenDelta = 0.20f * stepDt * width / kOrbitSpeed;
  auto orbitGesture = g_controller.beginGesture(g_camera, lc::InteractionMode::Orbit);
  orbitGesture->begin(g_camera, lc_v2f{0.0f, 0.0f}, lc_v2f{width, height});
  orbitGesture->update(g_camera, lc_v2f{screenDelta, 0.0f});
}

void beginDragGesture(LabglShowcase& s) {
  if (g_activeGesture) return;
  const lc_v2f mousePosition{g_mouseX, g_mouseY};
  const lc_v2f viewport{static_cast<float>(s.fbW), static_cast<float>(s.fbH)};
  const lc::HitResult hit = g_hitTester.test(&g_camera, mousePosition, viewport);
  if (hit.hit) g_controller.setOrbitCenterConstraint(hit.point);
  g_activeGesture = g_controller.beginGesture(g_camera, g_mode);
  g_activeGesture->begin(g_camera, mousePosition, viewport);
}

void endDragGesture() {
  if (g_activeGesture) {
    g_activeGesture->end(g_camera);
    g_activeGesture.reset();
  }
}

void applyScrollZoom(LabglShowcase& s, float scrollY) {
  if (scrollY == 0.0f) return;
  auto dollyGesture = g_controller.beginGesture(g_camera, lc::InteractionMode::Dolly);
  const lc_v2f viewport{static_cast<float>(s.fbW), static_cast<float>(s.fbH)};
  dollyGesture->begin(g_camera, lc_v2f{0.0f, 0.0f}, viewport);
  dollyGesture->update(g_camera, lc_v2f{0.0f, -scrollY * 40.0f});
  dollyGesture->end(g_camera);
}

double clampUnit(double value) {
  return std::isfinite(value) ? std::clamp(value, 0.0, 1.0) : 0.0;
}

void mouseToLogical(int fbW, int fbH, float mousePxX, float mousePxY, float& outX, float& outY) {
  const float scale = rigdemo::ui::logicalScale(fbH);
  outX = mousePxX / scale;
  outY = mousePxY / scale;
  (void)fbW;
}

int sliderAt(int fbW, int fbH, float logicalX, float logicalY) {
  if (!g_overlayEnabled || !g_modelReady) return -1;
  const rigdemo::ui::ControlsLayout layout = rigdemo::ui::controlsLayout(fbW, fbH);
  if (rigdemo::ui::contains(layout.windRow, logicalX, logicalY)) return 0;
  if (rigdemo::ui::contains(layout.hairRow, logicalX, logicalY)) return 1;
  if (rigdemo::ui::contains(layout.skirtRow, logicalX, logicalY)) return 2;
  return -1;
}

void applySliderFromLogicalX(int slider, float logicalX, int fbW, int fbH) {
  const rigdemo::ui::ControlsLayout layout = rigdemo::ui::controlsLayout(fbW, fbH);
  const rigdemo::ui::Rect track = slider == 0   ? layout.windTrack
                                : slider == 1   ? layout.hairTrack
                                                : layout.skirtTrack;
  const float t = track.w > 0.0f ? std::clamp((logicalX - track.x) / track.w, 0.0f, 1.0f) : 0.0f;
  if (slider == 0) {
    g_windStrength = static_cast<double>(t);
    if (g_accessoryReady) g_accessoryPhysics.setWindStrength(g_windStrength);
  } else if (slider == 1) {
    g_hairStiffness = static_cast<double>(t);
    if (g_accessoryReady) {
      g_accessoryPhysics.setGroupStiffness(LabAvatar::AccessoryGroup::Hair, g_hairStiffness);
    }
  } else if (slider == 2) {
    g_skirtStiffness = static_cast<double>(t);
    if (g_accessoryReady) {
      g_accessoryPhysics.setGroupStiffness(LabAvatar::AccessoryGroup::Skirt, g_skirtStiffness);
    }
  }
}

void updateSliderFromMouse(int fbW, int fbH) {
  if (g_activeSlider < 0) return;
  float lx = 0.0f;
  float ly = 0.0f;
  mouseToLogical(fbW, fbH, g_mouseX, g_mouseY, lx, ly);
  applySliderFromLogicalX(g_activeSlider, lx, fbW, fbH);
}

void logPhysicsControls() {
  std::printf("rig_demo: physics wind=%.2f hairStiffness=%.3f skirtStiffness=%.3f\n",
              g_windStrength, g_hairStiffness, g_skirtStiffness);
}

bool targetScreenHit(int fbW, int fbH, float mousePxX, float mousePxY) {
  if (!g_hasReachTarget || (g_demoMode != DemoMode::Pose && g_demoMode != DemoMode::Balance)) {
    return false;
  }
  const lc_v2f viewport{static_cast<float>(fbW), static_cast<float>(fbH)};
  const lc_v3f target{static_cast<float>(g_reachTarget.x), static_cast<float>(g_reachTarget.y),
                      static_cast<float>(g_reachTarget.z)};
  const lc_v2f screen = lc_camera_project_to_viewport(&g_camera, lc_v2f{0.0f, 0.0f}, viewport, target);
  const float dx = screen.x - mousePxX;
  const float dy = screen.y - mousePxY;
  const float radius = 34.0f * rigdemo::ui::logicalScale(fbH);
  return dx * dx + dy * dy <= radius * radius;
}

void solveCurrentMode();

bool beginTargetDrag(LabglShowcase& s) {
  const lc_v2f viewport{static_cast<float>(s.fbW), static_cast<float>(s.fbH)};
  const lc_v2f mouse{g_mouseX, g_mouseY};
  g_dragPlanePoint = {static_cast<float>(g_reachTarget.x), static_cast<float>(g_reachTarget.y),
                      static_cast<float>(g_reachTarget.z)};
  g_dragPlaneNormal = lc_rt_forward(&g_camera.mount.transform);
  const lc_hit_result hit =
      lc_camera_hit_test(&g_camera, mouse, viewport, g_dragPlanePoint, g_dragPlaneNormal);
  if (!hit.hit) return false;
  g_dragOffset = {static_cast<double>(hit.point.x) - g_reachTarget.x,
                  static_cast<double>(hit.point.y) - g_reachTarget.y,
                  static_cast<double>(hit.point.z) - g_reachTarget.z};
  g_draggingTarget = true;
  g_autoOrbit = false;
  return true;
}

void updateTargetDrag(LabglShowcase& s) {
  if (!g_draggingTarget) return;
  const lc_v2f viewport{static_cast<float>(s.fbW), static_cast<float>(s.fbH)};
  const lc_v2f mouse{g_mouseX, g_mouseY};
  const lc_hit_result hit =
      lc_camera_hit_test(&g_camera, mouse, viewport, g_dragPlanePoint, g_dragPlaneNormal);
  if (!hit.hit) return;
  const Momentum::Vec3 next{static_cast<double>(hit.point.x) - g_dragOffset.x,
                            static_cast<double>(hit.point.y) - g_dragOffset.y,
                            static_cast<double>(hit.point.z) - g_dragOffset.z};
  g_reachTarget = next;
  g_hasCustomTarget = true;
  g_customTarget = next;
  g_overlayExtras.target = next;
  solveCurrentMode();
}

void endTargetDrag() {
  if (!g_draggingTarget) return;
  g_draggingTarget = false;
  std::printf("rig_demo: target moved to (%.3f, %.3f, %.3f)\n", g_reachTarget.x, g_reachTarget.y,
              g_reachTarget.z);
}

void initReachTarget() {
  g_reachHandJoint = -1;
  g_reachHandBone = -1;
  for (const LabAvatar::BoneInfo& bone : g_model.boneInfo()) {
    if (bone.humanoidName == "leftHand" || bone.humanoidName == "rightHand") {
      g_reachHandJoint = bone.momentumJoint;
      g_reachHandBone = bone.bone;
      if (bone.humanoidName == "leftHand") break;
    }
  }
  if (g_reachHandJoint < 0 || g_reachHandBone < 0) return;
  const Momentum::SkeletonState initial =
      LabAvatar::evaluateMomentumState(g_model, g_initialParams);
  g_reachHandStart =
      initial.jointStates[static_cast<size_t>(g_reachHandJoint)].transform.translation;
  g_reachTarget = g_reachHandStart + Momentum::Vec3{-0.16, 0.32, -0.42};
  if (g_hasCustomTarget) g_reachTarget = g_customTarget;
}

std::vector<Momentum::PoseTarget> makeReachTargets() {
  std::vector<Momentum::PoseTarget> targets;
  if (g_reachHandJoint < 0 || g_reachHandBone < 0) return targets;
  targets.push_back(Momentum::PoseTarget::position(
      g_reachHandJoint, g_reachTarget, Momentum::Vec3{}, 1.0, "reach_cup_hand"));
  return targets;
}

Momentum::PoseSolveOptions makePoseSolveOptions() {
  Momentum::PoseSolveOptions options;
  options.solver.maxIterations = 60;
  options.solver.minIterations = 1;
  options.solver.threshold = 1e-4;
  options.solver.regularization = 1e-4;
  options.solver.lineSearch = true;
  options.enforceLimits = true;
  options.limitWeight = 0.5;
  options.priorWeight = 0.03;
  options.priorTargets = g_initialParams;
  return options;
}

void syncRendererSkinning() {
  if (!g_rendererReady || !g_poseReady) return;
  const auto& live = g_pose.liveComponent();
  std::vector<KawaiiPhysics::Transform> vrmTransforms(g_character.bones.size());
  for (size_t i = 0; i < g_character.bones.size(); ++i) {
    if (i < live.size()) {
      vrmTransforms[i] = LabAvatar::toKawaii(live[i]);
    } else {
      vrmTransforms[i] = g_character.bones[i].componentRest;
    }
  }
  g_renderer.updateSkinning(vrmTransforms);
}

void refreshDiagnostics() {
  if (g_modelReady && g_poseReady) {
    g_diagnostics = LabAvatar::Diagnostics::compute(g_model, g_pose);
  }
}

void solveCurrentMode() {
  if (!g_modelReady || !g_poseReady) return;
  g_activeParams = g_initialParams;
  g_hasPoseResult = false;
  g_hasBalanceDiagnostics = false;
  g_lastSolveMs = 0.0;
  g_overlayExtras.hasTarget = g_hasReachTarget;
  g_overlayExtras.target = g_reachTarget;
  g_overlayExtras.hasBalance = false;

  const Momentum::Character& character = g_model.character();
  const std::vector<Momentum::PoseTarget> targets = makeReachTargets();
  const Momentum::PoseSolveOptions options = makePoseSolveOptions();

  if (g_demoMode == DemoMode::Pose || g_demoMode == DemoMode::Balance) {
    const auto start = std::chrono::steady_clock::now();
    if (g_demoMode == DemoMode::Pose) {
      Momentum::PoseSolver solver(character);
      g_poseSolveResult = solver.solve(g_activeParams, targets, options);
      g_hasPoseResult = true;
    } else {
      Momentum::BalanceSettings settings;
      settings.supportPlane = Momentum::SupportPlane{Momentum::Vec3{0, 1, 0}, g_groundHeight};
      settings.contactHeight = 0.12;
      for (const LabAvatar::BoneInfo& bone : g_model.boneInfo()) {
        if (bone.humanoidName == "leftFoot" || bone.humanoidName == "rightFoot") {
          if (bone.momentumJoint >= 0) settings.supportJoints.push_back(bone.momentumJoint);
        }
      }
      settings.plantSupportContacts = true;
      settings.comWeight = 6.0;
      settings.supportPlantWeight = 3.0;
      settings.projectComToSupportCenter = true;
      settings.projectComToSupportPlane = true;
      Momentum::BalanceSolver solver(character);
      g_poseSolveResult = solver.solve(g_activeParams, targets, settings, options,
                                       &g_balanceDiagnostics);
      g_hasPoseResult = true;
      g_hasBalanceDiagnostics = true;
      g_overlayExtras.hasBalance = true;
      g_overlayExtras.balance = g_balanceDiagnostics;
    }
    const auto end = std::chrono::steady_clock::now();
    g_lastSolveMs = std::chrono::duration<double, std::milli>(end - start).count();
    g_pose.applyMomentumState(g_model,
                              LabAvatar::evaluateMomentumState(g_model, g_activeParams));
  }
  refreshDiagnostics();
  syncRendererSkinning();
}

void configureMode(DemoMode mode) {
  if (!g_modelReady || !g_poseReady) return;
  g_demoMode = mode;
  g_modeConfigured = true;
  g_sceneTime = 0.0;
  g_activeParams = g_initialParams;
  g_hasPoseResult = false;
  g_hasBalanceDiagnostics = false;
  g_hasReachTarget = false;
  g_lastSolveMs = 0.0;
  g_overlayExtras = rigdemo::OverlayExtras{};
  g_overlayExtras.mode = modeName(mode);
  g_pose.reset();
  g_pose.applyMomentumState(g_model,
                            LabAvatar::evaluateMomentumState(g_model, g_initialParams));

  initReachTarget();
  g_hasReachTarget = g_reachHandJoint >= 0 && g_reachHandBone >= 0;
  g_overlayExtras.hasTarget = g_hasReachTarget;
  g_overlayExtras.target = g_reachTarget;
  solveCurrentMode();

  if (g_accessoryReady) g_accessoryPhysics.reset();
  g_pose.setLiveFromBase();
  refreshDiagnostics();
  syncRendererSkinning();
}

void stepCharacterFrame(double deltaTime) {
  if (!g_modelReady || !g_poseReady) return;
  if (deltaTime > 0.1) deltaTime = 0.1;
  g_sceneTime += deltaTime;

  if (g_demoMode == DemoMode::Motion) {
    Momentum::ModelParameters params = g_initialParams;
    auto setParam = [&](const char* name, double value) {
      const auto& names = g_model.character().parameterTransform.names;
      for (size_t i = 0; i < names.size(); ++i) {
        if (names[i] == name) {
          params[i] = value;
          return;
        }
      }
    };
    const double t = g_sceneTime;
    setParam("spine_ry", 0.18 * std::sin(2.0 * t));
    setParam("chest_ry", 0.12 * std::sin(2.0 * t + 0.4));
    setParam("head_ry", 0.14 * std::sin(1.6 * t));
    setParam("leftUpperArm_rx", 0.28 * std::sin(2.4 * t));
    setParam("rightUpperArm_rx", -0.28 * std::sin(2.4 * t));
    setParam("leftUpperLeg_rx", 0.14 * std::sin(2.0 * t));
    setParam("rightUpperLeg_rx", -0.14 * std::sin(2.0 * t));
    g_activeParams = params;
    g_pose.applyMomentumState(g_model,
                              LabAvatar::evaluateMomentumState(g_model, g_activeParams));
  }

  if (g_physicsEnabled && g_accessoryReady) {
    g_accessoryPhysics.step(g_model, g_pose, g_sceneTime, deltaTime, nullptr);
  } else {
    g_pose.setLiveFromBase();
  }
  refreshDiagnostics();
  syncRendererSkinning();
}

void preRollCharacter(double seconds) {
  if (!g_modelReady || seconds <= 0.0) return;
  const double fixedDt = 1.0 / 60.0;
  double remaining = seconds;
  while (remaining > 1e-9) {
    const double dt = remaining < fixedDt ? remaining : fixedDt;
    stepCharacterFrame(dt);
    remaining -= dt;
  }
}

void printModeProbe() {
  refreshDiagnostics();
  std::printf("rig_demo: mode=%s solveMs=%.2f preRollMs=%.2f physics=%s overlay=%s\n",
              modeName(g_demoMode), g_lastSolveMs, g_preRollMs,
              (g_physicsEnabled && g_accessoryReady) ? "on" : "off",
              g_overlayEnabled ? "on" : "off");
  if (g_hasReachTarget) {
    std::printf("  reach: handBone=%s joint=%d start=(%.3f,%.3f,%.3f) target=(%.3f,%.3f,%.3f)\n",
                g_reachHandBone >= 0 ? g_model.boneInfo()[static_cast<size_t>(g_reachHandBone)].name.c_str()
                                     : "none",
                g_reachHandJoint, g_reachHandStart.x, g_reachHandStart.y, g_reachHandStart.z,
                g_reachTarget.x, g_reachTarget.y, g_reachTarget.z);
  }
  if (g_hasPoseResult) {
    std::printf("  solver: error=%.6g iterations=%d converged=%d maxTargetError=%.6g\n",
                g_poseSolveResult.solver.error, g_poseSolveResult.solver.iterations,
                g_poseSolveResult.solver.converged ? 1 : 0, g_poseSolveResult.maxTargetError);
  }
  if (g_hasBalanceDiagnostics) {
    std::printf("  balance: contacts=%zu com=(%.3f,%.3f,%.3f) projectedCom=(%.3f,%.3f,%.3f) "
                "comTarget=(%.3f,%.3f,%.3f) supportCentroid=(%.3f,%.3f,%.3f) "
                "comError=%.6g supportError=%.6g\n",
                g_balanceDiagnostics.contacts.size(), g_balanceDiagnostics.centerOfMass.x,
                g_balanceDiagnostics.centerOfMass.y, g_balanceDiagnostics.centerOfMass.z,
                g_balanceDiagnostics.projectedCenterOfMass.x,
                g_balanceDiagnostics.projectedCenterOfMass.y,
                g_balanceDiagnostics.projectedCenterOfMass.z, g_balanceDiagnostics.comTarget.x,
                g_balanceDiagnostics.comTarget.y, g_balanceDiagnostics.comTarget.z,
                g_balanceDiagnostics.supportCentroid.x, g_balanceDiagnostics.supportCentroid.y,
                g_balanceDiagnostics.supportCentroid.z, g_balanceDiagnostics.comError,
                g_balanceDiagnostics.supportError);
  }
  std::printf("  physicsControls: wind=%.3f hairStiffness=%.3f skirtStiffness=%.3f source=%s\n",
              g_windStrength, g_hairStiffness, g_skirtStiffness, g_springSourceLabel.c_str());
  for (const auto& entry : g_springProfiles) {
    const LabAvatar::SpringGroupProfile& p = entry.second;
    std::printf("  springProfile[%s]: vrmGroups=%d chains=%d vrmStiffness=%.4f vrmDrag=%.4f "
                "vrmGravity=%.4f vrmHitRadius=%.4f -> kawaiiStiffness=%.4f kawaiiDamping=%.4f "
                "kawaiiRadius=%.4f\n",
                LabAvatar::toString(p.group), p.vrmGroupCount, p.chainCount, p.vrmStiffness,
                p.vrmDragForce, p.vrmGravityPower, p.vrmHitRadius, p.kawaiiStiffness,
                p.kawaiiDamping, p.kawaiiRadius);
  }
  std::printf("%s", LabAvatar::Diagnostics::formatProbe(g_model, g_pose, g_diagnostics).c_str());
}

bool onInit(LabglShowcase& s) {
  if (g_characterLoaded) {
    std::string error;
    if (g_renderer.init(g_character, error)) {
      g_rendererReady = true;
      syncRendererSkinning();
    } else {
      std::fprintf(stderr, "rig_demo: VRM renderer init failed: %s\n", error.c_str());
    }
  }
  const std::string fontPath = labgl_resolvePath("fonts/CascadiaMono.ttf");
  if (!rigdemo::ui::initFonts(fontPath)) {
    std::fprintf(stderr, "rig_demo: UI font not found (looked for %s); panel text disabled\n",
                 fontPath.c_str());
  }
  resetCamera();
  g_controller.setViewport(static_cast<float>(s.fbW), static_cast<float>(s.fbH));
  glEnable(GL_DEPTH_TEST);
  glDepthFunc(GL_LEQUAL);
  return true;
}

void onShutdown(LabglShowcase&) {
  rigdemo::ui::shutdownFonts();
  g_renderer.shutdown();
  g_rendererReady = false;
}

void onResize(LabglShowcase& s) {
  g_controller.setViewport(static_cast<float>(s.fbW), static_cast<float>(s.fbH));
}

void onEvent(LabglShowcase& s, const RGFW_event& event) {
  switch (event.type) {
    case RGFW_keyPressed:
      switch (event.key.value) {
        case RGFW_keyQ:
        case RGFW_keyEscape:
          s.stop = true;
          break;
        case RGFW_keyO: g_mode = lc::InteractionMode::Orbit; break;
        case RGFW_keyD: g_mode = lc::InteractionMode::Dolly; break;
        case RGFW_keyC: g_mode = lc::InteractionMode::Crane; break;
        case RGFW_keyP: g_mode = lc::InteractionMode::PanTilt; break;
        case RGFW_keyLeft:
          g_characterYawRadians -= static_cast<float>(KawaiiPhysics::degreesToRadians(15.0));
          break;
        case RGFW_keyRight:
          g_characterYawRadians += static_cast<float>(KawaiiPhysics::degreesToRadians(15.0));
          break;
        case RGFW_keyT:
          g_characterSpinRateDeg = g_characterSpinRateDeg == 0.0f ? 60.0f : 0.0f;
          break;
        case RGFW_key0:
          configureMode(DemoMode::Rest);
          printModeProbe();
          break;
        case RGFW_key1:
          configureMode(DemoMode::Pose);
          printModeProbe();
          break;
        case RGFW_key2:
          configureMode(DemoMode::Balance);
          printModeProbe();
          break;
        case RGFW_key3:
          configureMode(DemoMode::Motion);
          printModeProbe();
          break;
        case RGFW_keyM: {
          const int next = (static_cast<int>(g_demoMode) + 1) % 4;
          configureMode(static_cast<DemoMode>(next));
          printModeProbe();
          break;
        }
        case RGFW_keyV:
          g_overlayEnabled = !g_overlayEnabled;
          std::printf("rig_demo: overlay=%s\n", g_overlayEnabled ? "on" : "off");
          break;
        case RGFW_keyB:
          g_overlayRestGhost = !g_overlayRestGhost;
          std::printf("rig_demo: rest ghost=%s\n", g_overlayRestGhost ? "on" : "off");
          break;
        case RGFW_keyX:
          g_overlayWorkspace = !g_overlayWorkspace;
          std::printf("rig_demo: workspace markers=%s\n", g_overlayWorkspace ? "on" : "off");
          break;
        case RGFW_keyL:
          g_overlayLimits = !g_overlayLimits;
          std::printf("rig_demo: limit arcs=%s\n", g_overlayLimits ? "on" : "off");
          break;
        case RGFW_keyG:
          g_groundEnabled = !g_groundEnabled;
          if (g_accessoryReady) {
            g_accessoryPhysics.setGround(g_groundEnabled, g_groundHeight);
          }
          std::printf("rig_demo: ground=%s height=%.2f\n",
                      g_groundEnabled ? "on" : "off", g_groundHeight);
          break;
        case RGFW_keySpace:
          g_paused = !g_paused;
          break;
        case RGFW_keyR:
          resetCamera();
          g_characterYawRadians = 0.0f;
          g_characterSpinRateDeg = 0.0f;
          break;
        default:
          break;
      }
      break;
    case RGFW_mouseButtonPressed:
      if (event.button.value == RGFW_mouseLeft) {
        float lx = 0.0f;
        float ly = 0.0f;
        mouseToLogical(s.fbW, s.fbH, g_mouseX, g_mouseY, lx, ly);
        const int slider = sliderAt(s.fbW, s.fbH, lx, ly);
        if (slider >= 0) {
          g_activeSlider = slider;
          applySliderFromLogicalX(slider, lx, s.fbW, s.fbH);
          g_autoOrbit = false;
          break;
        }
        if (g_overlayEnabled && targetScreenHit(s.fbW, s.fbH, g_mouseX, g_mouseY) &&
            beginTargetDrag(s)) {
          break;
        }
        if (!g_mouseDown) {
          g_autoOrbit = false;
          g_mouseDown = true;
          beginDragGesture(s);
        }
      }
      break;
    case RGFW_mouseButtonReleased:
      if (event.button.value == RGFW_mouseLeft) {
        if (g_activeSlider >= 0) {
          g_activeSlider = -1;
          logPhysicsControls();
        } else if (g_draggingTarget) {
          endTargetDrag();
        } else if (g_mouseDown) {
          g_mouseDown = false;
          endDragGesture();
        }
      }
      break;
    case RGFW_mousePosChanged: {
      const float scaleX = s.winW > 0 ? static_cast<float>(s.fbW) / static_cast<float>(s.winW) : 1.0f;
      const float scaleY = s.winH > 0 ? static_cast<float>(s.fbH) / static_cast<float>(s.winH) : 1.0f;
      g_mouseX = static_cast<float>(event.mouse.x) * scaleX;
      g_mouseY = static_cast<float>(event.mouse.y) * scaleY;
      if (g_activeSlider >= 0) {
        updateSliderFromMouse(s.fbW, s.fbH);
      } else if (g_draggingTarget) {
        updateTargetDrag(s);
      } else if (g_mouseDown && g_activeGesture && g_activeGesture->isInitialized()) {
        g_activeGesture->update(g_camera, lc_v2f{g_mouseX, g_mouseY});
      }
      break;
    }
    case RGFW_mouseScroll:
      g_autoOrbit = false;
      applyScrollZoom(s, event.delta.y);
      break;
    default:
      break;
  }
}

void onFrame(LabglShowcase& s, float dt) {
  if (!g_paused && !g_noAnimation) {
    g_animTime += dt;
    g_characterYawRadians +=
        static_cast<float>(KawaiiPhysics::degreesToRadians(g_characterSpinRateDeg)) * dt;
    stepCharacterFrame(static_cast<double>(dt));
  }
  updateAutoOrbit(s, dt);
  g_controller.setViewport(static_cast<float>(s.fbW), static_cast<float>(s.fbH));

  glViewport(0, 0, s.fbW, s.fbH);
  glClearColor(0.07f, 0.08f, 0.12f, 1.0f);
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

  setupCamera(g_camera, s.fbW, s.fbH);
  drawGroundGrid();

  if (g_rendererReady) {
    const KawaiiPhysics::Vec3 center = g_renderer.center();
    glPushMatrix();
    glTranslatef(static_cast<float>(center.x), 0.0f, static_cast<float>(center.z));
    glRotatef(static_cast<float>(g_characterYawRadians * 180.0 / KawaiiPhysics::kPi), 0.0f, 1.0f, 0.0f);
    glTranslatef(static_cast<float>(-center.x), 0.0f, static_cast<float>(-center.z));
    g_renderer.draw();
    glPopMatrix();
  } else {
    const double angle = static_cast<double>(g_animTime) * 0.65 + 0.6;
    const double tilt = static_cast<double>(g_animTime) * 0.30;
    const KawaiiPhysics::Quat spin =
        KawaiiPhysics::Quat::fromAxisAngle(KawaiiPhysics::Vec3{0.25, 1.0, 0.15}, angle);
    const KawaiiPhysics::Quat tiltRotation =
        KawaiiPhysics::Quat::fromAxisAngle(KawaiiPhysics::Vec3::axisX(), tilt);
    drawCube((tiltRotation * spin).normalized());
  }

  if (g_overlayEnabled && g_modelReady && g_poseReady) {
    g_overlayExtras.targetDragging = g_draggingTarget;
    g_overlayExtras.targetHovered =
        !g_draggingTarget && targetScreenHit(s.fbW, s.fbH, g_mouseX, g_mouseY);
    g_overlayExtras.parameters = &g_activeParams;
    rigdemo::OverlayState overlayState;
    overlayState.showSkeleton = true;
    overlayState.showRestGhost = g_overlayRestGhost;
    overlayState.showWorkspace = g_overlayWorkspace;
    overlayState.showLimits = g_overlayLimits;
    rigdemo::drawOverlay(g_model, g_pose, g_diagnostics, g_overlayExtras, overlayState);
  }
  if (g_overlayEnabled && g_modelReady) {
    float lx = 0.0f;
    float ly = 0.0f;
    mouseToLogical(s.fbW, s.fbH, g_mouseX, g_mouseY, lx, ly);
    const int hovered = sliderAt(s.fbW, s.fbH, lx, ly);
    char status[160];
    std::snprintf(status, sizeof(status), "mode=%s  limits=%s  target=(%.2f, %.2f, %.2f)",
                  modeName(g_demoMode), g_overlayLimits ? "on" : "off", g_reachTarget.x,
                  g_reachTarget.y, g_reachTarget.z);
    rigdemo::ui::beginFrame(s.fbW, s.fbH);
    rigdemo::ui::drawControlsPanel(s.fbW, s.fbH, g_windStrength, g_hairStiffness, g_skirtStiffness,
                                   g_springSourceLabel, status, g_activeSlider, hovered);
    rigdemo::ui::endFrame();
  }

  if (!g_stillPath.empty()) {
    const bool ok = labgl_screenshotPNG(g_stillPath.c_str(), 0, 0, s.fbW, s.fbH);
    if (ok) {
      std::printf("rig_demo: wrote %s (%dx%d)\n", g_stillPath.c_str(), s.fbW, s.fbH);
    } else {
      std::fprintf(stderr, "rig_demo: failed to write '%s'\n", g_stillPath.c_str());
      g_stillFailed = true;
    }
    s.stop = true;
  }
}

bool parseArgs(int argc, char** argv) {
  for (int index = 1; index < argc; ++index) {
    const char* arg = argv[index];
    if (std::strcmp(arg, "--help") == 0 || std::strcmp(arg, "-h") == 0) {
      printUsage();
      std::exit(0);
    } else if (std::strcmp(arg, "--still") == 0) {
      if (index + 1 >= argc) { std::fprintf(stderr, "rig_demo: --still requires a path\n"); return false; }
      g_stillPath = argv[++index];
    } else if (std::strcmp(arg, "--no-animation") == 0) {
      g_noAnimation = true;
    } else if (std::strcmp(arg, "--vrm") == 0) {
      if (index + 1 >= argc) { std::fprintf(stderr, "rig_demo: --vrm requires a path\n"); return false; }
      g_vrmPath = argv[++index];
    } else if (std::strcmp(arg, "--no-vrm") == 0) {
      g_noVrm = true;
    } else if (std::strcmp(arg, "--mode") == 0) {
      if (index + 1 >= argc) { std::fprintf(stderr, "rig_demo: --mode requires a name\n"); return false; }
      g_modeRequested = argv[++index];
      DemoMode parsed = DemoMode::Balance;
      if (!parseModeName(g_modeRequested, parsed)) {
        std::fprintf(stderr, "rig_demo: unknown mode '%s'\n", g_modeRequested.c_str());
        return false;
      }
    } else if (std::strcmp(arg, "--time") == 0) {
      if (index + 1 >= argc) { std::fprintf(stderr, "rig_demo: --time requires seconds\n"); return false; }
      g_preRollTime = std::atof(argv[++index]);
    } else if (std::strcmp(arg, "--no-physics") == 0) {
      g_physicsEnabled = false;
    } else if (std::strcmp(arg, "--no-ground") == 0) {
      g_groundEnabled = false;
    } else if (std::strcmp(arg, "--ground-height") == 0) {
      if (index + 1 >= argc) { std::fprintf(stderr, "rig_demo: --ground-height requires meters\n"); return false; }
      g_groundHeight = std::atof(argv[++index]);
    } else if (std::strcmp(arg, "--overlay") == 0) {
      g_overlayEnabled = true;
    } else if (std::strcmp(arg, "--no-overlay") == 0) {
      g_overlayEnabled = false;
    } else if (std::strcmp(arg, "--rest-ghost") == 0) {
      g_overlayRestGhost = true;
    } else if (std::strcmp(arg, "--no-workspace") == 0) {
      g_overlayWorkspace = false;
    } else if (std::strcmp(arg, "--limits") == 0) {
      g_overlayLimits = true;
    } else if (std::strcmp(arg, "--no-limits") == 0) {
      g_overlayLimits = false;
    } else if (std::strcmp(arg, "--probe") == 0) {
      g_probe = true;
    } else if (std::strcmp(arg, "--probe-vrm") == 0) {
      g_probeVrm = true;
    } else if (std::strcmp(arg, "--wind") == 0) {
      if (index + 1 >= argc) { std::fprintf(stderr, "rig_demo: --wind requires 0..1 strength\n"); return false; }
      g_requestedWind = std::atof(argv[++index]);
    } else if (std::strcmp(arg, "--hair-stiffness") == 0) {
      if (index + 1 >= argc) { std::fprintf(stderr, "rig_demo: --hair-stiffness requires 0..1\n"); return false; }
      g_requestedHairStiffness = std::atof(argv[++index]);
    } else if (std::strcmp(arg, "--skirt-stiffness") == 0) {
      if (index + 1 >= argc) { std::fprintf(stderr, "rig_demo: --skirt-stiffness requires 0..1\n"); return false; }
      g_requestedSkirtStiffness = std::atof(argv[++index]);
    } else if (std::strcmp(arg, "--target") == 0) {
      if (index + 1 >= argc) { std::fprintf(stderr, "rig_demo: --target requires X,Y,Z\n"); return false; }
      double x = 0.0, y = 0.0, z = 0.0;
      if (std::sscanf(argv[++index], "%lf,%lf,%lf", &x, &y, &z) != 3) {
        std::fprintf(stderr, "rig_demo: --target expects X,Y,Z in meters\n");
        return false;
      }
      g_customTarget = Momentum::Vec3{x, y, z};
      g_hasCustomTarget = true;
    } else if (std::strcmp(arg, "--yaw") == 0) {
      if (index + 1 >= argc) { std::fprintf(stderr, "rig_demo: --yaw requires degrees\n"); return false; }
      g_characterYawRadians =
          static_cast<float>(KawaiiPhysics::degreesToRadians(std::atof(argv[++index])));
    } else if (std::strcmp(arg, "--spin") == 0) {
      if (index + 1 >= argc) { std::fprintf(stderr, "rig_demo: --spin requires degrees/second\n"); return false; }
      g_characterSpinRateDeg = static_cast<float>(std::atof(argv[++index]));
    } else {
      std::fprintf(stderr, "rig_demo: unknown option '%s'\n", arg);
      return false;
    }
  }
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  if (!parseArgs(argc, argv)) {
    printUsage();
    return 1;
  }
#ifndef LABAVATAR_DEMO_VRM_PATH
#define LABAVATAR_DEMO_VRM_PATH ""
#endif
  if (!g_noVrm) {
    const std::string path = g_vrmPath.empty() ? std::string(LABAVATAR_DEMO_VRM_PATH) : g_vrmPath;
    if (path.empty()) {
      std::fprintf(stderr,
                   "rig_demo: no VRM asset configured; pass --vrm PATH or configure "
                   "-DLABAVATAR_DEMO_VRM=/path/to/character.vrm\n");
      if (g_probe || g_probeVrm) return 1;
    } else {
      std::string error;
      if (!g_character.load(path, error)) {
        std::fprintf(stderr, "rig_demo: failed to load VRM '%s': %s\n", path.c_str(), error.c_str());
        if (g_probe || g_probeVrm) return 1;
      } else {
        g_characterLoaded = true;
        g_loadedVrmPath = path;
        const demo::VrmCharacterSummary summary = g_character.summary();
        std::printf("rig_demo: loaded VRM '%s' from %s\n"
                    "  submeshes=%zu vertices=%zu triangles=%zu bones=%zu humanoid=%zu\n",
                    summary.name.c_str(), path.c_str(), summary.submeshCount, summary.vertexCount,
                    summary.triangleCount, summary.boneCount, summary.humanoidCount);
      }
    }
  }

  if (g_characterLoaded) {
    std::string error;
    g_source = makeRigSource(g_character);
    if (!g_model.build(g_source, error)) {
      std::fprintf(stderr, "rig_demo: RigModel build failed: %s\n", error.c_str());
      return 1;
    }
    g_modelReady = true;
    g_initialParams = g_model.initialParameters();
    g_activeParams = g_initialParams;
    if (!g_pose.init(g_model)) {
      std::fprintf(stderr, "rig_demo: ReconciledPose init failed\n");
      return 1;
    }
    g_poseReady = true;
    g_pose.applyMomentumState(g_model,
                              LabAvatar::evaluateMomentumState(g_model, g_initialParams));
    if (!g_accessoryPhysics.initialize(g_model, g_pose, error)) {
      std::fprintf(stderr, "rig_demo: AccessoryPhysics init failed: %s\n", error.c_str());
      return 1;
    }
    g_accessoryReady = true;
    g_accessoryPhysics.setGround(g_groundEnabled, g_groundHeight);

    // Seed accessory spring settings from the VRM's spring/secondary-animation data when
    // available; fall back to the library's default group profiles otherwise.
    g_springProfiles.clear();
    g_springSourceLabel = "springs: defaults";
    if (!g_loadedVrmPath.empty()) {
      std::string springError;
      if (g_vrmSprings.load(g_loadedVrmPath, springError)) {
        std::string deriveError;
        if (LabAvatar::deriveSpringProfiles(g_vrmSprings, g_model, g_springProfiles, deriveError)) {
          for (const auto& entry : g_springProfiles) {
            const LabAvatar::SpringGroupProfile& p = entry.second;
            g_accessoryPhysics.setGroupStiffness(p.group, p.kawaiiStiffness);
            g_accessoryPhysics.setGroupDamping(p.group, p.kawaiiDamping);
            g_accessoryPhysics.setGroupRadius(p.group, p.kawaiiRadius);
          }
          g_springSourceLabel = "springs: VRM (" + std::to_string(g_vrmSprings.groups.size()) +
                                " groups)";
          std::printf("rig_demo: VRM spring data format=%s groups=%zu colliderGroups=%d colliders=%d\n",
                      g_vrmSprings.format.c_str(), g_vrmSprings.groups.size(),
                      g_vrmSprings.colliderGroupCount, g_vrmSprings.colliderCount);
          for (const auto& entry : g_springProfiles) {
            const LabAvatar::SpringGroupProfile& p = entry.second;
            std::printf("rig_demo: spring profile %s: vrmGroups=%d chains=%d vrmStiffness=%.3f "
                        "vrmDrag=%.3f vrmGravity=%.3f vrmHitRadius=%.4f -> kawaiiStiffness=%.3f "
                        "kawaiiDamping=%.3f kawaiiRadius=%.4f\n",
                        LabAvatar::toString(p.group), p.vrmGroupCount, p.chainCount,
                        p.vrmStiffness, p.vrmDragForce, p.vrmGravityPower, p.vrmHitRadius,
                        p.kawaiiStiffness, p.kawaiiDamping, p.kawaiiRadius);
          }
        } else {
          std::printf("rig_demo: VRM spring data present but not mapped (%s); using default profiles\n",
                      deriveError.c_str());
        }
      } else {
        std::printf("rig_demo: VRM spring data unavailable (%s); using default profiles\n",
                    springError.c_str());
      }
    }
    // Adopt current group values into UI state, then apply CLI overrides.
    for (const auto& summary : g_accessoryPhysics.groupSummaries()) {
      if (summary.group == LabAvatar::AccessoryGroup::Hair) g_hairStiffness = summary.stiffness;
      if (summary.group == LabAvatar::AccessoryGroup::Skirt) g_skirtStiffness = summary.stiffness;
    }
    if (g_requestedHairStiffness >= 0.0) {
      g_hairStiffness = clampUnit(g_requestedHairStiffness);
      g_accessoryPhysics.setGroupStiffness(LabAvatar::AccessoryGroup::Hair, g_hairStiffness);
    }
    if (g_requestedSkirtStiffness >= 0.0) {
      g_skirtStiffness = clampUnit(g_requestedSkirtStiffness);
      g_accessoryPhysics.setGroupStiffness(LabAvatar::AccessoryGroup::Skirt, g_skirtStiffness);
    }
    g_windStrength = clampUnit(g_requestedWind);
    g_accessoryPhysics.setWindStrength(g_windStrength);

    const LabAvatar::RigCounts counts = g_model.counts();
    std::printf("rig_demo: reconciled %s: bones=%d anatomical=%d (bodyParams=%d) rigidExtra=%d "
                "structural=%d accessoryRoots=%d accessorySimulated=%d chains=%d "
                "momentumJoints=%d momentumParams=%d\n",
                g_model.sourceName().c_str(), counts.totalBones, counts.anatomical,
                counts.anatomicalParameterized, counts.rigidExtra, counts.structural,
                counts.accessoryRoots, counts.accessorySimulated, counts.chainCount,
                counts.momentumJoints, counts.momentumParameters);
    std::printf("rig_demo: RCSF mapping commit=%s canonical=%zu vrmMapped=%zu momentumMapped=%zu\n",
                std::string(LabAvatar::RcsfMapping::sourceCommit()).c_str(),
                LabAvatar::RcsfMapping::instance().canonicalCount(),
                LabAvatar::RcsfMapping::instance().vrmMappedCount(),
                LabAvatar::RcsfMapping::instance().momentumMappedCount());

    DemoMode requested = DemoMode::Balance;
    parseModeName(g_modeRequested, requested);
    configureMode(requested);

    if (g_probe || g_probeVrm) {
      if (!g_probeVrm) {
        const auto start = std::chrono::steady_clock::now();
        preRollCharacter(g_preRollTime);
        const auto end = std::chrono::steady_clock::now();
        g_preRollMs = std::chrono::duration<double, std::milli>(end - start).count();
        refreshDiagnostics();
        printModeProbe();
      }
      return 0;
    }
    preRollCharacter(g_preRollTime);
  } else if (g_probe || g_probeVrm) {
    return 1;
  }

  LabglShowcase showcase{};
  showcase.title = "LabAvatar LabGL Demo";
  showcase.width = 1280;
  showcase.height = 800;
  showcase.setExitKey = false;
  showcase.init = onInit;
  showcase.resize = onResize;
  showcase.event = onEvent;
  showcase.frame = onFrame;
  showcase.shutdown = onShutdown;

  const int rc = labgl_showcase_run(showcase, argc, argv);
  if (rc != 0) return rc;
  return g_stillFailed ? 1 : 0;
}
