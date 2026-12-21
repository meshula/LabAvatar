// demo_main.cpp — MomentumLib LabGL showcase demo harness.

#define GL_SILENCE_DEPRECATION
#define RGFWDEF

#if defined(LABGL_BACKEND_METAL) || defined(LABGL_BACKEND_VULKAN)
#  define RGFW_NO_GL_HEADER
#else
#  define RGFW_OPENGL
#  define RGFW_NO_GL_HEADER
#endif

#include "showcase_host.h"
#include "vrm_character.h"
#include "vrm_model.h"
#include "vrm_renderer.h"

#include <KawaiiBridge.h>
#include <MomentumLib/Model/Character.h>
#include <MomentumLib/Model/SkeletonState.h>
#include <MomentumLib/Pose/BalanceSolver.h>
#include <MomentumLib/Pose/PoseSolver.h>

#include <KawaiiPhysics/Library/CoreTypes.h>

#include <LabCamera/LabCamera.h>
#include <LabCamera/LabCameraHitTest.h>
#include <LabCamera/LabCameraInteraction.h>

#include <labgl/labgl_image.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

namespace {

constexpr float kOrbitSpeed = 2.0f;

enum class DemoMode { Rest = 0, Pose = 1, Balance = 2, Ragdoll = 3, PhysicsAware = 4 };

const char* modeName(DemoMode mode) {
  switch (mode) {
    case DemoMode::Rest: return "rest";
    case DemoMode::Pose: return "pose";
    case DemoMode::Balance: return "balance";
    case DemoMode::Ragdoll: return "ragdoll";
    case DemoMode::PhysicsAware: return "physics-aware";
  }
  return "rest";
}

bool parseModeName(const std::string& name, DemoMode& outMode) {
  if (name == "rest") { outMode = DemoMode::Rest; return true; }
  if (name == "pose") { outMode = DemoMode::Pose; return true; }
  if (name == "balance") { outMode = DemoMode::Balance; return true; }
  if (name == "ragdoll") { outMode = DemoMode::Ragdoll; return true; }
  if (name == "physics-aware" || name == "physics") {
    outMode = DemoMode::PhysicsAware;
    return true;
  }
  return false;
}
constexpr float kPanTiltSpeed = 1.0f;
constexpr float kCraneSpeed = 2.5f;
constexpr float kDollySpeed = 0.1f;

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
bool g_characterLoaded = false;
bool g_poseReady = false;
bool g_rendererReady = false;
std::string g_modeRequested = "balance";
DemoMode g_demoMode = DemoMode::Balance;
bool g_modeConfigured = false;
demo::VrmCharacter g_character;
demo::VrmModelAdapter g_model;
demo::VrmRenderer g_renderer;
Momentum::KawaiiBridge::PoseAdapter g_pose;
Momentum::SkeletonState g_initialState;
Momentum::KawaiiBridge::PhysicsBridge g_physicsBridge;
bool g_physicsBridgeReady = false;
Momentum::ModelParameters g_initialParams;
Momentum::ModelParameters g_activeParams;
Momentum::PoseSolveResult g_poseSolveResult;
Momentum::BalanceDiagnostics g_balanceDiagnostics;
bool g_hasPoseResult = false;
bool g_hasBalanceDiagnostics = false;
double g_lastSolveMs = 0.0;
double g_preRollMs = 0.0;
Momentum::Vec3 g_reachHandStart{};
Momentum::Vec3 g_reachTarget{};
int g_reachHandJoint = -1;
int g_reachTargetCount = 0;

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
      "momentum_demo_gl / momentum_demo_mtl — MomentumLib LabGL showcase demo\n"
      "\n"
      "Usage:\n"
      "  momentum_demo_gl [options]\n"
      "\n"
      "Options:\n"
      "  --still PATH      render the first frame to a PNG and exit\n"
      "  --no-animation    disable camera auto-orbit, character spin and fallback cube rotation\n"
      "  --vrm PATH        load a VRM character (default from MOMENTUMLIB_DEMO_VRM)\n"
      "  --no-vrm          skip VRM character loading\n"
      "  --mode NAME       scenario mode: rest, pose, balance (default), ragdoll, physics-aware\n"
      "  --time SEC        pre-roll deterministic simulation for SEC seconds\n"
      "  --no-ground       disable ground-plane collision/display\n"
      "  --ground-height Y ground plane height in VRM meters (default 0.0)\n"
      "  --probe           load model, print solver/balance/bridge diagnostics, and exit\n"
      "  --probe-vrm       load the VRM, print character statistics, and exit\n"
      "  --yaw DEG         initial character yaw around the vertical axis\n"
      "  --spin DEG/SEC    continuous character turntable spin rate (also toggle with T)\n"
      "  --help, -h        print this help and exit\n"
      "\n"
      "Camera controls (from LabGL tron_demo / LabCamera):\n"
      "  left-drag         interact in current mode (Orbit by default)\n"
      "  scroll            dolly zoom\n"
      "  O / D / C / P     Camera Turntable / Dolly / Crane / PanTilt mode\n"
      "  Left / Right      Spin character around vertical axis by 15 degrees\n"
      "  T                 Toggle character turntable spin (60 deg/s)\n"
      "  0 / 1 / 2 / 3 / 4 Mode: rest / pose / balance / ragdoll / physics-aware\n"
      "  M                 Cycle scenario modes\n"
      "  G                 Toggle ground collision/display\n"
      "  Space             pause/resume animation\n"
      "  R                 reset camera and character yaw\n"
      "  Esc / Q           quit\n");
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
  if (!g_autoOrbit || g_mouseDown || g_paused || g_noAnimation || !g_stillPath.empty()) {
    return;
  }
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

void applyModelParametersToPose(const Momentum::ModelParameters& params) {
  if (!g_characterLoaded) return;
  const Momentum::Character& character = g_model.character();
  Momentum::JointParameters jointParams = character.parameterTransform.apply(params);
  Momentum::SkeletonState state;
  state.set(jointParams, character.skeleton, true);
  if (g_poseReady) g_pose.setFromCharacterState(character, state);
}

std::vector<Momentum::PoseTarget> buildReachTargets() {
  std::vector<Momentum::PoseTarget> targets;
  g_reachHandJoint = g_model.jointForHumanoid("leftHand");
  if (g_reachHandJoint < 0) g_reachHandJoint = g_model.jointForHumanoid("rightHand");
  if (g_reachHandJoint < 0) return targets;
  const Momentum::Character& character = g_model.character();
  Momentum::JointParameters jointParams = character.parameterTransform.apply(g_initialParams);
  Momentum::SkeletonState initial;
  initial.set(jointParams, character.skeleton, true);
  g_reachHandStart = initial.jointStates[static_cast<size_t>(g_reachHandJoint)].transform.translation;
  g_reachTarget = g_reachHandStart + Momentum::Vec3{-0.16, 0.32, -0.42};
  targets.push_back(Momentum::PoseTarget::position(
      g_reachHandJoint, g_reachTarget, Momentum::Vec3{}, 1.0, "reach_cup_hand"));
  g_reachTargetCount = static_cast<int>(targets.size());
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

void printModeProbe() {
  std::printf("momentum_demo: mode=%s solveMs=%.2f preRollMs=%.2f reachHandJoint=%d targets=%d\n",
              modeName(g_demoMode), g_lastSolveMs, g_preRollMs, g_reachHandJoint,
              g_reachTargetCount);
  if (g_preRollTime > 0.0 && g_preRollMs > 0.0) {
    const double frames = g_preRollTime * 60.0;
    std::printf("  preRoll: %.2fs (%d frames at 60 Hz) avgFrameMs=%.3f\n", g_preRollTime,
                static_cast<int>(frames), g_preRollMs / frames);
  }
  std::printf("  reach: handStart=(%.3f,%.3f,%.3f) target=(%.3f,%.3f,%.3f)\n",
              g_reachHandStart.x, g_reachHandStart.y, g_reachHandStart.z,
              g_reachTarget.x, g_reachTarget.y, g_reachTarget.z);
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
  if (g_physicsBridgeReady) {
    const auto& components = g_pose.componentTransforms();
    double maxJointDelta = 0.0;
    if (components.size() == g_initialState.jointStates.size()) {
      for (size_t i = 0; i < components.size(); ++i) {
        const Momentum::Vec3 delta =
            components[i].translation - g_initialState.jointStates[i].transform.translation;
        maxJointDelta = std::max(maxJointDelta, delta.norm());
      }
    }
    std::printf("  physics: rootBone=%s modifyBones=%zu sceneTime=%.3f maxJointDelta=%.6g\n",
                g_physicsBridge.node().rootBone.name.c_str(),
                g_physicsBridge.node().modifyBones.size(), g_sceneTime, maxJointDelta);
  }
}

Momentum::KawaiiBridge::BridgeConfig makeBridgeConfig(bool physicsAware) {
  Momentum::KawaiiBridge::BridgeConfig config;
  const Momentum::Character& character = g_model.character();
  const int hipsJoint = g_model.jointForHumanoid("hips");
  if (hipsJoint >= 0 && static_cast<size_t>(hipsJoint) < character.skeleton.joints.size()) {
    config.rootBone = character.skeleton.joints[static_cast<size_t>(hipsJoint)].name;
  } else {
    config.rootBone = character.skeleton.joints.empty()
                          ? std::string()
                          : character.skeleton.joints.front().name;
  }
  config.gravity = {0, -9.8, 0};
  config.targetFramerate = 60;
  config.timeScale = 1.0f;
  config.useFixedSubstepping = true;
  config.maxSubsteps = 4;
  config.useSimpleWorldCollision = true;
  config.groundCollision = g_groundEnabled;
  config.physicsSettings.worldDampingLocation = 0.85f;
  config.physicsSettings.worldDampingRotation = 0.85f;
  config.physicsSettings.radius = 0.02f;
  config.physicsSettings.limitAngleMode = KawaiiPhysics::LimitAngleMode::Cone;
  if (physicsAware) {
    // Hold near the Momentum auto-balanced pose with moderate stiffness so physics
    // supplies response/sag rather than collapsing the whole character.
    config.physicsSettings.damping = 0.35f;
    config.physicsSettings.stiffness = 0.75f;
    config.physicsSettings.limitAngle = 30.0f;
  } else {
    // Ragdoll: low stiffness so limbs/body collapse under gravity/ground response.
    config.physicsSettings.damping = 0.18f;
    config.physicsSettings.stiffness = 0.02f;
    config.physicsSettings.limitAngle = 75.0f;
  }
  return config;
}

void configureMode(DemoMode mode) {
  if (!g_characterLoaded || !g_poseReady) return;
  g_demoMode = mode;
  g_modeConfigured = true;
  g_activeParams = g_initialParams;
  g_hasPoseResult = false;
  g_hasBalanceDiagnostics = false;
  g_lastSolveMs = 0.0;

  const Momentum::Character& character = g_model.character();
  const std::vector<Momentum::PoseTarget> targets = buildReachTargets();
  const Momentum::PoseSolveOptions options = makePoseSolveOptions();

  const bool solvePose = mode == DemoMode::Pose || mode == DemoMode::Balance ||
                         mode == DemoMode::PhysicsAware;
  if (solvePose) {
    const auto start = std::chrono::steady_clock::now();
    if (mode == DemoMode::Pose) {
      Momentum::PoseSolver solver(character);
      g_poseSolveResult = solver.solve(g_activeParams, targets, options);
      g_hasPoseResult = true;
    } else {
      Momentum::BalanceSettings settings;
      settings.supportPlane = Momentum::SupportPlane{Momentum::Vec3{0, 1, 0}, g_groundHeight};
      settings.contactHeight = 0.12;
      const int leftFoot = g_model.jointForHumanoid("leftFoot");
      const int rightFoot = g_model.jointForHumanoid("rightFoot");
      if (leftFoot >= 0) settings.supportJoints.push_back(leftFoot);
      if (rightFoot >= 0) settings.supportJoints.push_back(rightFoot);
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
    }
    const auto end = std::chrono::steady_clock::now();
    g_lastSolveMs = std::chrono::duration<double, std::milli>(end - start).count();
  }
  applyModelParametersToPose(g_activeParams);
  g_physicsBridgeReady = false;
  if (mode == DemoMode::Ragdoll || mode == DemoMode::PhysicsAware) {
    const Momentum::KawaiiBridge::BridgeConfig config =
        makeBridgeConfig(mode == DemoMode::PhysicsAware);
    std::string error;
    if (g_physicsBridge.initialize(character, g_pose, config, error)) {
      g_physicsBridgeReady = true;
      g_physicsBridge.setGround(g_groundEnabled, g_groundHeight);
      g_sceneTime = 0.0;
    } else {
      std::fprintf(stderr, "momentum_demo: physics bridge init failed: %s\n", error.c_str());
    }
  }
  syncRendererSkinning();
}

void syncRendererSkinning() {
  if (!g_rendererReady || !g_poseReady) return;
  const auto& components = g_pose.componentTransforms();
  std::vector<KawaiiPhysics::Transform> vrmTransforms(g_character.bones.size());
  for (size_t i = 0; i < g_character.bones.size(); ++i) {
    const int joint = g_model.jointForVrmBone(static_cast<int>(i));
    if (joint >= 0 && static_cast<size_t>(joint) < components.size()) {
      vrmTransforms[i] = Momentum::KawaiiBridge::toKawaii(components[static_cast<size_t>(joint)]);
    } else {
      vrmTransforms[i] = g_character.bones[i].componentRest;
    }
  }
  g_renderer.updateSkinning(vrmTransforms);
}

void stepCharacterFrame(double deltaTime) {
  if (!g_poseReady) return;
  if (deltaTime > 0.1) deltaTime = 0.1;
  g_sceneTime += deltaTime;
  if ((g_demoMode == DemoMode::Ragdoll || g_demoMode == DemoMode::PhysicsAware) &&
      g_physicsBridgeReady) {
    g_physicsBridge.step(g_pose, g_sceneTime, deltaTime, nullptr);
  }
  syncRendererSkinning();
}

void preRollCharacter(double seconds) {
  if (!g_poseReady) return;
  if (seconds <= 0.0) {
    stepCharacterFrame(0.0);
    return;
  }
  const double fixedDt = 1.0 / 60.0;
  double remaining = seconds;
  while (remaining > 1e-9) {
    const double dt = remaining < fixedDt ? remaining : fixedDt;
    stepCharacterFrame(dt);
    remaining -= dt;
  }
}

bool onInit(LabglShowcase& s) {
  if (g_characterLoaded) {
    std::string error;
    if (g_renderer.init(g_character, error)) {
      g_rendererReady = true;
      syncRendererSkinning();
    } else {
      std::fprintf(stderr, "momentum_demo: VRM renderer init failed: %s\n", error.c_str());
    }
  }
  resetCamera();
  g_controller.setViewport(static_cast<float>(s.fbW), static_cast<float>(s.fbH));
  glEnable(GL_DEPTH_TEST);
  glDepthFunc(GL_LEQUAL);
  return true;
}

void onShutdown(LabglShowcase&) {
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
        case RGFW_keyO:
          g_mode = lc::InteractionMode::Orbit;
          break;
        case RGFW_keyD:
          g_mode = lc::InteractionMode::Dolly;
          break;
        case RGFW_keyC:
          g_mode = lc::InteractionMode::Crane;
          break;
        case RGFW_keyP:
          g_mode = lc::InteractionMode::PanTilt;
          break;
        case RGFW_keyLeft:
          g_characterYawRadians -= static_cast<float>(KawaiiPhysics::degreesToRadians(15.0));
          break;
        case RGFW_keyRight:
          g_characterYawRadians += static_cast<float>(KawaiiPhysics::degreesToRadians(15.0));
          break;
        case RGFW_keyT:
          g_characterSpinRateDeg = g_characterSpinRateDeg == 0.0f ? 60.0f : 0.0f;
          break;
        case RGFW_keyG:
          g_groundEnabled = !g_groundEnabled;
          if (g_physicsBridgeReady) {
            g_physicsBridge.setGround(g_groundEnabled, g_groundHeight);
          }
          std::printf("momentum_demo: ground=%s height=%.2f\n",
                      g_groundEnabled ? "on" : "off", g_groundHeight);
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
          configureMode(DemoMode::Ragdoll);
          printModeProbe();
          break;
        case RGFW_key4:
          configureMode(DemoMode::PhysicsAware);
          printModeProbe();
          break;
        case RGFW_keyM: {
          const int next = (static_cast<int>(g_demoMode) + 1) % 5;
          configureMode(static_cast<DemoMode>(next));
          printModeProbe();
          break;
        }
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
      if (event.button.value == RGFW_mouseLeft && !g_mouseDown) {
        g_autoOrbit = false;
        g_mouseDown = true;
        beginDragGesture(s);
      }
      break;
    case RGFW_mouseButtonReleased:
      if (event.button.value == RGFW_mouseLeft && g_mouseDown) {
        g_mouseDown = false;
        endDragGesture();
      }
      break;
    case RGFW_mousePosChanged: {
      const float scaleX = s.winW > 0 ? static_cast<float>(s.fbW) / static_cast<float>(s.winW) : 1.0f;
      const float scaleY = s.winH > 0 ? static_cast<float>(s.fbH) / static_cast<float>(s.winH) : 1.0f;
      g_mouseX = static_cast<float>(event.mouse.x) * scaleX;
      g_mouseY = static_cast<float>(event.mouse.y) * scaleY;
      if (g_mouseDown && g_activeGesture && g_activeGesture->isInitialized()) {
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

  if (!g_stillPath.empty()) {
    const bool ok = labgl_screenshotPNG(g_stillPath.c_str(), 0, 0, s.fbW, s.fbH);
    if (ok) {
      std::printf("momentum_demo: wrote %s (%dx%d)\n", g_stillPath.c_str(), s.fbW, s.fbH);
    } else {
      std::fprintf(stderr, "momentum_demo: failed to write '%s'\n", g_stillPath.c_str());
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
      if (index + 1 >= argc) {
        std::fprintf(stderr, "momentum_demo: --still requires a path\n");
        return false;
      }
      g_stillPath = argv[++index];
    } else if (std::strcmp(arg, "--no-animation") == 0) {
      g_noAnimation = true;
    } else if (std::strcmp(arg, "--vrm") == 0) {
      if (index + 1 >= argc) {
        std::fprintf(stderr, "momentum_demo: --vrm requires a path\n");
        return false;
      }
      g_vrmPath = argv[++index];
    } else if (std::strcmp(arg, "--no-vrm") == 0) {
      g_noVrm = true;
    } else if (std::strcmp(arg, "--time") == 0) {
      if (index + 1 >= argc) {
        std::fprintf(stderr, "momentum_demo: --time requires seconds\n");
        return false;
      }
      g_preRollTime = std::atof(argv[++index]);
    } else if (std::strcmp(arg, "--mode") == 0) {
      if (index + 1 >= argc) {
        std::fprintf(stderr, "momentum_demo: --mode requires a name\n");
        return false;
      }
      g_modeRequested = argv[++index];
      DemoMode parsed = DemoMode::Balance;
      if (!parseModeName(g_modeRequested, parsed)) {
        std::fprintf(stderr, "momentum_demo: unknown mode '%s'\n", g_modeRequested.c_str());
        return false;
      }
    } else if (std::strcmp(arg, "--no-ground") == 0) {
      g_groundEnabled = false;
    } else if (std::strcmp(arg, "--ground-height") == 0) {
      if (index + 1 >= argc) {
        std::fprintf(stderr, "momentum_demo: --ground-height requires meters\n");
        return false;
      }
      g_groundHeight = std::atof(argv[++index]);
    } else if (std::strcmp(arg, "--probe") == 0) {
      g_probe = true;
    } else if (std::strcmp(arg, "--probe-vrm") == 0) {
      g_probeVrm = true;
    } else if (std::strcmp(arg, "--yaw") == 0) {
      if (index + 1 >= argc) {
        std::fprintf(stderr, "momentum_demo: --yaw requires degrees\n");
        return false;
      }
      g_characterYawRadians =
          static_cast<float>(KawaiiPhysics::degreesToRadians(std::atof(argv[++index])));
    } else if (std::strcmp(arg, "--spin") == 0) {
      if (index + 1 >= argc) {
        std::fprintf(stderr, "momentum_demo: --spin requires degrees/second\n");
        return false;
      }
      g_characterSpinRateDeg = static_cast<float>(std::atof(argv[++index]));
    } else {
      std::fprintf(stderr, "momentum_demo: unknown option '%s'\n", arg);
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

#ifndef MOMENTUMLIB_DEMO_VRM_PATH
#define MOMENTUMLIB_DEMO_VRM_PATH ""
#endif
  if (!g_noVrm) {
    const std::string characterPath =
        g_vrmPath.empty() ? std::string(MOMENTUMLIB_DEMO_VRM_PATH) : g_vrmPath;
    if (characterPath.empty()) {
      std::fprintf(stderr,
                   "momentum_demo: no VRM asset configured; pass --vrm PATH or configure "
                   "-DMOMENTUMLIB_DEMO_VRM=/path/to/character.vrm\n");
      if (g_probe || g_probeVrm) return 1;
    } else {
      std::string error;
      if (!g_character.load(characterPath, error)) {
        std::fprintf(stderr, "momentum_demo: failed to load VRM '%s': %s\n",
                     characterPath.c_str(), error.c_str());
        if (g_probe || g_probeVrm) return 1;
      } else {
        g_characterLoaded = true;
        const demo::VrmCharacterSummary summary = g_character.summary();
        std::printf("momentum_demo: loaded VRM '%s' from %s\n"
                    "  submeshes=%zu vertices=%zu triangles=%zu materials=%zu textures=%zu\n"
                    "  bones=%zu humanoid=%zu skinJoints=%zu skirtBones=%zu\n",
                    summary.name.c_str(), characterPath.c_str(), summary.submeshCount,
                    summary.vertexCount, summary.triangleCount, summary.materialCount,
                    summary.textureCount, summary.boneCount, summary.humanoidCount,
                    summary.skinJointCount, summary.skirtBoneCount);
      }
    }
  }

  if (g_characterLoaded) {
    std::string error;
    if (!g_model.build(g_character, error)) {
      std::fprintf(stderr, "momentum_demo: model adapter build failed: %s\n", error.c_str());
      return 1;
    }
    std::printf("momentum_demo: %s\n", g_model.probeSummary().c_str());

    const Momentum::Character& character = g_model.character();
    g_initialParams = g_model.initialParameters();
    Momentum::JointParameters jointParams = character.parameterTransform.apply(g_initialParams);
    Momentum::SkeletonState state;
    state.set(jointParams, character.skeleton, true);
    g_initialState = state;
    if (g_pose.init(character)) {
      g_pose.setFromCharacterState(character, state);
      g_poseReady = true;
    }
    DemoMode requestedMode = DemoMode::Balance;
    parseModeName(g_modeRequested, requestedMode);
    configureMode(requestedMode);
    if (g_probe) {
      std::printf("momentum_demo: initial pose ready (joints=%zu, params=%zu)\n",
                  character.skeleton.joints.size(), g_initialParams.size());
      const auto preStart = std::chrono::steady_clock::now();
      preRollCharacter(g_preRollTime);
      const auto preEnd = std::chrono::steady_clock::now();
      g_preRollMs = std::chrono::duration<double, std::milli>(preEnd - preStart).count();
      printModeProbe();
      return 0;
    }
    if (g_probeVrm) {
      return 0;
    }
    preRollCharacter(g_preRollTime);
  } else if (g_probe || g_probeVrm) {
    return 1;
  }

  LabglShowcase showcase{};
  showcase.title = "MomentumLib LabGL Demo";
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
