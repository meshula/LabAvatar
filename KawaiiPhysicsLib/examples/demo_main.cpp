// demo_main.cpp — KawaiiPhysics LabGL showcase demo.
//
// Loads a VRM character (default VRoid skirt/dress asset) and renders the
// CPU-skinned character through the shared showcase host while driving its
// skirt/dress chains with the portable KawaiiPhysics core. Use --no-vrm for
// the scaffold rotating-cube fallback. Camera interaction is ported from
// LabGL's tron_demo / LabCamera:
//   left-drag = interact in current mode (Orbit by default), scroll = dolly zoom,
//   O/D/C/P = camera modes, Left/Right = character yaw, T = character spin,
//   W = cycle wind preset, B = wind gust, G = ground collision toggle,
//   L = recorded clip loop toggle, Enter = replay recorded clip,
//   Space = pause/resume, R = reset camera, Esc/Q = quit.
// `--still PATH` captures the first frame to PNG.

#define GL_SILENCE_DEPRECATION
#define RGFWDEF

#if defined(LABGL_BACKEND_METAL) || defined(LABGL_BACKEND_VULKAN)
#  define RGFW_NO_GL_HEADER
#else
#  define RGFW_OPENGL
#  define RGFW_NO_GL_HEADER
#endif

#include "showcase_host.h"
#include "recorded_animation.h"
#include "vrm_character.h"
#include "vrm_physics.h"
#include "vrm_renderer.h"

#include <KawaiiPhysics/Library/CoreTypes.h>

#include <LabCamera/LabCamera.h>
#include <LabCamera/LabCameraHitTest.h>
#include <LabCamera/LabCameraInteraction.h>

#include <labgl/labgl_image.h>

#include <cmath>
#include <string>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>

namespace {

// LabCamera gestures normalize screen deltas by viewport size (in framebuffer
// pixels), so speeds are radians per full viewport for orbit/pan-tilt and world
// units per full viewport for crane. Dolly remains tuned for scroll events.
constexpr float kOrbitSpeed = 2.0f;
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
bool g_recordedRequested = false;
std::string g_animPath;
bool g_recordedMode = false;
bool g_recordedLoop = true;
bool g_noLoop = false;
demo::RecordedAnimation g_recordedAnimation;
std::string g_windPreset = "breeze";
double g_groundHeight = 0.0;
bool g_groundEnabled = true;
double g_initialGust = 0.0;
std::string g_vrmPath;
bool g_probeVrm = false;
bool g_noVrm = false;
bool g_noPhysics = false;
bool g_characterLoaded = false;
bool g_poseReady = false;
bool g_physicsReady = false;
bool g_rendererReady = false;
demo::VrmCharacter g_character;
demo::VrmPose g_pose;
demo::CharacterPhysics g_physics;
demo::VrmRenderer g_renderer;

lc_camera g_camera{};
lc::InteractionController g_controller;
lc::DefaultHitTester g_hitTester;
lc::InteractionMode g_mode = lc::InteractionMode::Orbit;
bool g_autoOrbit = true;
bool g_mouseDown = false;
float g_mouseX = 0.0f;
float g_mouseY = 0.0f;
std::unique_ptr<lc::Gesture> g_activeGesture;

void printUsage() {
    std::printf(
        "kawaii_demo_gl / kawaii_demo_mtl — KawaiiPhysics LabGL showcase demo\n"
        "\n"
        "Usage:\n"
        "  kawaii_demo_gl [options]\n"
        "\n"
        "Options:\n"
        "  --still PATH      render the first frame to a PNG and exit\n"
        "  --no-animation    disable camera auto-orbit, character spin and fallback cube rotation\n"
        "  --vrm PATH        load a VRM character (default from KAWAIIPHYSICS_DEMO_VRM)\n"
        "  --no-vrm          skip VRM character loading\n"
        "  --no-physics      animate the skeleton without skirt/dress physics\n"
        "  --time SEC        pre-roll animation + physics for SEC seconds\n"
        "  --recorded        play the built-in recorded animation clip\n"
        "  --anim PATH       play a recorded animation clip from PATH\n"
        "  --no-loop         start recorded playback with looping disabled\n"
        "  --wind NAME       wind preset: off, breeze (default), strong, storm\n"
        "  --gust STRENGTH   trigger a wind gust at scene start (pre-rolled; needs wind on)\n"
        "  --no-ground       disable ground-plane collision\n"
        "  --ground-height Y ground plane height in VRM meters (default 0.0)\n"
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
        "  W                 Cycle wind preset: off / breeze / strong / storm\n"
        "  B                 Trigger a wind gust\n"
        "  G                 Toggle ground-plane collision\n"
        "  L                 Toggle recorded clip looping\n"
        "  Enter             Replay recorded clip from the start\n"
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
        target = {static_cast<float>(center.x), static_cast<float>(center.y), static_cast<float>(center.z)};
        const double distance = radius * 2.8;
        eye = {
            static_cast<float>(center.x + radius * 0.15),
            static_cast<float>(center.y + radius * 0.10),
            static_cast<float>(center.z - distance),
        };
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
            const KawaiiPhysics::Vec3 rotated = rotation.rotateVector(vertices[faces[face][corner]]);
            glVertex3f(static_cast<float>(rotated.x), static_cast<float>(rotated.y),
                       static_cast<float>(rotated.z));
        }
    }
    glEnd();
}

void drawGroundGrid() {
    float groundY = g_rendererReady
                        ? static_cast<float>(g_renderer.boundsMin().y - g_renderer.radius() * 0.02)
                        : -0.75f;
    if (g_physicsReady && g_physics.groundEnabled()) {
        groundY = static_cast<float>(g_physics.groundHeight()) - 0.002f;
    }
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
    // Gesture::update normalizes screen delta by viewport width and multiplies
    // by orbitSpeed; convert the desired rad/sec turntable rate accordingly.
    const float screenDelta = 0.20f * stepDt * width / kOrbitSpeed;
    auto orbitGesture = g_controller.beginGesture(g_camera, lc::InteractionMode::Orbit);
    orbitGesture->begin(g_camera, lc_v2f{0.0f, 0.0f}, lc_v2f{width, height});
    orbitGesture->update(g_camera, lc_v2f{screenDelta, 0.0f});
}

void beginDragGesture(LabglShowcase& s) {
    if (g_activeGesture) {
        return;
    }
    const lc_v2f mousePosition{g_mouseX, g_mouseY};
    const lc_v2f viewport{static_cast<float>(s.fbW), static_cast<float>(s.fbH)};
    const lc::HitResult hit = g_hitTester.test(&g_camera, mousePosition, viewport);
    if (hit.hit) {
        g_controller.setOrbitCenterConstraint(hit.point);
    }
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
    if (scrollY == 0.0f) {
        return;
    }
    auto dollyGesture = g_controller.beginGesture(g_camera, lc::InteractionMode::Dolly);
    const lc_v2f viewport{static_cast<float>(s.fbW), static_cast<float>(s.fbH)};
    dollyGesture->begin(g_camera, lc_v2f{0.0f, 0.0f}, viewport);
    dollyGesture->update(g_camera, lc_v2f{0.0f, -scrollY * 40.0f});
    dollyGesture->end(g_camera);
}

// Per-frame order: procedural animation pose -> KawaiiPhysics evaluation ->
// apply outputs back to the pose -> recompute skin matrices for rendering.
void stepCharacterFrame(double deltaTime) {
    if (!g_poseReady) {
        return;
    }
    if (deltaTime > 0.1) {
        deltaTime = 0.1;
    }
    g_sceneTime += deltaTime;
    if (g_recordedMode) {
        g_recordedAnimation.apply(g_pose, g_sceneTime, g_recordedLoop);
        if (g_physicsReady && !g_noPhysics) {
            g_physics.stepPosed(g_pose, g_sceneTime, deltaTime);
        }
    } else if (g_physicsReady && !g_noPhysics) {
        g_physics.step(g_pose, g_sceneTime, deltaTime);
    } else {
        g_pose.applyProceduralAnimation(g_sceneTime);
    }
    if (g_rendererReady) {
        g_renderer.updateSkinning(g_pose.componentTransforms());
    }
}

void preRollCharacter(double seconds) {
    if (!g_poseReady) {
        return;
    }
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
            if (g_poseReady) {
                g_renderer.updateSkinning(g_pose.componentTransforms());
            }
        } else {
            std::fprintf(stderr, "kawaii_demo: VRM renderer init failed: %s\n", error.c_str());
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
        case RGFW_keyW:
            if (g_physicsReady) {
                g_physics.cycleWindPreset();
                std::printf("kawaii_demo: wind preset=%s\n", g_physics.windPresetName().c_str());
            }
            break;
        case RGFW_keyB:
            if (g_physicsReady) {
                g_physics.triggerGust(8.0f);
                std::printf("kawaii_demo: triggered wind gust (strength 8.0)\n");
            }
            break;
        case RGFW_keyG:
            if (g_physicsReady) {
                g_physics.setGroundEnabled(!g_physics.groundEnabled());
                std::printf("kawaii_demo: ground collision=%s (height %.2f m)\n",
                            g_physics.groundEnabled() ? "on" : "off", g_physics.groundHeight());
            }
            break;
        case RGFW_keyL:
            if (g_recordedMode) {
                g_recordedLoop = !g_recordedLoop;
                std::printf("kawaii_demo: recorded loop=%s\n", g_recordedLoop ? "on" : "off");
            }
            break;
        case RGFW_keyReturn:
            if (g_recordedMode) {
                g_sceneTime = 0.0;
                std::printf("kawaii_demo: replay recorded clip '%s'\n",
                            g_recordedAnimation.name().c_str());
                stepCharacterFrame(0.0);
            }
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
        // RGFW reports the cursor in window points (e.g. 1280x800 on Retina);
        // LabCamera hit-testing and gesture viewports use framebuffer pixels
        // (e.g. 2560x1600). Scale once here so deltas and hit rays agree.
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
        g_characterYawRadians += static_cast<float>(KawaiiPhysics::degreesToRadians(g_characterSpinRateDeg)) * dt;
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
        const KawaiiPhysics::Quat spin = KawaiiPhysics::Quat::fromAxisAngle(
            KawaiiPhysics::Vec3{0.25, 1.0, 0.15}, angle);
        const KawaiiPhysics::Quat tiltRotation = KawaiiPhysics::Quat::fromAxisAngle(
            KawaiiPhysics::Vec3::axisX(), tilt);
        drawCube((tiltRotation * spin).normalized());
    }

    if (!g_stillPath.empty()) {
        const bool ok = labgl_screenshotPNG(g_stillPath.c_str(), 0, 0, s.fbW, s.fbH);
        if (ok) {
            std::printf("kawaii_demo: wrote %s (%dx%d)\n", g_stillPath.c_str(), s.fbW, s.fbH);
        } else {
            std::fprintf(stderr, "kawaii_demo: failed to write '%s'\n", g_stillPath.c_str());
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
                std::fprintf(stderr, "kawaii_demo: --still requires a path\n");
                return false;
            }
            g_stillPath = argv[++index];
        } else if (std::strcmp(arg, "--no-animation") == 0) {
            g_noAnimation = true;
        } else if (std::strcmp(arg, "--vrm") == 0) {
            if (index + 1 >= argc) {
                std::fprintf(stderr, "kawaii_demo: --vrm requires a path\n");
                return false;
            }
            g_vrmPath = argv[++index];
        } else if (std::strcmp(arg, "--no-vrm") == 0) {
            g_noVrm = true;
        } else if (std::strcmp(arg, "--no-physics") == 0) {
            g_noPhysics = true;
        } else if (std::strcmp(arg, "--time") == 0) {
            if (index + 1 >= argc) {
                std::fprintf(stderr, "kawaii_demo: --time requires seconds\n");
                return false;
            }
            g_preRollTime = std::atof(argv[++index]);
        } else if (std::strcmp(arg, "--recorded") == 0) {
            g_recordedRequested = true;
        } else if (std::strcmp(arg, "--anim") == 0) {
            if (index + 1 >= argc) {
                std::fprintf(stderr, "kawaii_demo: --anim requires a path\n");
                return false;
            }
            g_animPath = argv[++index];
            g_recordedRequested = true;
        } else if (std::strcmp(arg, "--no-loop") == 0) {
            g_noLoop = true;
        } else if (std::strcmp(arg, "--wind") == 0) {
            if (index + 1 >= argc) {
                std::fprintf(stderr, "kawaii_demo: --wind requires a preset name\n");
                return false;
            }
            g_windPreset = argv[++index];
        } else if (std::strcmp(arg, "--gust") == 0) {
            if (index + 1 >= argc) {
                std::fprintf(stderr, "kawaii_demo: --gust requires a strength\n");
                return false;
            }
            g_initialGust = std::atof(argv[++index]);
        } else if (std::strcmp(arg, "--no-ground") == 0) {
            g_groundEnabled = false;
        } else if (std::strcmp(arg, "--ground-height") == 0) {
            if (index + 1 >= argc) {
                std::fprintf(stderr, "kawaii_demo: --ground-height requires meters\n");
                return false;
            }
            g_groundHeight = std::atof(argv[++index]);
        } else if (std::strcmp(arg, "--probe-vrm") == 0) {
            g_probeVrm = true;
        } else if (std::strcmp(arg, "--yaw") == 0) {
            if (index + 1 >= argc) {
                std::fprintf(stderr, "kawaii_demo: --yaw requires degrees\n");
                return false;
            }
            g_characterYawRadians = static_cast<float>(KawaiiPhysics::degreesToRadians(std::atof(argv[++index])));
        } else if (std::strcmp(arg, "--spin") == 0) {
            if (index + 1 >= argc) {
                std::fprintf(stderr, "kawaii_demo: --spin requires degrees/second\n");
                return false;
            }
            g_characterSpinRateDeg = static_cast<float>(std::atof(argv[++index]));
        } else {
            std::fprintf(stderr, "kawaii_demo: unknown option '%s'\n", arg);
            return false;
        }
    }
    return true;
}

} // namespace

int main(int argc, char** argv) {
    if (!parseArgs(argc, argv)) {
        printUsage();
        return 1;
    }

#ifndef KAWAIIPHYSICS_DEMO_VRM_PATH
#define KAWAIIPHYSICS_DEMO_VRM_PATH ""
#endif
    if (!g_noVrm) {
        const std::string characterPath = g_vrmPath.empty()
            ? std::string(KAWAIIPHYSICS_DEMO_VRM_PATH)
            : g_vrmPath;
        if (characterPath.empty()) {
            std::fprintf(stderr,
                         "kawaii_demo: no VRM asset configured; pass --vrm PATH or configure "
                         "-DKAWAIIPHYSICS_DEMO_VRM=/path/to/character.vrm\n");
            if (g_probeVrm) {
                return 1;
            }
        } else {
            std::string error;
            if (!g_character.load(characterPath, error)) {
                std::fprintf(stderr, "kawaii_demo: failed to load VRM '%s': %s\n",
                             characterPath.c_str(), error.c_str());
                if (g_probeVrm) {
                    return 1;
                }
            } else {
                g_characterLoaded = true;
                const demo::VrmCharacterSummary summary = g_character.summary();
                std::printf("kawaii_demo: loaded VRM '%s' from %s\n"
                            "  submeshes=%zu vertices=%zu triangles=%zu materials=%zu textures=%zu\n"
                            "  bones=%zu humanoid=%zu skinJoints=%zu skirtBones=%zu\n",
                            summary.name.c_str(), characterPath.c_str(),
                            summary.submeshCount, summary.vertexCount, summary.triangleCount,
                            summary.materialCount, summary.textureCount, summary.boneCount,
                            summary.humanoidCount, summary.skinJointCount, summary.skirtBoneCount);
            }
        }
    }
#ifndef KAWAIIPHYSICS_DEMO_ANIM_PATH
#define KAWAIIPHYSICS_DEMO_ANIM_PATH ""
#endif
    if (g_characterLoaded && g_recordedRequested) {
        const std::string clipPath = g_animPath.empty()
            ? std::string(KAWAIIPHYSICS_DEMO_ANIM_PATH)
            : g_animPath;
        std::string animationError;
        if (!g_recordedAnimation.load(clipPath, g_character, animationError)) {
            std::fprintf(stderr, "kawaii_demo: failed to load recorded animation '%s': %s\n",
                         clipPath.c_str(), animationError.c_str());
            return 1;
        }
        g_recordedMode = true;
        g_recordedLoop = g_recordedAnimation.loop() && !g_noLoop;
        std::printf("kawaii_demo: recorded animation '%s' loaded from %s "
                    "(duration %.2fs, loop=%s, tracks=%zu, keys=%zu)\n",
                    g_recordedAnimation.name().c_str(), clipPath.c_str(),
                    g_recordedAnimation.duration(), g_recordedLoop ? "on" : "off",
                    g_recordedAnimation.trackCount(), g_recordedAnimation.keyCount());
    }
    if (g_characterLoaded) {
        std::string error;
        if (g_pose.init(g_character)) {
            g_poseReady = true;
            if (!g_noPhysics) {
                if (g_physics.init(g_character, g_pose, error)) {
                    g_physicsReady = true;
                    g_physics.setGroundHeight(g_groundHeight);
                    g_physics.setGroundEnabled(g_groundEnabled);
                    if (!g_physics.setWindPreset(g_windPreset)) {
                        std::fprintf(stderr, "kawaii_demo: unknown wind preset '%s'\n",
                                     g_windPreset.c_str());
                        if (g_probeVrm) {
                            return 1;
                        }
                    }
                    if (g_initialGust > 0.0) {
                        g_physics.triggerGust(static_cast<float>(g_initialGust));
                    }
                    const KawaiiPhysics::PhysicsNode& physicsNode = g_physics.node();
                    const size_t collisionShapes = physicsNode.sphericalLimits.size() +
                                                   physicsNode.capsuleLimits.size() +
                                                   physicsNode.taperedCapsuleLimits.size() +
                                                   physicsNode.boxLimits.size() +
                                                   physicsNode.planarLimits.size() +
                                                   physicsNode.convexLimits.size();
                    std::printf("kawaii_demo: physics configured for %zu skirt chains (%zu bones), "
                                "%zu collision shapes, %zu bone constraints, wind=%s, "
                                "ground=%s@%.2fm\n",
                                g_physics.chainCount(), g_physics.chainBoneCount(),
                                collisionShapes, physicsNode.boneConstraints.size(),
                                g_physics.windPresetName().c_str(),
                                g_physics.groundEnabled() ? "on" : "off",
                                g_physics.groundHeight());
                } else {
                    std::fprintf(stderr, "kawaii_demo: skirt physics init failed: %s\n", error.c_str());
                }
            }
            preRollCharacter(g_preRollTime);
        } else {
            std::fprintf(stderr, "kawaii_demo: VRM pose adapter init failed\n");
        }
    }
    if (g_probeVrm) {
        return g_characterLoaded ? 0 : 1;
    }

    LabglShowcase showcase{};
    showcase.title = "KawaiiPhysics LabGL Demo";
    showcase.width = 1280;
    showcase.height = 800;
    showcase.setExitKey = false;
    showcase.init = onInit;
    showcase.resize = onResize;
    showcase.event = onEvent;
    showcase.frame = onFrame;
    showcase.shutdown = onShutdown;

    const int rc = labgl_showcase_run(showcase, argc, argv);
    if (rc != 0) {
        return rc;
    }
    return g_stillFailed ? 1 : 0;
}
