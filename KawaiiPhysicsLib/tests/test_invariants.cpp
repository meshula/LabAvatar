#include "test_common.h"
#include "fakes/fake_skeleton.h"
#include "fakes/fake_services.h"

#include <KawaiiPhysics/Library/AnimNode_KawaiiPhysics.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsAngleLimit.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsExternalForce_Wind.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

using namespace KawaiiPhysics;
using namespace kawaii_test_fakes;

namespace {

struct InvariantSetup {
    FakeSkeleton skeleton;
    FakePose pose;
    Services services;
    SimulationSettings settings;
    EvaluationContext frame;
    PhysicsNode node;

    InvariantSetup() {
        settings.useFixedSubstepping = false;
        settings.maxSubsteps = 4;
        services.settings = &settings;
        frame.skeleton = &skeleton;
        frame.pose = &pose;
        frame.services = &services;
    }

    void buildHorizontalChain(int count, double spacing) {
        BoneIndex parent = skeleton.addBone("root", kInvalidBone, {0.0, 0.0, 100.0});
        for (int index = 1; index < count; ++index) {
            parent = skeleton.addBone("bone" + std::to_string(index), parent, {spacing, 0.0, 0.0});
        }
        pose.resizeTo(skeleton);
        node.rootBone.name = "root";
        node.physicsSettings.damping = 0.1f;
        node.physicsSettings.stiffness = 0.05f;
        node.physicsSettings.radius = 1.0f;
        node.gravity = {0.0, 0.0, -980.0};
    }

    void buildVerticalChain(int count, double spacing, const Vec3& rootPosition = {0.0, 0.0, 100.0}) {
        BoneIndex parent = skeleton.addBone("root", kInvalidBone, rootPosition);
        for (int index = 1; index < count; ++index) {
            parent = skeleton.addBone("bone" + std::to_string(index), parent, {0.0, 0.0, -spacing});
        }
        pose.resizeTo(skeleton);
        node.rootBone.name = "root";
    }
};

struct ChainMetrics {
    std::vector<BoneTransform> out;
    double maxLinkError = 0.0;
    bool finite = true;
};

ChainMetrics validateChain(PhysicsNode& node, std::vector<BoneTransform>& out, double expectedLinkLength) {
    ChainMetrics metrics;
    metrics.out = out;
    for (const BoneTransform& entry : out) {
        const Vec3& p = entry.transform.translation;
        metrics.finite = metrics.finite && isFinite(p.x) && isFinite(p.y) && isFinite(p.z);
    }
    for (std::size_t index = 1; index < out.size(); ++index) {
        const double length = (out[index].transform.translation - out[index - 1].transform.translation).length();
        metrics.maxLinkError = std::max(metrics.maxLinkError, std::fabs(length - expectedLinkLength));
    }
    (void)node;
    return metrics;
}

} // namespace

int main() {
    // --- Hanging chain under gravity remains finite and length preserving ------
    {
        InvariantSetup s;
        s.settings.useFixedSubstepping = true;
        s.settings.maxSubsteps = 4;
        s.buildHorizontalChain(4, 10.0);
        s.node.initialize(s.skeleton, s.services);
        s.frame.time.deltaTime = 1.0 / 60.0;
        std::vector<BoneTransform> out;
        for (int frame = 0; frame < 120; ++frame) {
            CHECK(s.node.evaluate(s.frame, out));
        }
        const ChainMetrics metrics = validateChain(s.node, out, 10.0);
        CHECK(metrics.finite);
        CHECK(metrics.maxLinkError < 1e-3);
        CHECK_NEAR(out[0].transform.translation.z, 100.0, 1e-9);
        CHECK(out.back().transform.translation.z < 100.0);
        CHECK(std::fabs(out.back().transform.translation.y) < 1e-6);
        for (const BoneTransform& entry : out) {
            CHECK(entry.transform.translation.length() < 1000.0);
        }
    }

    // --- Stiffness pulls the chain back toward the authored pose ---------------
    {
        auto finalPosition = [](float stiffness) {
            InvariantSetup s;
            s.buildHorizontalChain(2, 10.0);
            s.node.physicsSettings.stiffness = stiffness;
            s.node.initialize(s.skeleton, s.services);
            s.frame.time.deltaTime = 0.1;
            std::vector<BoneTransform> out;
            for (int frame = 0; frame < 10; ++frame) {
                s.node.evaluate(s.frame, out);
            }
            return out[1].transform.translation;
        };
        const Vec3 lowStiffness = finalPosition(0.02f);
        const Vec3 highStiffness = finalPosition(0.99f);
        CHECK(highStiffness.z > lowStiffness.z + 1.0);
        CHECK_NEAR(highStiffness.z, 100.0, 0.2);
    }

    // --- Damping reduces residual motion ----------------------------------------
    {
        auto lastFrameMovement = [](float damping) {
            InvariantSetup s;
            s.settings.useFixedSubstepping = true;
            s.buildHorizontalChain(3, 10.0);
            s.node.physicsSettings.damping = damping;
            s.node.initialize(s.skeleton, s.services);
            s.frame.time.deltaTime = 1.0 / 60.0;
            std::vector<BoneTransform> out;
            std::vector<BoneTransform> previous;
            for (int frame = 0; frame < 45; ++frame) {
                s.node.evaluate(s.frame, out);
                if (frame == 43) {
                    previous = out;
                }
            }
            double movement = 0.0;
            for (std::size_t index = 1; index < out.size() && index < previous.size(); ++index) {
                movement += (out[index].transform.translation - previous[index].transform.translation).length();
            }
            return movement;
        };
        const double lowDampingMovement = lastFrameMovement(0.0f);
        const double highDampingMovement = lastFrameMovement(0.95f);
        CHECK(lowDampingMovement > highDampingMovement);
    }

    // --- Per-axis angle limit keeps the swing inside the limit shape ----------
    {
        InvariantSetup s;
        s.buildVerticalChain(2, 10.0);
        s.node.physicsSettings.damping = 0.0f;
        s.node.physicsSettings.stiffness = 0.0f;
        s.node.physicsSettings.radius = 1.0f;
        s.node.physicsSettings.limitAngleMode = LimitAngleMode::PerAxis;
        s.node.physicsSettings.perAxisLimitAngle = {{-15.0f, 15.0f}, {-15.0f, 15.0f}, {-15.0f, 15.0f}};
        s.node.simpleExternalForce = {300.0, 0.0, 0.0};
        s.node.initialize(s.skeleton, s.services);
        s.frame.time.deltaTime = 0.1;
        std::vector<BoneTransform> out;
        for (int frame = 0; frame < 5; ++frame) {
            CHECK(s.node.evaluate(s.frame, out));
        }
        const Vec3 rootPos = out[0].transform.translation;
        const Vec3 boneDir = (out[1].transform.translation - rootPos).safeNormalized(Vec3::zero());
        const Vec3 poseDir = (s.pose.component[1].translation - s.pose.component[0].translation).safeNormalized(Vec3::zero());
        const AngleLimit::SwingFrame swingFrame =
            AngleLimit::makeSwingFrame(s.pose.component[0].rotation, s.node.boneForwardAxis, poseDir);
        const AngleLimit::SwingLimit limit =
            AngleLimit::makeSwingLimit(s.node.physicsSettings.perAxisLimitAngle, s.node.boneForwardAxis);
        const Vec2 swing = AngleLimit::decomposeSwing(swingFrame, poseDir, boneDir, limit);
        const Vec2 clamped = AngleLimit::clampSwing(swing, limit);
        CHECK_NEAR(clamped.x, swing.x, 1e-4);
        CHECK_NEAR(clamped.y, swing.y, 1e-4);
        CHECK(swing.length() > 0.01);
        CHECK_NEAR((out[1].transform.translation - rootPos).length(), 10.0, 1e-5);
    }

    // --- Capsule collision pushes the bone off the capsule axis -----------------
    {
        InvariantSetup s;
        s.buildVerticalChain(2, 10.0);
        s.node.physicsSettings.damping = 0.0f;
        s.node.physicsSettings.stiffness = 0.0f;
        s.node.physicsSettings.radius = 1.0f;
        CapsuleLimit capsule;
        capsule.location = {2.0, 0.0, 90.0};
        capsule.radius = 2.0f;
        capsule.length = 10.0f;
        s.node.capsuleLimits.push_back(capsule);
        s.node.initialize(s.skeleton, s.services);
        s.frame.time.deltaTime = 0.1;
        std::vector<BoneTransform> out;
        CHECK(s.node.evaluate(s.frame, out));
        const Vec3 rootPos = out[0].transform.translation;
        const Vec3 childPos = out[1].transform.translation;
        CHECK(childPos.x < -0.5);
        CHECK_NEAR((childPos - rootPos).length(), 10.0, 1e-5);
    }

    // --- Wind force deflects the chain while preserving lengths -----------------
    {
        InvariantSetup s;
        s.buildVerticalChain(2, 10.0);
        s.node.physicsSettings.damping = 0.0f;
        s.node.physicsSettings.stiffness = 0.0f;
        s.node.physicsSettings.radius = 1.0f;
        s.node.gravity = Vec3::zero();
        s.node.windSampleMode = WindSampleMode::NodeCenter;
        s.node.hasWindCenterSample = true;
        s.node.windCenterDirection = {1.0, 0.0, 0.0};
        s.node.windCenterSpeed = 5.0f;
        auto wind = std::make_unique<ExternalForceWind>();
        s.node.addExternalForce(std::move(wind));
        s.node.initialize(s.skeleton, s.services);
        s.frame.time.deltaTime = 0.05;
        std::vector<BoneTransform> out;
        for (int frame = 0; frame < 4; ++frame) {
            CHECK(s.node.evaluate(s.frame, out));
        }
        const Vec3 rootPos = out[0].transform.translation;
        const Vec3 childPos = out[1].transform.translation;
        CHECK(childPos.x > 0.5);
        CHECK_NEAR((childPos - rootPos).length(), 10.0, 1e-5);

        InvariantSetup noWind;
        noWind.buildVerticalChain(2, 10.0);
        noWind.node.physicsSettings.damping = 0.0f;
        noWind.node.physicsSettings.stiffness = 0.0f;
        noWind.node.physicsSettings.radius = 1.0f;
        noWind.node.gravity = Vec3::zero();
        noWind.node.initialize(noWind.skeleton, noWind.services);
        noWind.frame.time.deltaTime = 0.05;
        std::vector<BoneTransform> noWindOut;
        for (int frame = 0; frame < 4; ++frame) {
            noWind.node.evaluate(noWind.frame, noWindOut);
        }
        CHECK_NEAR(noWindOut[1].transform.translation.x, 0.0, 1e-9);
    }

    // --- Fixed substepping: one 2x frame equals two 1x frames ------------------
    {
        auto runBig = []() {
            InvariantSetup s;
            s.settings.useFixedSubstepping = true;
            s.settings.maxSubsteps = 4;
            s.buildHorizontalChain(3, 10.0);
            s.node.initialize(s.skeleton, s.services);
            s.frame.time.deltaTime = 2.0 / 60.0;
            std::vector<BoneTransform> out;
            s.node.evaluate(s.frame, out);
            return out;
        };
        auto runSmall = []() {
            InvariantSetup s;
            s.settings.useFixedSubstepping = true;
            s.settings.maxSubsteps = 4;
            s.buildHorizontalChain(3, 10.0);
            s.node.initialize(s.skeleton, s.services);
            s.frame.time.deltaTime = 1.0 / 60.0;
            std::vector<BoneTransform> out;
            s.node.evaluate(s.frame, out);
            s.node.evaluate(s.frame, out);
            return out;
        };
        const std::vector<BoneTransform> big = runBig();
        const std::vector<BoneTransform> small = runSmall();
        CHECK(big.size() == 3 && small.size() == 3);
        for (std::size_t index = 0; index < big.size() && index < small.size(); ++index) {
            CHECK(big[index].bone == small[index].bone);
            CHECK_NEAR(big[index].transform.translation.x, small[index].transform.translation.x, 1e-9);
            CHECK_NEAR(big[index].transform.translation.y, small[index].transform.translation.y, 1e-9);
            CHECK_NEAR(big[index].transform.translation.z, small[index].transform.translation.z, 1e-9);
        }
    }

    return kawaii_test::summary("kawaii_invariants_tests");
}
