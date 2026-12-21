#include "test_common.h"
#include "fakes/fake_skeleton.h"
#include "fakes/fake_services.h"

#include <KawaiiPhysics/Library/AnimNode_KawaiiPhysics.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsMirrorUtils.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsSyncBone.h>

#include <cmath>
#include <vector>

using namespace KawaiiPhysics;
using namespace kawaii_test_fakes;

namespace {

struct SimSetup {
    FakeSkeleton skeleton;
    FakePose pose;
    Services services;
    SimulationSettings settings;
    EvaluationContext frame;
    PhysicsNode node;

    SimSetup() {
        settings.useFixedSubstepping = false;
        settings.maxSubsteps = 4;
        services.settings = &settings;
        frame.skeleton = &skeleton;
        frame.pose = &pose;
        frame.services = &services;
    }

    void buildChain(int count, double spacing, const Vec3& rootPosition) {
        BoneIndex parent = skeleton.addBone("root", kInvalidBone, rootPosition);
        for (int index = 1; index < count; ++index) {
            parent = skeleton.addBone("bone" + std::to_string(index), parent, {0.0, 0.0, -spacing});
        }
        pose.resizeTo(skeleton);
        node.rootBone.name = "root";
    }

    BoneTransform* findOutput(std::vector<BoneTransform>& out, BoneIndex bone) {
        for (BoneTransform& entry : out) {
            if (entry.bone == bone) {
                return &entry;
            }
        }
        return nullptr;
    }
};

} // namespace

int main() {
    // --- Chain initialization, gravity, stiffness, length restore -------------
    {
        SimSetup s;
        const BoneIndex chainRoot = s.skeleton.addBone("root", kInvalidBone, {0.0, 0.0, 100.0});
        const BoneIndex chainChild = s.skeleton.addBone("bone1", chainRoot, {10.0, 0.0, 0.0});
        s.skeleton.addBone("bone2", chainChild, {10.0, 0.0, 0.0});
        s.pose.resizeTo(s.skeleton);
        s.node.rootBone.name = "root";
        s.node.physicsSettings.damping = 0.1f;
        s.node.physicsSettings.stiffness = 0.05f;
        s.node.physicsSettings.radius = 1.0f;
        s.node.gravity = {0.0, 0.0, -980.0};
        s.node.initialize(s.skeleton, s.services);

        s.frame.time.deltaTime = 0.1;
        std::vector<BoneTransform> out;
        CHECK(s.node.evaluate(s.frame, out));
        CHECK(s.node.modifyBones.size() == 3);
        CHECK(out.size() == 3);
        CHECK(out[0].bone == 0 && out[1].bone == 1 && out[2].bone == 2);
        CHECK(s.node.modifyBones[0].skipSimulate);
        CHECK(!s.node.modifyBones[1].skipSimulate && !s.node.modifyBones[2].skipSimulate);

        const Vec3 rootPos = out[0].transform.translation;
        const Vec3 childPos = out[1].transform.translation;
        const Vec3 tipPos = out[2].transform.translation;
        CHECK_NEAR(rootPos.x, 0.0, 1e-9);
        CHECK_NEAR(rootPos.z, 100.0, 1e-9);
        CHECK(childPos.z < 100.0);
        CHECK(childPos.x > 0.0);
        CHECK(tipPos.z < childPos.z);
        CHECK_NEAR((childPos - rootPos).length(), 10.0, 1e-5);
        CHECK_NEAR((tipPos - childPos).length(), 10.0, 1e-5);
        RuntimeNodeInfo info;
        s.node.buildRuntimeInfo(info);
        CHECK(info.evaluated);
        CHECK(info.bones.size() == 3);
        CHECK(info.bones[0].boneName == "root");
        CHECK(info.rootBone == "root");

        // Move the whole input pose; root follows and chain length holds.
        for (int index = 0; index < 3; ++index) {
            Transform& transform = s.pose.component[static_cast<std::size_t>(index)];
            transform.translation.x += 5.0;
        }
        std::vector<BoneTransform> out2;
        CHECK(s.node.evaluate(s.frame, out2));
        CHECK(out2.size() == 3);
        CHECK_NEAR(out2[0].transform.translation.x, 5.0, 1e-6);
        CHECK_NEAR((out2[1].transform.translation - out2[0].transform.translation).length(), 10.0, 1e-5);
        CHECK_NEAR((out2[2].transform.translation - out2[1].transform.translation).length(), 10.0, 1e-5);

        // Reset and rebuild.
        s.node.resetDynamics();
        CHECK(s.node.modifyBones.empty());
        std::vector<BoneTransform> out3;
        CHECK(s.node.evaluate(s.frame, out3));
        CHECK(s.node.modifyBones.size() == 3);
    }

    // --- Determinism with fixed substeps --------------------------------------
    {
        auto runSimulation = []() {
            SimSetup s;
            s.settings.useFixedSubstepping = true;
            s.settings.maxSubsteps = 4;
            s.buildChain(4, 8.0, {0.0, 0.0, 120.0});
            s.node.gravity = {0.0, 0.0, -980.0};
            s.node.physicsSettings.damping = 0.15f;
            s.node.physicsSettings.stiffness = 0.08f;
            s.node.physicsSettings.radius = 1.5f;
            s.node.initialize(s.skeleton, s.services);
            s.frame.time.deltaTime = 1.0 / 60.0;
            std::vector<BoneTransform> out;
            for (int frame = 0; frame < 30; ++frame) {
                s.node.evaluate(s.frame, out);
            }
            std::vector<Vec3> result;
            for (const BoneTransform& entry : out) {
                result.push_back(entry.transform.translation);
            }
            return result;
        };
        const std::vector<Vec3> first = runSimulation();
        const std::vector<Vec3> second = runSimulation();
        CHECK(first.size() == 4 && second.size() == 4);
        for (std::size_t index = 0; index < first.size() && index < second.size(); ++index) {
            CHECK_NEAR(first[index].x, second[index].x, 1e-12);
            CHECK_NEAR(first[index].y, second[index].y, 1e-12);
            CHECK_NEAR(first[index].z, second[index].z, 1e-12);
            CHECK(isFinite(first[index].x) && isFinite(first[index].y) && isFinite(first[index].z));
        }
    }

    // --- Spherical collision pushes the chain sideways ------------------------
    {
        SimSetup s;
        s.buildChain(2, 10.0, {0.0, 0.0, 100.0});
        s.node.physicsSettings.damping = 0.0f;
        s.node.physicsSettings.stiffness = 0.0f;
        s.node.physicsSettings.radius = 1.0f;
        SphericalLimit limit;
        limit.location = {5.0, 0.0, 90.0};
        limit.radius = 6.0f;
        limit.limitType = SphericalLimitType::Outer;
        s.node.sphericalLimits.push_back(limit);
        s.node.initialize(s.skeleton, s.services);
        s.frame.time.deltaTime = 0.1;
        std::vector<BoneTransform> out;
        CHECK(s.node.evaluate(s.frame, out));
        const Vec3 rootPos = out[0].transform.translation;
        const Vec3 childPos = out[1].transform.translation;
        CHECK(childPos.x < -1.0);
        CHECK_NEAR((childPos - rootPos).length(), 10.0, 1e-5);
    }

    // --- Angle limit keeps bone direction within cone -------------------------
    {
        SimSetup s;
        s.buildChain(2, 10.0, {0.0, 0.0, 100.0});
        s.node.physicsSettings.damping = 0.0f;
        s.node.physicsSettings.stiffness = 0.0f;
        s.node.physicsSettings.radius = 1.0f;
        s.node.physicsSettings.limitAngleMode = LimitAngleMode::Cone;
        s.node.physicsSettings.limitAngle = 30.0f;
        s.node.simpleExternalForce = {500.0, 0.0, 0.0};
        s.node.initialize(s.skeleton, s.services);
        s.frame.time.deltaTime = 0.1;
        std::vector<BoneTransform> out;
        for (int frame = 0; frame < 5; ++frame) {
            CHECK(s.node.evaluate(s.frame, out));
        }
        const Vec3 boneDir = (out[1].transform.translation - out[0].transform.translation).safeNormalized(Vec3::zero());
        const Vec3 poseDir{0.0, 0.0, -1.0};
        const double angleDegrees = radiansToDegrees(std::acos(clamp(boneDir.dot(poseDir), -1.0, 1.0)));
        CHECK(angleDegrees <= 30.5);
        CHECK(out[1].transform.translation.x > 0.0);
        CHECK_NEAR((out[1].transform.translation - out[0].transform.translation).length(), 10.0, 1e-5);
    }

    // --- Sync bone moves target chain with source bone -------------------------
    {
        SimSetup s;
        const BoneIndex hips = s.skeleton.addBone("hips", kInvalidBone, {0.0, 0.0, 100.0});
        const BoneIndex leg = s.skeleton.addBone("leg", hips, {0.0, 0.0, -50.0});
        const BoneIndex skirtRoot = s.skeleton.addBone("skirtRoot", hips, {10.0, 0.0, -50.0});
        const BoneIndex skirt1 = s.skeleton.addBone("skirt1", skirtRoot, {0.0, 0.0, -10.0});
        s.pose.resizeTo(s.skeleton);
        s.node.rootBone.name = "hips";
        s.node.physicsSettings.damping = 0.0f;
        s.node.physicsSettings.stiffness = 0.5f;
        s.node.physicsSettings.radius = 1.0f;
        SyncBone syncBone;
        syncBone.bone.name = "leg";
        SyncTargetRoot targetRoot;
        targetRoot.bone.name = "skirtRoot";
        targetRoot.includeChildBones = true;
        syncBone.targetRoots.push_back(targetRoot);
        s.node.syncBones.push_back(syncBone);
        s.node.initialize(s.skeleton, s.services);
        s.frame.time.deltaTime = 0.05;
        std::vector<BoneTransform> out;
        CHECK(s.node.evaluate(s.frame, out));
        // Move source leg pose by +5 in X; skirt targets should be synced too.
        s.pose.setComponentTranslation(leg, {5.0, 0.0, 50.0});
        CHECK(s.node.evaluate(s.frame, out));
        const BoneTransform* rootOut = s.findOutput(out, skirtRoot);
        const BoneTransform* childOut = s.findOutput(out, skirt1);
        CHECK(rootOut != nullptr && childOut != nullptr);
        if (rootOut && childOut) {
            CHECK(rootOut->transform.translation.x > 13.0);
            CHECK(rootOut->transform.translation.x < 16.0);
            CHECK(childOut->transform.translation.x > 13.0);
            CHECK(childOut->transform.translation.x < 16.0);
            CHECK_NEAR((childOut->transform.translation - rootOut->transform.translation).length(), 10.0, 1e-3);
        }
    }

    // --- Mirror utilities -------------------------------------------------------
    {
        const Vec3 mirrorSource{1.0, 2.0, 3.0};
        const Vec3 mirroredX = MirrorUtils::mirrorVector(mirrorSource, Axis::X);
        const Vec3 mirroredY = MirrorUtils::mirrorVector(mirrorSource, Axis::Y);
        const Vec3 mirroredZ = MirrorUtils::mirrorVector(mirrorSource, Axis::Z);
        CHECK_NEAR(mirroredX.x, -1.0, 1e-12);
        CHECK_NEAR(mirroredX.y, 2.0, 1e-12);
        CHECK_NEAR(mirroredX.z, 3.0, 1e-12);
        CHECK_NEAR(mirroredY.y, -2.0, 1e-12);
        CHECK_NEAR(mirroredZ.z, -3.0, 1e-12);
        const Quat rotation = Quat::fromAxisAngle(Vec3::axisZ(), degreesToRadians(40.0));
        const Quat mirrored = MirrorUtils::mirrorQuat(rotation, Axis::X);
        CHECK_NEAR(mirrored.x, rotation.x, 1e-12);
        CHECK_NEAR(mirrored.y, -rotation.y, 1e-12);
        CHECK_NEAR(mirrored.z, -rotation.z, 1e-12);
        CHECK_NEAR(mirrored.w, rotation.w, 1e-12);

        const Vec3 mirroredOffset = MirrorUtils::mirrorOffsetLocation({1.0, 2.0, 3.0}, Transform::identity(),
                                                                     Transform::identity(), Axis::X);
        CHECK_NEAR(mirroredOffset.x, -1.0, 1e-12);
        CHECK_NEAR(mirroredOffset.y, 2.0, 1e-12);
        CHECK_NEAR(mirroredOffset.z, 3.0, 1e-12);

        FakeSkeleton skeleton;
        const BoneIndex root = skeleton.addBone("root", kInvalidBone, {0.0, 0.0, 10.0});
        skeleton.addBone("child", root, {2.0, 0.0, 0.0});
        std::vector<Transform> refs;
        MirrorUtils::buildComponentSpaceRefTransforms(skeleton, refs);
        CHECK(refs.size() == 2);
        CHECK_NEAR(refs[1].translation.x, 2.0, 1e-12);
        CHECK_NEAR(refs[1].translation.z, 10.0, 1e-12);

        std::vector<PlanarLimit> previous(1);
        previous[0].sourceType = CollisionSourceType::Mirror;
        previous[0].drivingBone.name = "bone";
        previous[0].previousStepPlane = Plane(0.0, 0.0, 1.0, 5.0);
        previous[0].hasPreviousStepPlane = true;
        std::vector<PlanarLimit> current(1);
        current[0].sourceType = CollisionSourceType::Mirror;
        current[0].drivingBone.name = "bone";
        MirrorUtils::restoreMirroredPlanarHistory(previous, current);
        CHECK(current[0].hasPreviousStepPlane);
        CHECK_NEAR(current[0].previousStepPlane.w, 5.0, 1e-12);
    }

    return kawaii_test::summary("kawaii_simulation_tests");
}
