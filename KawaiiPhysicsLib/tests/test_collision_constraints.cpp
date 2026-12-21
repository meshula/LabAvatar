#include "test_common.h"
#include "fakes/fake_skeleton.h"
#include "fakes/fake_services.h"

#include <KawaiiPhysics/Integration/CollisionWorld.h>
#include <KawaiiPhysics/Integration/Ground.h>
#include <KawaiiPhysics/Library/AnimNode_KawaiiPhysics.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsBoneConstraintsDataAsset.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsExternalForce_Basic.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsSimpleWorldCollision.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsSharedCollisionSubsystem.h>

#include <cmath>
#include <limits>
#include <memory>
#include <vector>

using namespace KawaiiPhysics;
using namespace kawaii_test_fakes;

namespace {

class TestGroundProvider : public GroundProvider {
public:
    GroundHit sample;
    GroundHit sampleGround(uint64_t queryingEntity, const Transform& componentToWorld) const override {
        (void)queryingEntity;
        (void)componentToWorld;
        return sample;
    }
};

class TestCollisionWorld : public CollisionWorld {
public:
    std::vector<CollisionHit> hits;
    mutable SphereSweepQuery lastQuery{};
    bool returnHits = false;

    bool sweepSphere(const SphereSweepQuery& query, std::vector<CollisionHit>& outHits) const override {
        lastQuery = query;
        outHits.insert(outHits.end(), hits.begin(), hits.end());
        return returnHits;
    }
};

struct CollisionSetup {
    FakeSkeleton skeleton;
    FakePose pose;
    Services services;
    SimulationSettings settings;
    EvaluationContext frame;
    PhysicsNode node;

    CollisionSetup() {
        settings.useFixedSubstepping = false;
        services.settings = &settings;
        frame.skeleton = &skeleton;
        frame.pose = &pose;
        frame.services = &services;
        frame.time.deltaTime = 0.1;
    }

    void buildTwoChildren() {
        const BoneIndex root = skeleton.addBone("root", kInvalidBone, {0.0, 0.0, 100.0});
        skeleton.addBone("a", root, {-5.0, 0.0, -10.0});
        skeleton.addBone("b", root, {5.0, 0.0, -10.0});
        pose.resizeTo(skeleton);
        node.rootBone.name = "root";
        node.physicsSettings.damping = 0.0f;
        node.physicsSettings.stiffness = 0.0f;
        node.physicsSettings.radius = 1.0f;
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
    // --- Plain bone constraints data conversion --------------------------------
    {
        BoneConstraintsData data;
        ModifyBoneConstraintData entry;
        entry.boneReference1.name = "a";
        entry.boneReference2.name = "b";
        entry.overrideCompliance = true;
        entry.complianceType = ComplianceType::Rubber;
        entry.excludeFromSubdivision = true;
        data.boneConstraintsData.push_back(entry);
        const std::vector<ModifyBoneConstraint> generated = data.generateBoneConstraints();
        CHECK(generated.size() == 1);
        CHECK(generated[0].bone1.name == "a");
        CHECK(generated[0].bone2.name == "b");
        CHECK(generated[0].overrideCompliance);
        CHECK(generated[0].complianceType == ComplianceType::Rubber);
        CHECK(generated[0].excludeFromSubdivision);
        CHECK(!generated[0].isValid());
    }

    // --- Bone constraint maintains separation between two chains ---------------
    {
        CollisionSetup s;
        const BoneIndex rootA = s.skeleton.addBone("rootA", kInvalidBone, {0.0, 0.0, 100.0});
        s.skeleton.addBone("a", rootA, {0.0, 0.0, -10.0});
        const BoneIndex rootB = s.skeleton.addBone("rootB", kInvalidBone, {10.0, 0.0, 100.0});
        s.skeleton.addBone("b", rootB, {0.0, 0.0, -10.0});
        s.pose.resizeTo(s.skeleton);
        s.node.rootBone.name = "rootA";
        RootBoneSetting additional;
        additional.rootBone.name = "rootB";
        s.node.additionalRootBones.push_back(additional);
        s.node.physicsSettings.damping = 0.0f;
        s.node.physicsSettings.stiffness = 0.0f;
        s.node.physicsSettings.radius = 1.0f;

        ModifyBoneConstraint constraint;
        constraint.bone1.name = "a";
        constraint.bone2.name = "b";
        s.node.boneConstraints.push_back(constraint);
        BoneConstraintsData data;
        ModifyBoneConstraintData dataConstraint;
        dataConstraint.boneReference1.name = "a";
        dataConstraint.boneReference2.name = "b";
        data.boneConstraintsData.push_back(dataConstraint);
        s.node.applyBoneConstraintsData(data);
        CHECK(s.node.boneConstraintsData.size() == 1);

        s.node.initialize(s.skeleton, s.services);
        auto force = std::make_unique<ExternalForceBasic>();
        force->forceDir = {400.0, 0.0, 0.0};
        force->applyBoneFilter.push_back({"a", 0});
        s.node.addExternalForce(std::move(force));

        std::vector<BoneTransform> out;
        CHECK(s.node.evaluate(s.frame, out));
        CHECK(s.node.modifyBones.size() == 4);
        CHECK(s.node.mergedBoneConstraints.size() == 2); // node constraint + data constraint
        const BoneTransform* aOut = s.findOutput(out, 1);
        const BoneTransform* bOut = s.findOutput(out, 3);
        CHECK(aOut != nullptr && bOut != nullptr);
        if (aOut && bOut) {
            const double distance = (aOut->transform.translation - bOut->transform.translation).length();
            CHECK(distance > 9.0);
            CHECK(distance < 11.0);
            CHECK(aOut->transform.translation.x > -5.0); // moved by force
        }
    }

    // --- Ground provider keeps bones above the ground --------------------------
    {
        CollisionSetup s;
        const BoneIndex root = s.skeleton.addBone("root", kInvalidBone, {0.0, 0.0, 5.0});
        s.skeleton.addBone("leg", root, {0.0, 0.0, -10.0});
        s.pose.resizeTo(s.skeleton);
        s.node.rootBone.name = "root";
        s.node.physicsSettings.radius = 1.0f;
        s.node.useSimpleWorldCollision = true;
        s.node.simpleWorldCollisionGroundCollision = true;
        s.node.gravity = {0.0, 0.0, -980.0};

        TestGroundProvider ground;
        ground.sample.hit = true;
        ground.sample.location = {0.0, 0.0, 0.0};
        ground.sample.normal = {0.0, 0.0, 1.0};
        s.services.groundProvider = &ground;
        s.node.initialize(s.skeleton, s.services);

        PreUpdateContext pre;
        pre.skeleton = &s.skeleton;
        pre.time = s.frame.time;
        pre.motion = s.frame.motion;
        pre.services = &s.services;
        s.node.preUpdate(pre);
        CHECK(s.node.hasGroundSample);

        std::vector<BoneTransform> out;
        for (int frame = 0; frame < 5; ++frame) {
            CHECK(s.node.evaluate(s.frame, out));
        }
        const BoneTransform* legOut = s.findOutput(out, 1);
        CHECK(legOut != nullptr);
        if (legOut) {
            CHECK(legOut->transform.translation.z >= 1.0 - 1e-4);
        }
    }

    // --- World collision sweep adapter ----------------------------------------
    {
        CollisionSetup s;
        s.buildTwoChildren();
        s.node.rootBone.name = "root";
        s.node.allowWorldCollision = true;
        TestCollisionWorld world;
        world.returnHits = true;
        CollisionHit hit;
        hit.location = {5.0, 0.0, 90.0};
        hit.normal = {1.0, 0.0, 0.0};
        hit.blocking = true;
        world.hits.push_back(hit);
        s.services.collisionWorld = &world;
        s.node.initialize(s.skeleton, s.services);
        std::vector<BoneTransform> out;
        CHECK(s.node.evaluate(s.frame, out));
        const BoneTransform* aOut = s.findOutput(out, 1);
        CHECK(aOut != nullptr);
        if (aOut) {
            CHECK(aOut->transform.translation.x > 3.0);
        }

        // Ignored bone hit is skipped.
        CollisionSetup s2;
        s2.buildTwoChildren();
        s2.node.allowWorldCollision = true;
        TestCollisionWorld world2;
        world2.returnHits = true;
        CollisionHit ignoredHit = hit;
        ignoredHit.hitBoneName = "a";
        world2.hits.push_back(ignoredHit);
        s2.services.collisionWorld = &world2;
        s2.node.initialize(s2.skeleton, s2.services);
        std::vector<BoneTransform> out2;
        CHECK(s2.node.evaluate(s2.frame, out2));
        const BoneTransform* aOut2 = s2.findOutput(out2, 1);
        CHECK(aOut2 != nullptr);
        if (aOut2) {
            CHECK_NEAR(aOut2->transform.translation.x, -5.0, 1e-6);
        }
    }

    // --- Shared collision registry protocol and consumption --------------------
    {
        SharedGroupKey group{7, 9};
        SharedCollisionRegistry registry(3);
        SharedCollisionData data;
        SphericalLimit sphere;
        sphere.location = {5.0, 0.0, 90.0};
        sphere.radius = 6.0f;
        data.sphericalLimits.push_back(sphere);

        registry.publishCollision(group, 0, data, 1); // source 0 rejected
        SharedCollisionData outData;
        CHECK(!registry.readMergedCollision(group, outData));
        registry.publishCollision(group, 42, data, 1);
        CHECK(registry.readMergedCollision(group, outData));
        CHECK(outData.sphericalLimits.size() == 1);
        CHECK_NEAR(outData.sphericalLimits[0].radius, 6.0, 1e-6);

        // Expiry after max age.
        SharedCollisionData other;
        registry.publishCollision(group, 43, other, 10);
        registry.removeCollisionSource(group, 43);
        CHECK(!registry.readMergedCollision(group, outData));

        registry.publishCollision(group, 44, data, 11);
        CHECK(registry.readMergedCollision(group, outData));
        registry.removeCollisionSource(group, 44);
        CHECK(!registry.readMergedCollision(group, outData));

        // Simple-world desc merge and publication.
        SimpleWorldCollisionDesc descA;
        descA.gatherIntervalSec = 0.5f;
        descA.gatherRadiusOverride = 10.0f;
        descA.objectTypes = {2};
        descA.convexFallbackShape = SimpleWorldConvexFallbackShape::BoundingSphere;
        descA.skeletalMeshCollision = SimpleWorldSkeletalMeshCollision::BoundingBox;
        descA.gatherScope = SimpleWorldGatherScope::SkeletalMeshComponent;
        SimpleWorldCollisionDesc descB;
        descB.gatherIntervalSec = 0.2f;
        descB.gatherRadiusOverride = 20.0f;
        descB.objectTypes = {};
        descB.convexFallbackShape = SimpleWorldConvexFallbackShape::BoundingBox;
        descB.skeletalMeshCollision = SimpleWorldSkeletalMeshCollision::PhysicsAsset;
        descB.gatherScope = SimpleWorldGatherScope::ActorFamily;
        descB.gatherFamilyMembers = true;
        descB.providerDisabled = false;
        registry.publishSimpleWorldDesc(group, 1, descA, 12);
        registry.publishSimpleWorldDesc(group, 2, descB, 12);
        SimpleWorldCollisionDesc mergedDesc;
        CHECK(registry.readMergedSimpleWorldDesc(group, mergedDesc));
        CHECK_NEAR(mergedDesc.gatherIntervalSec, 0.2, 1e-6);
        CHECK_NEAR(mergedDesc.gatherRadiusOverride, 20.0, 1e-6);
        CHECK(mergedDesc.gatherRadiusAllOverridden);
        CHECK(mergedDesc.gatherScope == SimpleWorldGatherScope::ActorFamily);
        CHECK(mergedDesc.skeletalMeshCollision == SimpleWorldSkeletalMeshCollision::PhysicsAsset);
        CHECK(mergedDesc.gatherFamilyMembers);
        CHECK(mergedDesc.objectTypes.size() == 3); // explicit + WorldStatic/WorldDynamic
        registry.removeSimpleWorldDesc(group, 1);
        registry.removeSimpleWorldDesc(group, 2);
        CHECK(!registry.readMergedSimpleWorldDesc(group, mergedDesc));

        // Publisher state and gust queue.
        SharedPublisherState state;
        state.publisherEnabled = true;
        state.simpleWorldEnabled = true;
        state.wind.time = 3.5f;
        CHECK(!registry.publishPublisherState(group, 0, state, 12));
        CHECK(registry.publishPublisherState(group, 5, state, 12));
        SharedPublisherState readState;
        CHECK(registry.readPublisherState(group, readState));
        CHECK(readState.publisherEnabled);
        CHECK_NEAR(readState.wind.time, 3.5, 1e-6);
        GustRequest gust;
        gust.strength = 4.0f;
        registry.requestGust(group, gust);
        std::vector<GustRequest> gusts;
        CHECK(registry.takeGustRequests(group, gusts));
        CHECK(gusts.size() == 1);
        CHECK_NEAR(gusts[0].strength, 4.0, 1e-6);
        CHECK(!registry.takeGustRequests(group, gusts));

        // Simulation consumption of shared collision.
        CollisionSetup s;
        s.buildTwoChildren();
        s.node.useSharedCollision = true;
        s.node.sharedCollisionGroup = group;
        SharedCollisionRegistry simRegistry;
        simRegistry.publishCollision(group, 1, data, 1);
        s.services.sharedCollision = &simRegistry;
        s.node.initialize(s.skeleton, s.services);
        std::vector<BoneTransform> out;
        CHECK(s.node.evaluate(s.frame, out));
        const BoneTransform* aOut = s.findOutput(out, 1);
        CHECK(aOut != nullptr);
        if (aOut) {
            CHECK(aOut->transform.translation.x < -3.0);
        }
    }

    // --- Simple-world collision pure helpers ----------------------------------
    {
        SimpleWorldCollisionDesc descA;
        descA.gatherIntervalSec = 0.5f;
        descA.gatherRadiusOverride = 10.0f;
        descA.objectTypes = {2};
        descA.groundCollision = false;
        descA.gatherScope = SimpleWorldGatherScope::SkeletalMeshComponent;
        SimpleWorldCollisionDesc descB;
        descB.gatherIntervalSec = 0.2f;
        descB.gatherRadiusOverride = 0.0f;
        descB.objectTypes = {};
        descB.gatherRadiusAllOverridden = true;
        descB.gatherScope = SimpleWorldGatherScope::ActorFamily;
        descB.gatherFamilyMembers = true;
        descB.providerDisabled = true;
        descB.groundCollision = true;
        const SimpleWorldCollisionDesc merged = SimpleWorldCollisionDesc::merge({descA, descB});
        CHECK_NEAR(merged.gatherIntervalSec, 0.2, 1e-6);
        CHECK_NEAR(merged.gatherRadiusOverride, 10.0, 1e-6);
        CHECK(!merged.gatherRadiusAllOverridden);
        CHECK(merged.groundCollision);
        CHECK(merged.gatherScope == SimpleWorldGatherScope::ActorFamily);
        CHECK(merged.gatherFamilyMembers);
        CHECK(!merged.providerDisabled);
        CHECK(SimpleWorldCollisionDesc::merge({}).gatherIntervalSec == 0.2f);

        SimpleWorldCollisionDesc changed = descA;
        changed.gatherIntervalSec = 0.9f;
        CHECK(!SimpleWorldCollisionDesc::doesChangeRequireRegather(descA, changed));
        changed = descA;
        changed.groundCollision = true;
        CHECK(SimpleWorldCollisionDesc::doesChangeRequireRegather(descA, changed));

        CHECK(SimpleWorldCollision::isGatherInputValid({0.0, 0.0, 0.0}, 10.0f));
        CHECK(!SimpleWorldCollision::isGatherInputValid({0.0, 0.0, 0.0}, 0.0f));
        CHECK(!SimpleWorldCollision::shouldUseGatherOrder(5, 5));
        CHECK(SimpleWorldCollision::shouldUseGatherOrder(6, 5));
        const float distances[] = {4.0f, 1.0f, 1.0f, 9.0f};
        std::vector<int32_t> order;
        SimpleWorldCollision::sortGatherOrderByDistance(distances, order);
        CHECK(order.size() == 4);
        CHECK(order[0] == 1 && order[1] == 2 && order[2] == 0 && order[3] == 3);

        BoxLimit groundBox;
        CHECK(SimpleWorldCollision::buildSimpleWorldGroundBox({1.0, 2.0, 0.0}, {0.0, 0.0, 1.0}, 5.0f, groundBox));
        CHECK_NEAR(groundBox.location.z, -10.0, 1e-6);
        CHECK_NEAR(groundBox.extent.x, 5.0, 1e-6);
        CHECK_NEAR(groundBox.extent.z, 10.0, 1e-6);
        CHECK(groundBox.sourceType == CollisionSourceType::SimpleWorld);
        CHECK(!SimpleWorldCollision::buildSimpleWorldGroundBox(
            {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}, {0.0, 0.0, 1.0}, 5.0f, groundBox));

        Transform componentTM;
        componentTM.translation = {1.0, 0.0, 0.0};
        componentTM.rotation = Quat::fromAxisAngle(Vec3::axisZ(), kPi * 0.5);
        const BoxLimit localBox = SimpleWorldCollision::makeSimpleWorldGroundBoxLocal(groundBox, componentTM);
        const BoxLimit roundTrip = SimpleWorldCollision::transformSimpleWorldGroundBox(localBox, componentTM);
        CHECK_NEAR(roundTrip.location.x, groundBox.location.x, 1e-6);
        CHECK_NEAR(roundTrip.location.y, groundBox.location.y, 1e-6);
        CHECK_NEAR(roundTrip.location.z, groundBox.location.z, 1e-6);

        SharedCollisionData local;
        SphericalLimit localSphere;
        localSphere.location = {1.0, 0.0, 0.0};
        localSphere.radius = 2.0f;
        local.sphericalLimits.push_back(localSphere);
        BoxLimit localBoxLimit;
        localBoxLimit.location = {1.0, 0.0, 0.0};
        local.boxLimits.push_back(localBoxLimit);
        SharedCollisionData worldData;
        SimpleWorldCollision::appendLocalLimitsTransformed(local, componentTM, worldData, 0.5f);
        CHECK(worldData.sphericalLimits.size() == 1);
        CHECK_NEAR(worldData.sphericalLimits[0].radius, 1.0, 1e-6);
        CHECK_NEAR(worldData.sphericalLimits[0].location.x, 1.0, 1e-6);
        CHECK_NEAR(worldData.sphericalLimits[0].location.y, 1.0, 1e-6);
        CHECK(worldData.boxLimits.size() == 1);
        CHECK(worldData.boxLimits[0].sourceType == CollisionSourceType::SimpleWorld);

        SharedCollisionData faded;
        SimpleWorldCollision::appendFadedLocalLimits(local, 0.4f, componentTM, faded, 0.5f);
        CHECK(faded.sphericalLimits.size() == 1);
        CHECK_NEAR(faded.sphericalLimits[0].radius, 0.8, 1e-6);
        CHECK(faded.boxLimits.empty());
        SimpleWorldCollision::appendFadedLocalLimits(local, 0.75f, componentTM, faded, 0.5f);
        CHECK(faded.boxLimits.size() == 1);

        BoxSphereBounds bounds;
        const BoxSphereBounds members[] = {
            {{0.0, 0.0, 0.0}, 5.0, 8.0},
            {{10.0, 0.0, 0.0}, 5.0, 8.0},
        };
        CHECK(SimpleWorldCollision::computeSimpleWorldGatherBounds(members, bounds));
        CHECK_NEAR(bounds.origin.x, 5.0, 1e-6);
        CHECK_NEAR(bounds.boxExtent, 10.0, 1e-6);
        CHECK_NEAR(bounds.sphereRadius, 13.0, 1e-6);
        CHECK(!SimpleWorldCollision::computeSimpleWorldGatherBounds({}, bounds));

        SharedCollisionData boundsLimits;
        SimpleWorldCollision::appendBoundsLocalLimits(BoxSphereBounds{{0.0, 0.0, 0.0}, 3.0, 5.0},
                                                       Transform::identity(),
                                                       SimpleWorldConvexFallbackShape::BoundingBox,
                                                       boundsLimits);
        CHECK(boundsLimits.boxLimits.size() == 1);
        CHECK_NEAR(boundsLimits.boxLimits[0].extent.x, 3.0, 1e-6);
        boundsLimits.boxLimits.clear();
        SimpleWorldCollision::appendBoundsLocalLimits(BoxSphereBounds{{0.0, 0.0, 0.0}, 3.0, 5.0},
                                                       Transform::identity(),
                                                       SimpleWorldConvexFallbackShape::BoundingSphere,
                                                       boundsLimits);
        CHECK(boundsLimits.sphericalLimits.size() == 1);
        CHECK_NEAR(boundsLimits.sphericalLimits[0].radius, 5.0, 1e-6);

        SimpleWorldCollisionSettings collisionSettings;
        collisionSettings.enabled = false;
        collisionSettings.gatherInterval = 0.4f;
        collisionSettings.overrideGatherRadius = true;
        collisionSettings.gatherRadius = 55.0f;
        collisionSettings.overrideCollisionChannel = true;
        collisionSettings.collisionChannel = 3;
        collisionSettings.objectTypes = {4, 5};
        const SimpleWorldCollisionDesc built = SimpleWorldCollision::buildSimpleWorldCollisionDesc(collisionSettings);
        CHECK_NEAR(built.gatherIntervalSec, 0.4, 1e-6);
        CHECK_NEAR(built.gatherRadiusOverride, 55.0, 1e-6);
        CHECK(built.collisionChannel == 3);
        CHECK(built.providerDisabled);
        CHECK(built.objectTypes.size() == 2);
    }

    return kawaii_test::summary("kawaii_collision_constraints_tests");
}
