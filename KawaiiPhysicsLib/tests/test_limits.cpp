#include "test_common.h"

#include <KawaiiPhysics/Library/KawaiiPhysicsCollisionLimits.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsRuntimeInfoTypes.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsSharedCollisionTypes.h>

using namespace KawaiiPhysics;

int main() {
    // Base and spherical defaults.
    const SphericalLimit sphere;
    CHECK(sphere.enabled);
    CHECK(sphere.sourceType == CollisionSourceType::AnimNode);
    CHECK(sphere.limitType == SphericalLimitType::Outer);
    CHECK_NEAR(sphere.radius, 5.0, 1e-7);
    CHECK_NEAR(sphere.location.x, 0.0, 1e-12);

    // Capsule runtime cache with identity and rotated orientation.
    CapsuleLimit capsule;
    capsule.location = {1.0, 2.0, 3.0};
    capsule.length = 10.0f;
    capsule.updateRuntimeCache();
    CHECK_NEAR(capsule.cachedStartPoint.x, 1.0, 1e-12);
    CHECK_NEAR(capsule.cachedStartPoint.y, 2.0, 1e-12);
    CHECK_NEAR(capsule.cachedStartPoint.z, 8.0, 1e-12);
    CHECK_NEAR(capsule.cachedEndPoint.x, 1.0, 1e-12);
    CHECK_NEAR(capsule.cachedEndPoint.y, 2.0, 1e-12);
    CHECK_NEAR(capsule.cachedEndPoint.z, -2.0, 1e-12);
    CHECK_NEAR(capsule.cachedFallbackPushDir.x, 1.0, 1e-12);
    CHECK_NEAR(capsule.cachedFallbackPushDir.y, 0.0, 1e-12);

    capsule.rotation = Quat::fromAxisAngle(Vec3::axisY(), kPi * 0.5);
    capsule.length = 4.0f;
    capsule.updateRuntimeCache();
    // +Z rotates to +X around Y by +90 deg.
    CHECK_NEAR(capsule.cachedStartPoint.x, 3.0, 1e-9);
    CHECK_NEAR(capsule.cachedStartPoint.y, 2.0, 1e-9);
    CHECK_NEAR(capsule.cachedStartPoint.z, 3.0, 1e-9);
    CHECK_NEAR(capsule.cachedEndPoint.x, -1.0, 1e-9);
    CHECK_NEAR(capsule.cachedFallbackPushDir.z, -1.0, 1e-9);

    // Tapered capsule cache, clamping and sphere fallback.
    TaperedCapsuleLimit tapered;
    tapered.radius0 = 2.0f;
    tapered.radius1 = 2.0f;
    tapered.length = 10.0f;
    tapered.location = {0.0, 0.0, 1.0};
    CHECK(!tapered.usesSphereFallback());
    CHECK_NEAR(tapered.fallbackSphereRadius(), 2.0, 1e-7);
    tapered.updateRuntimeCache();
    CHECK_NEAR(tapered.cachedStartPoint.z, 6.0, 1e-12);
    CHECK_NEAR(tapered.cachedEndPoint.z, -4.0, 1e-12);
    CHECK_NEAR(tapered.cachedSegment.z, -10.0, 1e-12);
    CHECK_NEAR(tapered.cachedSegmentSizeSq, 100.0, 1e-9);
    CHECK_NEAR(tapered.cachedFallbackPushDir.x, 1.0, 1e-12);

    TaperedCapsuleLimit degenerate;
    degenerate.radius0 = 5.0f;
    degenerate.radius1 = 1.0f;
    degenerate.length = 0.1f;
    degenerate.location = {0.0, 0.0, 1.0};
    CHECK(degenerate.usesSphereFallback());
    CHECK_NEAR(degenerate.fallbackSphereRadius(), 5.0, 1e-7);
    const Vec3 degenerateCenter = degenerate.fallbackSphereCenter();
    CHECK_NEAR(degenerateCenter.z, 1.0 + 0.05, 1e-7);

    TaperedCapsuleLimit clamped;
    clamped.radius0 = -1.0f;
    clamped.radius1 = -2.0f;
    clamped.length = -5.0f;
    CHECK_NEAR(clamped.clampedRadius0(), 0.0, 1e-7);
    CHECK_NEAR(clamped.clampedRadius1(), 0.0, 1e-7);
    CHECK_NEAR(clamped.effectiveLength(), 0.0, 1e-7);
    CHECK(clamped.usesSphereFallback());
    CHECK_NEAR(clamped.fallbackSphereRadius(), 0.0, 1e-7);

    // Box clamping and cache.
    BoxLimit box;
    box.location = {2.0, 3.0, 4.0};
    box.extent = {5.0, -1.0, 2.0};
    const Vec3 clampedExtent = box.clampedExtent();
    CHECK_NEAR(clampedExtent.x, 5.0, 1e-12);
    CHECK_NEAR(clampedExtent.y, 0.0, 1e-12);
    CHECK_NEAR(clampedExtent.z, 2.0, 1e-12);
    box.updateRuntimeCache();
    CHECK_NEAR(box.cachedLocalBox.min.x, -5.0, 1e-12);
    CHECK_NEAR(box.cachedLocalBox.max.y, 0.0, 1e-12);
    CHECK_NEAR(box.cachedBoxTransform.translation.z, 4.0, 1e-12);

    // Planar normal cache follows rotation Z axis.
    PlanarLimit planar;
    planar.rotation = Quat::fromAxisAngle(Vec3::axisY(), kPi * 0.5);
    planar.updateRuntimeCache();
    CHECK_NEAR(planar.cachedNormal.x, 1.0, 1e-9);
    CHECK_NEAR(planar.cachedNormal.y, 0.0, 1e-9);
    CHECK_NEAR(planar.cachedNormal.z, 0.0, 1e-9);
    CHECK(!planar.hasPreviousStepPlane);

    // Convex cache and debug data storage.
    ConvexLimit convex;
    convex.location = {1.0, 2.0, 3.0};
    convex.rotation = Quat::fromAxisAngle(Vec3::axisZ(), kPi * 0.5);
    convex.localPlanes.push_back(Plane{1.0, 0.0, 0.0, 0.0});
    convex.localVertices.push_back(Vec3{0.0, 0.0, 0.0});
    convex.localEdges.push_back(0);
    convex.updateRuntimeCache();
    CHECK_NEAR(convex.cachedConvexTransform.translation.y, 2.0, 1e-12);
    CHECK_NEAR(convex.cachedConvexTransform.rotation.axisX().y, 1.0, 1e-9);
    CHECK(convex.localPlanes.size() == 1);
    CHECK(convex.localVertices.size() == 1);

    // Shared collision data container.
    SharedCollisionData shared;
    CHECK(shared.isEmpty());
    shared.sphericalLimits.push_back(sphere);
    CHECK(!shared.isEmpty());
    shared.reset();
    CHECK(shared.isEmpty());

    // Runtime diagnostic structs carry the same shape fields.
    RuntimeLimitInfo limitInfo;
    limitInfo.limitType = CollisionLimitType::TaperedCapsule;
    limitInfo.sourceType = CollisionSourceType::SimpleWorld;
    limitInfo.radius0 = 2.0f;
    limitInfo.radius1 = 1.0f;
    limitInfo.innerSphere = true;
    CHECK(limitInfo.limitType == CollisionLimitType::TaperedCapsule);
    CHECK(limitInfo.sourceType == CollisionSourceType::SimpleWorld);
    CHECK(limitInfo.innerSphere);

    return kawaii_test::summary("kawaii_limits_tests");
}
