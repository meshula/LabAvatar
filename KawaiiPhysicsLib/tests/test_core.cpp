// Scaffold smoke test: core vocabulary math and portable contract headers compile.
#include "test_common.h"

#include <KawaiiPhysics/Integration/CollisionWorld.h>
#include <KawaiiPhysics/Integration/Curves.h>
#include <KawaiiPhysics/Integration/Diagnostics.h>
#include <KawaiiPhysics/Integration/Evaluation.h>
#include <KawaiiPhysics/Integration/ExternalForce.h>
#include <KawaiiPhysics/Integration/Ground.h>
#include <KawaiiPhysics/Integration/Pose.h>
#include <KawaiiPhysics/Integration/SharedCollision.h>
#include <KawaiiPhysics/Integration/Skeleton.h>
#include <KawaiiPhysics/Integration/Wind.h>
#include <KawaiiPhysics/Library/CoreTypes.h>

#include <string>

using namespace KawaiiPhysics;

int main() {
    // Vec3 basics.
    const Vec3 a{1.0, 2.0, 3.0};
    const Vec3 b{4.0, 5.0, 6.0};
    CHECK_NEAR(a.dot(b), 32.0, 1e-12);
    const Vec3 cross = a.cross(b);
    CHECK_NEAR(cross.x, -3.0, 1e-12);
    CHECK_NEAR(cross.y, 6.0, 1e-12);
    CHECK_NEAR(cross.z, -3.0, 1e-12);
    const Vec3 normalized = Vec3{3.0, 4.0, 0.0}.normalized();
    CHECK_NEAR(normalized.x, 0.6, 1e-12);
    CHECK_NEAR(normalized.y, 0.8, 1e-12);
    CHECK_NEAR(normalized.z, 0.0, 1e-12);
    CHECK(Vec3::zero().safeNormalized(Vec3::axisZ()).z == 1.0);

    // Math helpers.
    CHECK_NEAR(clamp(1.5, 0.0, 1.0), 1.0, 1e-12);
    CHECK_NEAR(lerp(2.0, 6.0, 0.25), 3.0, 1e-12);
    CHECK_NEAR(degreesToRadians(180.0), kPi, 1e-12);
    CHECK_NEAR(radiansToDegrees(kPi), 180.0, 1e-12);
    CHECK(isFinite(1.0));
    CHECK(!isFinite(std::numeric_limits<double>::quiet_NaN()));
    CHECK(isNearlyEqual(1.0, 1.001, 0.01));

    // Quaternion rotation and inverse.
    const Quat ninetyZ = Quat::fromAxisAngle(Vec3::axisZ(), kPi * 0.5);
    const Vec3 rotatedX = ninetyZ.rotateVector(Vec3::axisX());
    CHECK_NEAR(rotatedX.x, 0.0, 1e-12);
    CHECK_NEAR(rotatedX.y, 1.0, 1e-12);
    CHECK_NEAR(rotatedX.z, 0.0, 1e-12);
    const Vec3 unrotatedX = ninetyZ.inverse().rotateVector(rotatedX);
    CHECK_NEAR(unrotatedX.x, 1.0, 1e-12);
    CHECK_NEAR(unrotatedX.y, 0.0, 1e-12);

    // Transform composition and inverse.
    Transform parent{};
    parent.translation = {10.0, 0.0, 0.0};
    parent.rotation = ninetyZ;
    parent.scale = {2.0, 2.0, 2.0};

    Transform local{};
    local.translation = {1.0, 0.0, 0.0};

    const Transform combined = parent * local;
    const Vec3 point = combined.transformPosition({0.0, 0.0, 0.0});
    CHECK_NEAR(point.x, 10.0, 1e-12);
    CHECK_NEAR(point.y, 2.0, 1e-12);
    CHECK_NEAR(point.z, 0.0, 1e-12);

    const Vec3 roundTrip = combined.inverse().transformPosition(point);
    CHECK_NEAR(roundTrip.x, 0.0, 1e-12);
    CHECK_NEAR(roundTrip.y, 0.0, 1e-12);
    CHECK_NEAR(roundTrip.z, 0.0, 1e-12);

    // Contract header basic values compile and behave.
    const SharedGroupKey keyA{1, 2};
    const SharedGroupKey keyB{1, 2};
    const SharedGroupKey keyC{2, 1};
    CHECK(keyA == keyB);
    CHECK(keyA != keyC);
    CHECK(kInvalidBone == -1);
    const BoneReference bone{"spine", kInvalidBone};
    CHECK(bone.index == kInvalidBone);

    return kawaii_test::summary("kawaii_core_tests");
}
