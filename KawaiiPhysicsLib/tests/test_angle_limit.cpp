#include "test_common.h"

#include <KawaiiPhysics/Library/KawaiiPhysicsAngleLimit.h>

using namespace KawaiiPhysics;
using namespace KawaiiPhysics::AngleLimit;

int main() {
    // Axis mapping for each forward axis.
    CHECK(getTwistAxis(BoneForwardAxis::XPositive) == Axis::X);
    CHECK(getTwistAxis(BoneForwardAxis::YNegative) == Axis::Y);
    CHECK(getTwistAxis(BoneForwardAxis::ZPositive) == Axis::Z);
    CHECK(getTwistAxis(BoneForwardAxis::ZNegative) == Axis::Z);

    Axis axisA = Axis::X;
    Axis axisB = Axis::X;
    getSwingAxes(BoneForwardAxis::XPositive, axisA, axisB);
    CHECK(axisA == Axis::Y && axisB == Axis::Z);
    getSwingAxes(BoneForwardAxis::YPositive, axisA, axisB);
    CHECK(axisA == Axis::X && axisB == Axis::Z);
    getSwingAxes(BoneForwardAxis::ZPositive, axisA, axisB);
    CHECK(axisA == Axis::X && axisB == Axis::Y);

    // MakeSwingLimit selects the two active axes.
    PerAxisLimitAngle perAxis;
    perAxis.x = {-10.0f, 11.0f};
    perAxis.y = {-20.0f, 21.0f};
    perAxis.z = {-30.0f, 31.0f};
    const SwingLimit limitX = makeSwingLimit(perAxis, BoneForwardAxis::XPositive);
    CHECK_NEAR(limitX.minA, -20.0, 1e-7);
    CHECK_NEAR(limitX.maxA, 21.0, 1e-7);
    CHECK_NEAR(limitX.minB, -30.0, 1e-7);
    CHECK_NEAR(limitX.maxB, 31.0, 1e-7);
    const SwingLimit limitY = makeSwingLimit(perAxis, BoneForwardAxis::YPositive);
    CHECK_NEAR(limitY.minA, -10.0, 1e-7);
    CHECK_NEAR(limitY.maxB, 31.0, 1e-7);
    const SwingLimit limitZ = makeSwingLimit(perAxis, BoneForwardAxis::ZPositive);
    CHECK_NEAR(limitZ.maxA, 11.0, 1e-7);
    CHECK_NEAR(limitZ.minB, -20.0, 1e-7);

    // Scaling clamps and locks at zero.
    const PerAxisLimitAngle scaled = scalePerAxisLimitAngle(perAxis, 0.5f);
    CHECK_NEAR(scaled.x.min, -5.0, 1e-7);
    CHECK_NEAR(scaled.x.max, 5.5, 1e-7);
    CHECK_NEAR(scaled.y.min, -10.0, 1e-7);
    CHECK_NEAR(scaled.z.max, 15.5, 1e-7);
    const PerAxisLimitAngle locked = scalePerAxisLimitAngle(perAxis, 0.0f);
    CHECK_NEAR(locked.x.min, 0.0, 1e-7);
    CHECK_NEAR(locked.x.max, 0.0, 1e-7);
    CHECK_NEAR(locked.y.min, 0.0, 1e-7);
    CHECK_NEAR(locked.y.max, 0.0, 1e-7);
    const PerAxisLimitAngle negativeScale = scalePerAxisLimitAngle(perAxis, -3.0f);
    CHECK_NEAR(negativeScale.z.max, 0.0, 1e-7);

    // Swing frame alignment.
    const Quat yaw = Quat::fromAxisAngle(Vec3::axisZ(), kPi * 0.5);
    const SwingFrame frame = makeSwingFrame(yaw, BoneForwardAxis::XPositive, Vec3::axisY());
    // Parent X axis points to Y; Y axis points to -X; Z axis remains Z.
    CHECK_NEAR(frame.axisA.x, -1.0, 1e-9);
    CHECK_NEAR(frame.axisA.y, 0.0, 1e-9);
    CHECK_NEAR(frame.axisB.z, 1.0, 1e-9);

    CHECK(isForwardAxisAligned(Quat::identity(), BoneForwardAxis::XPositive, Vec3::axisX()));
    CHECK(!isForwardAxisAligned(Quat::identity(), BoneForwardAxis::XPositive, Vec3::axisY()));
    const Quat thirty = Quat::fromAxisAngle(Vec3::axisZ(), degreesToRadians(30.0));
    CHECK(isForwardAxisAligned(thirty, BoneForwardAxis::XPositive, Vec3::axisX()));
    CHECK(isForwardAxisAligned(Quat::identity(), BoneForwardAxis::XPositive, -Vec3::axisX()));

    // Decompose/compose swing for a simple rotation around Z (angle = B).
    const SwingFrame identityFrame; // axisA = Y, axisB = Z
    const Vec3 poseDirection = Vec3::axisX();
    const double angleDegrees = 20.0;
    const Vec3 boneDirection = Quat::fromAxisAngle(Vec3::axisZ(), degreesToRadians(angleDegrees))
                                   .rotateVector(poseDirection);
    SwingLimit symmetric;
    symmetric.minA = -30.0f;
    symmetric.maxA = 30.0f;
    symmetric.minB = -45.0f;
    symmetric.maxB = 45.0f;
    const Vec2 swing = decomposeSwing(identityFrame, poseDirection, boneDirection, symmetric);
    CHECK_NEAR(swing.x, 0.0, 1e-9);
    CHECK_NEAR(swing.y, angleDegrees, 1e-9);
    const Vec3 recomposed = composeSwing(identityFrame, poseDirection, swing);
    CHECK_NEAR(recomposed.x, boneDirection.x, 1e-9);
    CHECK_NEAR(recomposed.y, boneDirection.y, 1e-9);
    CHECK_NEAR(recomposed.z, boneDirection.z, 1e-9);
    const Vec3 unchanged = composeSwing(identityFrame, poseDirection, Vec2{0.0, 0.0});
    CHECK_NEAR(unchanged.x, poseDirection.x, 1e-12);
    CHECK_NEAR(unchanged.y, poseDirection.y, 1e-12);

    // Opposite pose chooses the widest allowed direction.
    SwingLimit asymmetric;
    asymmetric.minA = -10.0f;
    asymmetric.maxA = 30.0f;
    asymmetric.minB = -5.0f;
    asymmetric.maxB = 20.0f;
    const Vec2 oppositeSwing = decomposeSwing(identityFrame, poseDirection, -poseDirection, asymmetric);
    CHECK_NEAR(oppositeSwing.x, 180.0, 1e-6);
    CHECK_NEAR(oppositeSwing.y, 0.0, 1e-6);

    // Clamp swing inside/on ellipse/axes.
    const Vec2 insideSwing = clampSwing(Vec2{10.0, 10.0}, symmetric);
    CHECK_NEAR(insideSwing.x, 10.0, 1e-9);
    CHECK_NEAR(insideSwing.y, 10.0, 1e-9);
    const Vec2 clampA = clampSwing(Vec2{45.0, 0.0}, symmetric);
    CHECK_NEAR(clampA.x, 30.0, 1e-6);
    CHECK_NEAR(clampA.y, 0.0, 1e-9);
    const Vec2 clampB = clampSwing(Vec2{0.0, -60.0}, symmetric);
    CHECK_NEAR(clampB.x, 0.0, 1e-9);
    CHECK_NEAR(clampB.y, -45.0, 1e-6);
    const Vec2 clampCorner = clampSwing(Vec2{50.0, 60.0}, symmetric);
    CHECK(clampCorner.x <= 30.0 + 1e-6);
    CHECK(clampCorner.y <= 45.0 + 1e-6);
    const double ellipseValue = (clampCorner.x / 30.0) * (clampCorner.x / 30.0) +
                                (clampCorner.y / 45.0) * (clampCorner.y / 45.0);
    CHECK_NEAR(ellipseValue, 1.0, 1e-6);
    const Vec2 clampNegCorner = clampSwing(Vec2{-50.0, -60.0}, symmetric);
    CHECK(clampNegCorner.x < 0.0 && clampNegCorner.y < 0.0);
    CHECK(clampNegCorner.x >= -30.0 - 1e-6);
    CHECK(clampNegCorner.y >= -45.0 - 1e-6);

    // Locked-axis / hinge clamp.
    SwingLimit lockedA;
    lockedA.minA = 0.0f;
    lockedA.maxA = 0.0f;
    lockedA.minB = -45.0f;
    lockedA.maxB = 45.0f;
    const Vec2 hingeSwing = clampSwing(Vec2{10.0, 20.0}, lockedA);
    CHECK_NEAR(hingeSwing.x, 0.0, 1e-9);
    CHECK_NEAR(hingeSwing.y, 20.0, 1e-9);
    const Vec2 hingeClamp = clampSwing(Vec2{10.0, -60.0}, lockedA);
    CHECK_NEAR(hingeClamp.x, 0.0, 1e-9);
    CHECK_NEAR(hingeClamp.y, -45.0, 1e-6);

    Vec3 hingeDirection = Quat::fromAxisAngle(Vec3::axisZ(), degreesToRadians(60.0)).rotateVector(Vec3::axisX());
    CHECK(clampDirection(identityFrame, poseDirection, lockedA, hingeDirection));
    CHECK_NEAR(hingeDirection.x, std::cos(degreesToRadians(45.0)), 1e-6);
    CHECK_NEAR(hingeDirection.y, std::sin(degreesToRadians(45.0)), 1e-6);
    CHECK_NEAR(hingeDirection.z, 0.0, 1e-9);

    Vec3 insideDirection = Quat::fromAxisAngle(Vec3::axisZ(), degreesToRadians(20.0)).rotateVector(Vec3::axisX());
    const Vec3 insideCopy = insideDirection;
    CHECK(!clampDirection(identityFrame, poseDirection, lockedA, insideDirection));
    CHECK_NEAR(insideDirection.x, insideCopy.x, 1e-12);
    CHECK_NEAR(insideDirection.y, insideCopy.y, 1e-12);

    // General 2-axis clamp direction.
    SwingLimit boxLimit;
    boxLimit.minA = -30.0f;
    boxLimit.maxA = 30.0f;
    boxLimit.minB = -30.0f;
    boxLimit.maxB = 30.0f;
    Vec3 overDirection = Quat::fromAxisAngle(Vec3::axisZ(), degreesToRadians(40.0)).rotateVector(Vec3::axisX());
    CHECK(clampDirection(identityFrame, poseDirection, boxLimit, overDirection));
    const Vec2 clampedAngles = decomposeSwing(identityFrame, poseDirection, overDirection, boxLimit);
    CHECK_NEAR(clampedAngles.x, 0.0, 1e-6);
    CHECK_NEAR(clampedAngles.y, 30.0, 1e-6);

    // Unlimited detection and boundary evaluation.
    SwingLimit unlimited;
    unlimited.minA = -180.0f;
    unlimited.maxA = 180.0f;
    unlimited.minB = -180.0f;
    unlimited.maxB = 180.0f;
    CHECK(isUnlimited(unlimited));
    CHECK(!isUnlimited(symmetric));
    SwingLimit halfUnlimited = unlimited;
    halfUnlimited.minB = -170.0f;
    CHECK(!isUnlimited(halfUnlimited));

    const Vec2 boundary0 = evaluateLimitBoundary(symmetric, 0.0f);
    CHECK_NEAR(boundary0.x, 30.0, 1e-9);
    CHECK_NEAR(boundary0.y, 0.0, 1e-9);
    const Vec2 boundaryQuarter = evaluateLimitBoundary(symmetric, 0.25f);
    CHECK_NEAR(boundaryQuarter.x, 0.0, 1e-9);
    CHECK_NEAR(boundaryQuarter.y, 45.0, 1e-9);
    const Vec2 boundaryHalf = evaluateLimitBoundary(symmetric, 0.5f);
    CHECK_NEAR(boundaryHalf.x, -30.0, 1e-9);
    CHECK_NEAR(boundaryHalf.y, 0.0, 1e-9);
    const Vec2 boundaryThreeQuarter = evaluateLimitBoundary(symmetric, 0.75f);
    CHECK_NEAR(boundaryThreeQuarter.x, 0.0, 1e-9);
    CHECK_NEAR(boundaryThreeQuarter.y, -45.0, 1e-9);

    return kawaii_test::summary("kawaii_angle_limit_tests");
}
