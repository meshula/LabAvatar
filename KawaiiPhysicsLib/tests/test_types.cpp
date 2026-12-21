#include "test_common.h"

#include <KawaiiPhysics/Library/KawaiiPhysicsRuntimeInfoTypes.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsTypes.h>

using namespace KawaiiPhysics;

int main() {
    // Defaults mirror upstream structures.
    const PhysicsSettings settings;
    CHECK_NEAR(settings.damping, 0.1, 1e-7);
    CHECK_NEAR(settings.stiffness, 0.05, 1e-7);
    CHECK_NEAR(settings.worldDampingLocation, 0.8, 1e-7);
    CHECK_NEAR(settings.worldDampingRotation, 0.8, 1e-7);
    CHECK_NEAR(settings.radius, 3.0, 1e-7);
    CHECK(settings.limitAngleMode == LimitAngleMode::Cone);
    CHECK_NEAR(settings.limitAngle, 0.0, 1e-7);
    CHECK_NEAR(settings.perAxisLimitAngle.x.min, -30.0, 1e-7);
    CHECK_NEAR(settings.perAxisLimitAngle.x.max, 30.0, 1e-7);

    const SettingsMultiplier multiplier;
    CHECK_NEAR(multiplier.damping, 1.0, 1e-7);
    CHECK_NEAR(multiplier.stiffness, 1.0, 1e-7);
    CHECK_NEAR(multiplier.worldDampingLocation, 1.0, 1e-7);
    CHECK_NEAR(multiplier.worldDampingRotation, 1.0, 1e-7);
    CHECK_NEAR(multiplier.radius, 1.0, 1e-7);
    CHECK_NEAR(multiplier.limitAngle, 1.0, 1e-7);

    const ModifyBone bone;
    CHECK(bone.index == -1);
    CHECK(bone.parentIndex == -1);
    CHECK(!bone.hasParent());
    CHECK_NEAR(bone.poseScale.x, 1.0, 1e-12);
    CHECK_NEAR(bone.poseScale.y, 1.0, 1e-12);
    CHECK_NEAR(bone.poseScale.z, 1.0, 1e-12);
    CHECK(!bone.dummy && !bone.interBoneDummy && !bone.bridgeDummy && !bone.skipSimulate);

    ModifyBone child;
    child.parentIndex = 4;
    CHECK(child.hasParent());

    TransientHandle handle;
    CHECK(!handle.isSet());
    handle.id = 42;
    CHECK(handle.isSet());

    RootBoneSetting root;
    root.rootBone.name = "root";
    root.overrideExcludeBones.push_back({"exclude", kInvalidBone});
    root.useOverrideExcludeBones = true;
    CHECK(root.useOverrideExcludeBones);
    CHECK(root.overrideExcludeBones.size() == 1);

    // Wind gust envelope resolution.
    const WindGustEnvelope trapezoid = resolveWindGustEnvelope(4.0f, 1.0f, 1.0f);
    CHECK_NEAR(trapezoid.riseTime, 1.0, 1e-7);
    CHECK_NEAR(trapezoid.holdTime, 2.0, 1e-7);
    CHECK_NEAR(trapezoid.decayTime, 1.0, 1e-7);

    const WindGustEnvelope compressed = resolveWindGustEnvelope(1.0f, 2.0f, 2.0f);
    CHECK_NEAR(compressed.riseTime, 0.5, 1e-7);
    CHECK_NEAR(compressed.decayTime, 0.5, 1e-7);
    CHECK_NEAR(compressed.holdTime, 0.0, 1e-7);

    const WindGustEnvelope zero = resolveWindGustEnvelope(0.0f, 1.0f, 1.0f);
    CHECK_NEAR(zero.riseTime, 0.0, 1e-7);
    CHECK_NEAR(zero.holdTime, 0.0, 1e-7);
    CHECK_NEAR(zero.decayTime, 0.0, 1e-7);

    const WindGustEnvelope negatives = resolveWindGustEnvelope(2.0f, -1.0f, -2.0f);
    CHECK_NEAR(negatives.riseTime, 0.0, 1e-7);
    CHECK_NEAR(negatives.decayTime, 0.0, 1e-7);
    CHECK_NEAR(negatives.holdTime, 2.0, 1e-7);

    // Envelope evaluation, including phase boundaries and near-zero decay.
    CHECK_NEAR(evaluateEnvelopeAlpha01(0.5f, 0.5f, 0.5f, -0.1f), 0.0, 1e-7);
    CHECK_NEAR(evaluateEnvelopeAlpha01(0.5f, 0.5f, 0.5f, 0.0f), 0.0, 1e-7);
    CHECK_NEAR(evaluateEnvelopeAlpha01(0.5f, 0.5f, 0.5f, 0.25f), 0.5, 1e-7);
    CHECK_NEAR(evaluateEnvelopeAlpha01(0.5f, 0.5f, 0.5f, 0.5f), 1.0, 1e-7);
    CHECK_NEAR(evaluateEnvelopeAlpha01(0.5f, 0.5f, 0.5f, 0.75f), 1.0, 1e-7);
    CHECK_NEAR(evaluateEnvelopeAlpha01(0.5f, 0.5f, 0.5f, 1.0f), 1.0, 1e-7);
    CHECK_NEAR(evaluateEnvelopeAlpha01(0.5f, 0.5f, 0.5f, 1.25f), 0.5, 1e-7);
    CHECK_NEAR(evaluateEnvelopeAlpha01(0.5f, 0.5f, 0.5f, 1.5f), 0.0, 1e-7);
    CHECK_NEAR(evaluateEnvelopeAlpha01(0.5f, 0.5f, 0.5f, 2.0f), 0.0, 1e-7);
    CHECK_NEAR(evaluateEnvelopeAlpha01(0.0f, 0.0f, 0.0f, 0.0f), 0.0, 1e-7);
    CHECK_NEAR(evaluateEnvelopeAlpha01(0.0f, 0.0f, 0.0f, 0.001f), 0.0, 1e-7);
    CHECK_NEAR(evaluateEnvelopeAlpha01(0.0f, 1.0f, 0.0f, 0.0f), 1.0, 1e-7);
    CHECK_NEAR(evaluateEnvelopeAlpha01(0.0f, 1.0f, 0.0f, 0.5f), 1.0, 1e-7);
    CHECK_NEAR(evaluateEnvelopeAlpha01(0.0f, 1.0f, 0.0f, 1.0f), 0.0, 1e-7);

    // Runtime info defaults are neutral values.
    RuntimeNodeInfo info;
    CHECK(!info.evaluated);
    CHECK(info.nodeIndex == -1);
    CHECK(info.simulationSpace == SimulationSpace::ComponentSpace);
    CHECK(info.limits.empty() && info.bones.empty() && info.constraints.empty());
    CHECK(info.convexFallbackShape == SimpleWorldConvexFallbackShape::ConvexHull);

    return kawaii_test::summary("kawaii_types_tests");
}
