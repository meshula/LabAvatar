#include "test_common.h"
#include "fakes/fake_services.h"

#include <KawaiiPhysics/Integration/ExternalForce.h>
#include <KawaiiPhysics/Library/AnimNode_KawaiiPhysics.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsExternalForce.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsExternalForce_Basic.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsExternalForce_Curve.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsExternalForce_Gravity.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsExternalForce_ProceduralWind.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsExternalForce_Wind.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsWindPresetDataAsset.h>

#include <cmath>
#include <limits>
#include <memory>

using namespace KawaiiPhysics;
using namespace kawaii_test_fakes;

namespace {

struct TestHarness {
    Services services;
    SimulationSettings settings;
    EvaluationContext frame;
    PhysicsNode node;

    TestHarness() {
        services.settings = &settings;
        frame.services = &services;
        frame.motion.componentToWorld = Transform::identity();
        node.externalForcePreApplySerial = 7;
        ModifyBone root;
        root.index = 0;
        root.boneRef.name = "root";
        root.boneRef.index = 0;
        root.lengthRateFromRoot = 0.0f;
        ModifyBone tip;
        tip.index = 1;
        tip.parentIndex = 0;
        tip.boneRef.name = "tip";
        tip.boneRef.index = 1;
        tip.lengthRateFromRoot = 1.0f;
        node.modifyBones.push_back(root);
        node.modifyBones.push_back(tip);
    }
};

} // namespace

int main() {
    // --- Base lifecycle, one-shot flag, filter behavior -----------------------
    {
        TestHarness h;
        h.node.stepDeltaTime = 0.5;
        ExternalForceBasic force;
        force.forceDir = {10.0, 0.0, 0.0};
        force.applyBoneFilter.push_back({"root", 0});
        ExternalForceContext context{h.node, h.frame};
        force.preApply(context);
        CHECK_NEAR(force.force.x, 10.0, 1e-9);
        CHECK_NEAR(force.forceInSimulationSpace.x, 10.0, 1e-9);
        CHECK(force.forcePreApplySerial == 7);

        force.apply(h.node.modifyBones[0], context, Transform::identity());
        force.apply(h.node.modifyBones[1], context, Transform::identity());
        CHECK_NEAR(h.node.modifyBones[0].location.x, 5.0, 1e-9);
        CHECK_NEAR(h.node.modifyBones[1].location.x, 0.0, 1e-9);

        force.isOneShot = true;
        force.postApply(context);
        CHECK(force.removalRequestedAfterPostApply());
        ExternalForceBasic notOneShot;
        notOneShot.postApply(context);
        CHECK(!notOneShot.removalRequestedAfterPostApply());
    }

    // --- Basic force: interval and randomized scale ----------------------------
    {
        TestHarness h;
        h.node.stepDeltaTime = 0.6;
        TestRandomSource random;
        random.next01 = 0.5;
        h.services.random = &random;
        ExternalForceBasic force;
        force.forceDir = {4.0, 0.0, 0.0};
        force.randomForceScaleRange = {2.0f, 2.0f};
        force.interval = 1.0f;
        ExternalForceContext context{h.node, h.frame};

        force.preApply(context);
        CHECK_NEAR(force.force.x, 0.0, 1e-9);
        force.apply(h.node.modifyBones[0], context, Transform::identity());
        CHECK_NEAR(h.node.modifyBones[0].location.x, 0.0, 1e-9);

        force.preApply(context);
        CHECK_NEAR(force.force.x, 8.0, 1e-9);
        force.apply(h.node.modifyBones[0], context, Transform::identity());
        CHECK_NEAR(h.node.modifyBones[0].location.x, 4.8, 1e-9);
    }

    // --- Basic force: curve rate and BoneSpace ---------------------------------
    {
        TestHarness h;
        h.node.stepDeltaTime = 0.5f;
        ExternalForceBasic force;
        force.forceDir = {2.0, 0.0, 0.0};
        force.forceSpace = ExternalForceSpace::BoneSpace;
        force.forceRateByBoneLengthRate = std::make_shared<FunctionCurve1D>([](float x) { return x * 0.5f; });
        ExternalForceContext context{h.node, h.frame};
        force.preApply(context);
        Transform boneTM = Transform::identity();
        boneTM.rotation = Quat::fromAxisAngle(Vec3::axisZ(), kPi * 0.5); // X -> Y
        force.apply(h.node.modifyBones[1], context, boneTM); // lengthRate=1 -> rate 0.5
        // 2 * 0.5(rate) * 0.5(dt) along rotated X => along Y
        CHECK_NEAR(h.node.modifyBones[1].location.x, 0.0, 1e-9);
        CHECK_NEAR(h.node.modifyBones[1].location.y, 0.5, 1e-9);
    }

    // --- Curve force: evaluation modes and looping domain ----------------------
    {
        TestHarness h;
        h.node.stepDeltaTime = 1.0f;
        ExternalForceCurve force;
        force.forceCurve = std::make_shared<FunctionCurve3D>(
            [](float x) { return Vec3{x, 2.0 * x, -x}; }, 2.0f);
        force.initMaxCurveTime();
        ExternalForceContext context{h.node, h.frame};

        force.curveEvaluateType = ExternalForceCurve::EvaluateType::Single;
        force.timeScale = 1.5f; // time = 1.5, within domain 2
        force.preApply(context);
        CHECK_NEAR(force.force.x, 1.5, 1e-5);
        CHECK_NEAR(force.force.y, 3.0, 1e-5);
        CHECK_NEAR(force.force.z, -1.5, 1e-5);
        force.apply(h.node.modifyBones[0], context, Transform::identity());
        CHECK_NEAR(h.node.modifyBones[0].location.x, 1.5, 1e-5);

        ExternalForceCurve average;
        average.forceCurve = force.forceCurve;
        average.curveEvaluateType = ExternalForceCurve::EvaluateType::Average;
        average.substepCount = 2;
        average.timeScale = 0.001f; // negligible time advance from fresh state
        average.preApply(context);
        // times ~0.0005, ~0.001 => average ~0.00075, ~0.0015, ~-0.00075
        CHECK_NEAR(average.force.x, 0.00075, 1e-5);
        CHECK_NEAR(average.force.y, 0.0015, 1e-5);
        CHECK_NEAR(average.force.z, -0.00075, 1e-5);

        ExternalForceCurve looping;
        looping.forceCurve = force.forceCurve;
        looping.timeScale = 3.0f; // time 3.0 wraps to 1.0 within max domain 2
        looping.preApply(context);
        CHECK_NEAR(looping.force.x, 1.0, 1e-5);
        CHECK_NEAR(looping.force.y, 2.0, 1e-5);
        CHECK_NEAR(looping.force.z, -1.0, 1e-5);

        ExternalForceCurve maxMode;
        maxMode.forceCurve = std::make_shared<FunctionCurve3D>([](float x) {
            return Vec3{x, x * 0.5f, -x};
        });
        maxMode.curveEvaluateType = ExternalForceCurve::EvaluateType::Max;
        maxMode.substepCount = 2;
        maxMode.timeScale = 1.0f;
        maxMode.preApply(context);
        // values at .5 and 1.0 => max (.1? strictly: max componentwise: 1, 1, 0) since -x max at -0.5
        CHECK_NEAR(maxMode.force.x, 1.0, 1e-5);
        CHECK_NEAR(maxMode.force.y, 0.5, 1e-5);
        CHECK_NEAR(maxMode.force.z, -0.5, 1e-5);

        ExternalForceCurve minMode;
        minMode.forceCurve = maxMode.forceCurve;
        minMode.curveEvaluateType = ExternalForceCurve::EvaluateType::Min;
        minMode.substepCount = 2;
        minMode.timeScale = 1.0f;
        minMode.preApply(context);
        CHECK_NEAR(minMode.force.x, 0.5, 1e-5);
        CHECK_NEAR(minMode.force.y, 0.25, 1e-5);
        CHECK_NEAR(minMode.force.z, -1.0, 1e-5);
    }

    // --- Gravity force ---------------------------------------------------------
    {
        TestHarness h;
        h.node.stepDeltaTime = 0.5;
        ExternalForceContext context{h.node, h.frame};
        ExternalForceGravity gravity;
        CHECK(gravity.forceSpace == ExternalForceSpace::WorldSpace);
        gravity.preApply(context);
        CHECK_NEAR(gravity.force.x, 0.0, 1e-9);
        CHECK_NEAR(gravity.force.y, 0.0, 1e-9);
        CHECK_NEAR(gravity.force.z, -1.0, 1e-9);
        Vec3 velocity{};
        gravity.applyToVelocity(h.node.modifyBones[0], context, velocity);
        CHECK_NEAR(velocity.z, -0.5, 1e-9);

        gravity.useOverrideGravityDirection = true;
        gravity.overrideGravityDirection = {1.0, 1.0, 0.0};
        gravity.preApply(context);
        CHECK_NEAR(gravity.force.x, 0.70710678, 1e-6);
        CHECK_NEAR(gravity.force.y, 0.70710678, 1e-6);

        gravity.useOverrideGravityDirection = false;
        gravity.useCharacterGravityScale = true;
        h.settings.worldGravity = {0.0, 0.0, -980.0};
        gravity.preApply(context);
        CHECK_NEAR(gravity.force.z, -980.0, 1e-4);

        TestGravityProvider provider;
        provider.sample = {{1.0, 0.0, 0.0}, 500.0};
        h.services.gravityProvider = &provider;
        gravity.useCharacterGravityDirection = true;
        gravity.preApply(context);
        CHECK_NEAR(gravity.force.x, 500.0, 1e-4);
        CHECK_NEAR(gravity.force.z, 0.0, 1e-9);
    }

    // --- Wind force from cached samples ---------------------------------------
    {
        TestHarness h;
        h.node.stepDeltaTime = 0.5;
        h.node.windSampleMode = WindSampleMode::NodeCenter;
        h.node.hasWindCenterSample = true;
        h.node.windCenterDirection = {0.0, 1.0, 0.0};
        h.node.windCenterSpeed = 4.0f;
        ExternalForceWind wind;
        wind.forceRateByBoneLengthRate = std::make_shared<FunctionCurve1D>([](float x) {
            return x;
        });
        ExternalForceContext context{h.node, h.frame};
        wind.preApply(context);
        wind.apply(h.node.modifyBones[0], context, Transform::identity());
        wind.apply(h.node.modifyBones[1], context, Transform::identity());
        CHECK_NEAR(h.node.modifyBones[0].location.y, 0.0, 1e-9); // rate at lengthRate 0
        CHECK_NEAR(h.node.modifyBones[1].location.y, 2.0, 1e-9); // 4 * dt .5 * rate 1

        // Missing samples are skipped.
        TestHarness h2;
        h2.node.stepDeltaTime = 0.5;
        ExternalForceWind wind2;
        ExternalForceContext context2{h2.node, h2.frame};
        wind2.preApply(context2);
        wind2.apply(h2.node.modifyBones[0], context2, Transform::identity());
        CHECK_NEAR(h2.node.modifyBones[0].location.y, 0.0, 1e-9);
    }

    // --- Procedural wind core math, dynamic params, gusts and presets ---------
    {
        TestHarness h;
        h.node.stepDeltaTime = 0.2;
        ExternalForceContext context{h.node, h.frame};
        ExternalForceProceduralWind wind;

        // No wind consumes no movement.
        wind.preApply(context);
        wind.apply(h.node.modifyBones[0], context, Transform::identity());
        CHECK_NEAR(h.node.modifyBones[0].location.x, 0.0, 1e-9);

        // Constant force.
        wind.constantForce = 5.0f;
        wind.preApply(context);
        wind.apply(h.node.modifyBones[0], context, Transform::identity());
        CHECK_NEAR(wind.force.x, 5.0, 1e-5);
        CHECK_NEAR(h.node.modifyBones[0].location.x, 1.0, 1e-5);

        // Sway and ripple formulas.
        wind.constantForce = 0.0f;
        wind.swayForce = 2.0f;
        wind.swayPeriod = 4.0f;
        wind.swayPhaseOffset = 0.0f;
        wind.rippleForce = 3.0f;
        wind.ripplePeriod = 2.0f;
        wind.rippleTipPhaseDelay = 180.0f;
        wind.ripplePhaseOffset = 0.0f;
        const ProceduralWindSample sample = wind.computeWindSample(1.0f, 0.5f);
        CHECK_NEAR(sample.sway, 2.0, 1e-5);
        CHECK_NEAR(sample.ripple, 3.0, 1e-5);
        CHECK_NEAR(sample.total, 5.0, 1e-5);

        // Deterministic noise helpers.
        CHECK(wind.computeStableHash(1, 2, 3) == ExternalForceProceduralWind::computeStableHash(1, 2, 3));
        CHECK_NEAR(ExternalForceProceduralWind::sampleSmoothNoise(1.25f, 7, 0),
                   ExternalForceProceduralWind::sampleSmoothNoise(1.25f, 7, 0), 1e-7);
        const float noiseA = ExternalForceProceduralWind::sampleNoiseAt(3, 7, 0);
        const float noiseB = ExternalForceProceduralWind::sampleNoiseAt(3, 8, 0);
        CHECK(noiseA >= -1.0f && noiseA <= 1.0f);
        CHECK(noiseB >= -1.0f && noiseB <= 1.0f);
        CHECK(noiseA != noiseB);

        // Runtime dynamic params request applies on next preApply and is visible in snapshot.
        ProceduralWindDynamicParams dynamic;
        dynamic.overrideConstantForce = true;
        dynamic.constantForce = 7.0f;
        wind.requestDynamicParams(dynamic);
        CHECK_NEAR(wind.buildDynamicParamsSnapshot().constantForce, 7.0, 1e-6);
        CHECK_NEAR(wind.constantForce, 0.0, 1e-6);
        wind.preApply(context);
        CHECK_NEAR(wind.constantForce, 7.0, 1e-6);
        CHECK_NEAR(wind.buildDynamicParamsSnapshot().constantForce, 7.0, 1e-6);

        // Gust request with trapezoid envelope.
        ExternalForceProceduralWind gustWind;
        TestHarness gh;
        gh.node.stepDeltaTime = 0.5;
        ExternalForceContext gustContext{gh.node, gh.frame};
        gustWind.requestGust(10.0f, 0.5f, 0.5f, 0.0f);
        gustWind.preApply(gustContext);
        const ProceduralWindSample gustSample = gustWind.computeWindSample(0.5f, 0.0f);
        CHECK_NEAR(gustSample.gust, 10.0, 1e-5);
        gustWind.apply(gh.node.modifyBones[0], gustContext, Transform::identity());
        CHECK_NEAR(gh.node.modifyBones[0].location.x, 5.0, 1e-5);
        gustWind.preApply(gustContext);
        CHECK_NEAR(gustWind.computeWindSample(1.0f, 0.0f).gust, 0.0, 1e-5);

        // Stop clears active gusts.
        gustWind.requestGust(10.0f, 0.0f, 5.0f, 0.0f);
        gustWind.requestGustStop(0.0f);
        gustWind.preApply(gustContext);
        CHECK_NEAR(gustWind.computeWindSample(0.0f, 0.0f).gust, 0.0, 1e-5);

        // Invalid gust requests are rejected.
        gustWind.requestGust(std::numeric_limits<float>::quiet_NaN(), 0.1f, 0.1f, 0.0f);
        gustWind.preApply(gustContext);

        // Clone is independent.
        ExternalForceProceduralWind original;
        original.constantForce = 3.0f;
        original.seed = 9;
        const auto copy = original.clone();
        auto* copyWind = dynamic_cast<ExternalForceProceduralWind*>(copy.get());
        CHECK(copyWind != nullptr);
        if (copyWind) {
            CHECK_NEAR(copyWind->constantForce, 3.0, 1e-6);
            CHECK(copyWind->seed == 9);
            copyWind->constantForce = 99.0f;
            CHECK_NEAR(original.constantForce, 3.0, 1e-6);
        }

        // Wind presets: defaults, conversion, resolution rules.
        const auto defaults = WindPresetLibrary::getDefaultPresets();
        CHECK(defaults.size() == 3);
        CHECK(defaults[0].presetKey == "KawaiiPhysics.WindPreset.Breeze");
        CHECK(defaults[1].presetKey == "KawaiiPhysics.WindPreset.Strong");
        CHECK(defaults[2].presetKey == "KawaiiPhysics.WindPreset.Storm");
        const ProceduralWindDynamicParams breezeParams = defaults[0].toDynamicParams();
        CHECK(breezeParams.overrideConstantForce);
        CHECK_NEAR(breezeParams.constantForce, 2.0, 1e-6);
        CHECK(breezeParams.overrideRandomForce);
        CHECK_NEAR(breezeParams.randomForce, 0.5, 1e-6);

        ProceduralWindDynamicParams resolved;
        CHECK(WindPresetLibrary::resolvePresetParamsByKey(nullptr, "KawaiiPhysics.WindPreset.Storm", resolved));
        CHECK_NEAR(resolved.constantForce, 15.0, 1e-6);
        CHECK_NEAR(resolved.swayPeriod, 0.9, 1e-6);
        CHECK(!WindPresetLibrary::resolvePresetParamsByKey(nullptr, "", resolved));
        CHECK(!WindPresetLibrary::resolvePresetParamsByKey(nullptr, "Unknown", resolved));

        WindPresetLibrary custom;
        ProceduralWindPreset customPreset;
        customPreset.presetKey = "Custom.One";
        customPreset.constantForce = 42.0f;
        custom.presets.push_back(customPreset);
        CHECK(WindPresetLibrary::resolvePresetParamsByKey(&custom, "Custom.One", resolved));
        CHECK_NEAR(resolved.constantForce, 42.0, 1e-6);
        CHECK(!WindPresetLibrary::resolvePresetParamsByKey(&custom, "KawaiiPhysics.WindPreset.Breeze", resolved));

        // Force container attach/detach by owner tag.
        PhysicsNode containerNode;
        auto attached = std::make_unique<ExternalForceBasic>();
        attached->ownerTag = 123;
        CHECK(containerNode.addExternalForce(std::move(attached)));
        CHECK(!containerNode.addExternalForce(nullptr));
        CHECK(containerNode.externalForces.size() == 1);
        CHECK(containerNode.removeExternalForcesByOwner(123));
        CHECK(containerNode.externalForces.empty());
    }

    return kawaii_test::summary("kawaii_external_forces_tests");
}
