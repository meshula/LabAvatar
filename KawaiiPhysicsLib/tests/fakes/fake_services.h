#pragma once

#include <KawaiiPhysics/Integration/Curves.h>
#include <KawaiiPhysics/Integration/Diagnostics.h>
#include <KawaiiPhysics/Integration/Evaluation.h>

#include <functional>

namespace kawaii_test_fakes {

class TestRandomSource : public KawaiiPhysics::RandomSource {
public:
    double next01 = 0.5;
    KawaiiPhysics::Vec3 coneResult{};
    bool useConeResult = false;

    double uniform01() override { return next01; }
    double range(double low, double high) override { return low + (high - low) * next01; }
    KawaiiPhysics::Vec3 randomUnitVector() override { return KawaiiPhysics::Vec3::axisX(); }
    KawaiiPhysics::Vec3 randomCone(const KawaiiPhysics::Vec3& direction, double angleRadians) override {
        (void)angleRadians;
        return useConeResult ? coneResult.safeNormalized(direction) : direction;
    }
};

class FunctionCurve1D : public KawaiiPhysics::Curve1D {
public:
    std::function<float(float)> function;
    bool empty = false;

    explicit FunctionCurve1D(std::function<float(float)> inFunction, bool inEmpty = false)
        : function(std::move(inFunction)), empty(inEmpty) {}

    bool isEmpty() const override { return empty; }
    float evaluate(float x, float defaultValue = 0.0f) const override {
        return function ? function(x) : defaultValue;
    }
};

class FunctionCurve3D : public KawaiiPhysics::Curve3D {
public:
    std::function<KawaiiPhysics::Vec3(float)> function;
    float domain = 0.0f;

    FunctionCurve3D(std::function<KawaiiPhysics::Vec3(float)> inFunction, float inDomain = 0.0f)
        : function(std::move(inFunction)), domain(inDomain) {}

    KawaiiPhysics::Vec3 evaluate(float x, KawaiiPhysics::Vec3 defaultValue = KawaiiPhysics::Vec3::zero()) const override {
        return function ? function(x) : defaultValue;
    }
    float maxDomain() const override { return domain; }
};

class TestGravityProvider : public KawaiiPhysics::GravityProvider {
public:
    KawaiiPhysics::GravitySample sample;
    KawaiiPhysics::GravitySample sampleGravity() const override { return sample; }
};

} // namespace kawaii_test_fakes
