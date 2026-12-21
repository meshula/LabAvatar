#include "RigFixture.h"
#include "TestHarness.h"

#include <LabAvatar/AccessoryPhysics.h>
#include <LabAvatar/Diagnostics.h>
#include <LabAvatar/ReconciledPose.h>

#include <cmath>
#include <string>
#include <vector>

using namespace LabAvatar;
using namespace rig_test;

namespace {

struct PhysicsFixture {
  RigSource source;
  RigModel model;
  ReconciledPose pose;
  AccessoryPhysics physics;
  Momentum::ModelParameters params;
  std::string error;
};

bool setupFixture(PhysicsFixture& fixture) {
  fixture.source = makeSyntheticSource();
  if (!fixture.model.build(fixture.source, fixture.error)) return false;
  if (!fixture.pose.init(fixture.model)) return false;
  fixture.params = fixture.model.initialParameters();
  fixture.pose.applyMomentumState(fixture.model,
                                  evaluateMomentumState(fixture.model, fixture.params));
  if (!fixture.physics.initialize(fixture.model, fixture.pose, fixture.error)) return false;
  return true;
}

}  // namespace

RIG_TEST_CASE(RootDrivenAccessoryPhysicsPreservesAnatomicalAndFaceInvariants) {
  PhysicsFixture fixture;
  RIG_REQUIRE(setupFixture(fixture));

  const DiagnosticsSnapshot initial =
      Diagnostics::compute(fixture.model, fixture.pose);
  RIG_CHECK(initial.allInvariantsPass());
  RIG_CHECK(initial.counts.accessoryRoots == 3);
  RIG_CHECK(initial.rootFollowTranslationError < 1e-9);
  RIG_CHECK(initial.faceEyeRigidityError < 1e-9);

  // Move an anatomical control parameter (Head_rx if present; fallback Hips) and reapply.
  Momentum::ModelParameters moved = fixture.params;
  const auto& names = fixture.model.character().parameterTransform.names;
  bool changed = false;
  for (size_t i = 0; i < names.size(); ++i) {
    if (names[i] == "head_rx" || names[i] == "spine_rx" || names[i] == "hips_rx") {
      moved[i] = 0.35;
      changed = true;
      break;
    }
  }
  RIG_REQUIRE(changed);
  fixture.pose.applyMomentumState(fixture.model,
                                  evaluateMomentumState(fixture.model, moved));
  const DiagnosticsSnapshot movedDiagnostics =
      Diagnostics::compute(fixture.model, fixture.pose);
  RIG_CHECK(movedDiagnostics.allInvariantsPass());
  RIG_CHECK(movedDiagnostics.rootFollowTranslationError < 1e-9);
  RIG_CHECK(movedDiagnostics.faceEyeRigidityError < 1e-9);

  // Step accessory physics; descendants should move, roots/anatomical/face must not.
  bool ok = true;
  for (int frame = 0; frame < 20; ++frame) {
    ok = fixture.physics.step(fixture.model, fixture.pose, frame / 60.0, 1.0 / 60.0, nullptr) &&
         ok;
  }
  RIG_CHECK(ok);
  const DiagnosticsSnapshot stepped = Diagnostics::compute(fixture.model, fixture.pose);
  RIG_CHECK(stepped.allInvariantsPass());
  RIG_CHECK(stepped.anatomicalAuthorityError < 1e-9);
  RIG_CHECK(stepped.rootFollowTranslationError < 1e-6);
  RIG_CHECK(stepped.faceEyeRigidityError < 1e-6);
  RIG_CHECK(stepped.accessoryMotionMax > 1e-5);
  RIG_CHECK(stepped.rejectedOutputs == 0);
  for (const Momentum::Transform& t : fixture.pose.liveComponent()) RIG_CHECK(t.allFinite());
}

RIG_TEST_CASE(AccessoryPhysicsIsDeterministicAndGroupsAreConfigurable) {
  PhysicsFixture a;
  PhysicsFixture b;
  RIG_REQUIRE(setupFixture(a));
  RIG_REQUIRE(setupFixture(b));
  const auto summariesA = a.physics.groupSummaries();
  RIG_CHECK(summariesA.size() >= 2);
  int totalSimulated = 0;
  for (const auto& summary : summariesA) totalSimulated += summary.simulatedBones;
  RIG_CHECK(totalSimulated == 5);

  for (int frame = 0; frame < 12; ++frame) {
    RIG_REQUIRE(a.physics.step(a.model, a.pose, frame / 60.0, 1.0 / 60.0, nullptr));
    RIG_REQUIRE(b.physics.step(b.model, b.pose, frame / 60.0, 1.0 / 60.0, nullptr));
  }
  for (size_t i = 0; i < a.pose.liveComponent().size(); ++i) {
    const auto& ta = a.pose.liveComponent()[i];
    const auto& tb = b.pose.liveComponent()[i];
    RIG_CHECK_NEAR((ta.translation - tb.translation).norm(), 0.0, 1e-12);
    const double dot = std::abs(ta.rotation.dot(tb.rotation));
    RIG_CHECK_NEAR(dot, 1.0, 1e-12);
  }
  // No-physics (base only) path equals rest/base with roots driven; face remains rigid.
  a.pose.setLiveFromBase();
  const DiagnosticsSnapshot baseOnly = Diagnostics::compute(a.model, a.pose);
  RIG_CHECK(baseOnly.allInvariantsPass());
  RIG_CHECK(baseOnly.accessoryMotionMax == 0.0);
}

RIG_TEST_CASE(RuntimeStiffnessAndWindTuningAreDeterministic) {
  PhysicsFixture a;
  PhysicsFixture b;
  RIG_REQUIRE(setupFixture(a));
  RIG_REQUIRE(setupFixture(b));
  for (PhysicsFixture* fixture : {&a, &b}) {
    fixture->physics.setGroupStiffness(AccessoryGroup::Hair, 0.12);
    fixture->physics.setGroupStiffness(AccessoryGroup::Skirt, 0.30);
    fixture->physics.setGroupDamping(AccessoryGroup::Hair, 0.28);
    fixture->physics.setGroupRadius(AccessoryGroup::Hair, 0.02);
    fixture->physics.setWindStrength(0.5);
  }
  RIG_CHECK_NEAR(a.physics.windStrength(), 0.5, 1e-12);
  bool sawHair = false;
  bool sawSkirt = false;
  for (const auto& summary : a.physics.groupSummaries()) {
    if (summary.group == AccessoryGroup::Hair) {
      sawHair = true;
      RIG_CHECK_NEAR(summary.stiffness, 0.12, 1e-6);
      RIG_CHECK_NEAR(summary.damping, 0.28, 1e-6);
      RIG_CHECK_NEAR(summary.radius, 0.02, 1e-6);
    }
    if (summary.group == AccessoryGroup::Skirt) {
      sawSkirt = true;
      RIG_CHECK_NEAR(summary.stiffness, 0.30, 1e-6);
    }
  }
  RIG_CHECK(sawHair);
  RIG_CHECK(sawSkirt);

  for (int frame = 0; frame < 24; ++frame) {
    RIG_REQUIRE(a.physics.step(a.model, a.pose, frame / 60.0, 1.0 / 60.0, nullptr));
    RIG_REQUIRE(b.physics.step(b.model, b.pose, frame / 60.0, 1.0 / 60.0, nullptr));
  }
  const DiagnosticsSnapshot diagnostics = Diagnostics::compute(a.model, a.pose);
  RIG_CHECK(diagnostics.allInvariantsPass());
  RIG_CHECK(diagnostics.accessoryMotionMax > 1e-5);
  RIG_CHECK(diagnostics.anatomicalAuthorityError < 1e-9);
  RIG_CHECK(diagnostics.faceEyeRigidityError < 1e-6);
  for (size_t i = 0; i < a.pose.liveComponent().size(); ++i) {
    const auto& ta = a.pose.liveComponent()[i];
    const auto& tb = b.pose.liveComponent()[i];
    RIG_CHECK_NEAR((ta.translation - tb.translation).norm(), 0.0, 1e-12);
    RIG_CHECK_NEAR(std::abs(ta.rotation.dot(tb.rotation)), 1.0, 1e-12);
  }

  // Wind off resets to zero strength; reset() restores deterministic wind time.
  a.physics.setWindStrength(0.0);
  RIG_CHECK_NEAR(a.physics.windStrength(), 0.0, 1e-12);
  a.physics.reset();
  const DiagnosticsSnapshot resetSnapshot = Diagnostics::compute(a.model, a.pose);
  RIG_CHECK(resetSnapshot.allInvariantsPass());
}

RIG_TEST_CASE(ComponentMotionDrivesSecondaryPhysicsAcrossWorldMovement) {
  PhysicsFixture a;
  PhysicsFixture b;
  RIG_REQUIRE(setupFixture(a));
  RIG_REQUIRE(setupFixture(b));
  for (PhysicsFixture* fixture : {&a, &b}) {
    fixture->physics.setWindStrength(0.4);
  }
  // Move the avatar along a curved world path (component space stays fixed).
  // Kawaii should convert world wind/gravity into component space and
  // deterministically follow the component motion without touching anatomical bones.
  for (int frame = 0; frame < 36; ++frame) {
    const double t = static_cast<double>(frame) / 60.0;
    const float x = static_cast<float>(0.5 * t);
    const float z = static_cast<float>(0.25 * std::sin(4.0 * t));
    const float yaw = static_cast<float>(0.4 * std::sin(2.0 * t));
    KawaiiPhysics::ComponentMotion motion;
    motion.componentToWorld.translation = {x, 0.0, z};
    motion.componentToWorld.rotation =
        KawaiiPhysics::Quat{0.0, std::sin(yaw * 0.5), 0.0, std::cos(yaw * 0.5)}.normalized();
    motion.componentToWorld.scale = {1.0, 1.0, 1.0};
    RIG_REQUIRE(a.physics.step(a.model, a.pose, t, 1.0 / 60.0, nullptr, &motion));
    RIG_REQUIRE(b.physics.step(b.model, b.pose, t, 1.0 / 60.0, nullptr, &motion));
  }
  const DiagnosticsSnapshot diagnostics = Diagnostics::compute(a.model, a.pose);
  RIG_CHECK(diagnostics.allInvariantsPass());
  RIG_CHECK(diagnostics.anatomicalAuthorityError < 1e-9);
  RIG_CHECK(diagnostics.rootFollowTranslationError < 1e-6);
  RIG_CHECK(diagnostics.faceEyeRigidityError < 1e-6);
  RIG_CHECK(diagnostics.accessoryMotionMax > 1e-5);
  RIG_CHECK(diagnostics.rejectedOutputs == 0);
  for (size_t i = 0; i < a.pose.liveComponent().size(); ++i) {
    const auto& ta = a.pose.liveComponent()[i];
    const auto& tb = b.pose.liveComponent()[i];
    RIG_CHECK_NEAR((ta.translation - tb.translation).norm(), 0.0, 1e-12);
    RIG_CHECK_NEAR(std::abs(ta.rotation.dot(tb.rotation)), 1.0, 1e-12);
  }
}

int main() { return rig_test::runAll("test_physics"); }
