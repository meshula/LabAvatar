#include "TestHarness.h"

#include <LabAvatar/RcsfMapping.h>

#include <string>
#include <vector>

using namespace LabAvatar;

RIG_TEST_CASE(RcsfCountsAndKnownMappings) {
  const RcsfMapping& mapping = RcsfMapping::instance();
  RIG_CHECK(mapping.canonicalCount() == 94);
  RIG_CHECK(mapping.vrmMappedCount() == 56);
  RIG_CHECK(mapping.momentumMappedCount() == 70);
  RIG_CHECK(mapping.sourceCommit() == "e53d4adc86e0b47dc80506f9c23a18bf40808135");

  const int hips = mapping.findVrm("hips");
  RIG_REQUIRE(hips >= 0);
  RIG_CHECK(mapping.canonicalName(static_cast<size_t>(hips)) == "Hips");
  RIG_CHECK(mapping.momentumSpec(static_cast<size_t>(hips)) == "root");
  const int root = mapping.findCanonical("Root (Parent of e.g. Hips)");
  RIG_REQUIRE(root >= 0);
  RIG_CHECK(mapping.momentumSpec(static_cast<size_t>(root)) == "body_world");
  const int spine = mapping.findCanonical("Spine");
  RIG_REQUIRE(spine >= 0);
  RIG_CHECK(mapping.momentumSpec(static_cast<size_t>(spine)) == "c_spine0");
  RIG_CHECK(mapping.findVrm("leftEye") >= 0);
  RIG_CHECK(mapping.canonicalName(static_cast<size_t>(mapping.findVrm("leftEye"))) == "LeftEye");
  RIG_CHECK(mapping.findVrm("not-a-bone") == -1);
  RIG_CHECK(mapping.findVrm("") == -1);

  // VRM missing rows ('-' => not lookup-able).
  RIG_CHECK(mapping.findVrm("leftThumbTip") == -1);
  const int eyelid = mapping.findCanonical("Left / Right Eyelids");
  RIG_REQUIRE(eyelid >= 0);
  RIG_CHECK(!mapping.joints()[static_cast<size_t>(eyelid)].hasVrm());

  // Grouped Momentum mapping: Spine1/2/etc -> c_spine1/c_spine2.
  const int spineGroup = mapping.findCanonical("Spine1/2/etc");
  RIG_REQUIRE(spineGroup >= 0);
  const std::vector<std::string_view> names = mapping.momentumNamesFor(static_cast<size_t>(spineGroup));
  RIG_CHECK(names.size() == 2);
  RIG_CHECK(names[0] == "c_spine1");
  RIG_CHECK(names[1] == "c_spine2");
  RIG_CHECK(mapping.findMomentum("c_spine2") == spineGroup);
  RIG_CHECK(mapping.findMomentum("c_spine1") == spineGroup);
  RIG_CHECK(mapping.findMomentum("c_spine0") == spine);
  RIG_CHECK(mapping.findMomentum("body_world") == root);
  RIG_CHECK(mapping.findMomentum("root") == hips);

  // Thumb chains and feet were reconciled in LabRCSF e53d4ad.
  const int leftThumbMetacarpal = mapping.findCanonical("LeftThumbMetacarpal");
  RIG_REQUIRE(leftThumbMetacarpal >= 0);
  RIG_CHECK(mapping.momentumSpec(static_cast<size_t>(leftThumbMetacarpal)) == "l_thumb1");
  RIG_CHECK(mapping.findMomentum("l_thumb1") == leftThumbMetacarpal);
  const int leftFoot = mapping.findCanonical("LeftFoot");
  RIG_REQUIRE(leftFoot >= 0);
  RIG_CHECK(mapping.momentumSpec(static_cast<size_t>(leftFoot)) == "l_talocrural");
  const int leftFoot1 = mapping.findCanonical("LeftFoot1");
  RIG_REQUIRE(leftFoot1 >= 0);
  const std::vector<std::string_view> footNames = mapping.momentumNamesFor(static_cast<size_t>(leftFoot1));
  RIG_CHECK(footNames.size() == 2);
  RIG_CHECK(footNames[0] == "l_subtalar");
  RIG_CHECK(footNames[1] == "l_transversetarsal");
  RIG_CHECK(mapping.findMomentum("l_subtalar") == leftFoot1);
  RIG_CHECK(mapping.findMomentum("l_transversetarsal") == leftFoot1);

  RIG_CHECK(mapping.findMomentum("l_eye") == mapping.findCanonical("LeftEye"));
  RIG_CHECK(mapping.findMomentum("not-a-momentum-bone") == -1);
  RIG_CHECK(mapping.findCanonical("Not a canonical joint") == -1);
}

int main() { return rig_test::runAll("test_rcsf"); }
