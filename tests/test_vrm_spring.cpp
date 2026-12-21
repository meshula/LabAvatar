#include "RigFixture.h"
#include "TestHarness.h"

#include <LabAvatar/VrmSpring.h>

#include <filesystem>
#include <fstream>
#include <string>

using namespace LabAvatar;
using namespace rig_test;

namespace {

std::filesystem::path writeTempVrmJson(const std::string& content, const char* name) {
  std::filesystem::path path = std::filesystem::temp_directory_path() / name;
  std::ofstream out(path, std::ios::binary);
  out << content;
  return path;
}

}  // namespace

RIG_TEST_CASE(SpringDataParsesVrm0AndMapsToAccessoryGroups) {
  RigSource source;
  source.name = "spring_fixture";
  auto add = [&](const char* name, int parent, const char* humanoid) {
    SourceBone bone;
    bone.name = name;
    bone.parent = parent;
    bone.humanoidName = humanoid != nullptr ? humanoid : "";
    source.bones.push_back(std::move(bone));
    return static_cast<int>(source.bones.size()) - 1;
  };
  add("Root", -1, nullptr);
  const int hips = add("Hips", 0, "hips");
  const int head = add("Head", hips, "head");
  const int hairRoot = add("HairJoint-a", head, nullptr);
  add("HairJoint-a-child", hairRoot, nullptr);
  const int skirtRoot = add("J_Sec_L_Skirt0", hips, nullptr);
  add("J_Sec_L_Skirt1", skirtRoot, nullptr);

  RigModel model;
  std::string error;
  RIG_REQUIRE(model.build(source, error));

  const std::string json = R"({
    "extensions": {
      "VRM": {
        "secondaryAnimation": {
          "boneGroups": [
            {"comment":"Hair","stiffiness":0.5,"gravityPower":0.02,"dragForce":0.4,
             "hitRadius":0.01,"bones":[3],"colliderGroups":[]},
            {"comment":"Skirt","stiffiness":0.5,"gravityPower":0.0,"dragForce":0.05,
             "hitRadius":0.02,"bones":[5],"colliderGroups":[0]}
          ],
          "colliderGroups": [{"node":1,"colliders":[{"offset":{"x":0,"y":0,"z":0},"radius":0.1}]}]
        }
      }
    }
  })";
  const std::filesystem::path path =
      writeTempVrmJson(json, "labavatar_test_spring_vrm.json");
  VrmSpringData springs;
  RIG_REQUIRE(springs.load(path.string(), error));
  RIG_CHECK(springs.available);
  RIG_CHECK(springs.format == "VRM0.secondaryAnimation");
  RIG_CHECK(springs.groups.size() == 2);
  RIG_CHECK(springs.colliderGroupCount == 1);
  RIG_CHECK(springs.colliderCount == 1);

  std::map<AccessoryGroup, SpringGroupProfile> profiles;
  RIG_REQUIRE(deriveSpringProfiles(springs, model, profiles, error));
  RIG_CHECK(profiles.size() == 2);
  const SpringGroupProfile& hair = profiles.at(AccessoryGroup::Hair);
  RIG_CHECK(hair.vrmGroupCount == 1);
  RIG_CHECK(hair.chainCount == 1);
  RIG_CHECK_NEAR(hair.vrmStiffness, 0.5, 1e-9);
  RIG_CHECK_NEAR(hair.vrmDragForce, 0.4, 1e-9);
  RIG_CHECK_NEAR(hair.kawaiiStiffness, 0.175, 1e-9);
  RIG_CHECK_NEAR(hair.kawaiiDamping, 0.30, 1e-9);
  RIG_CHECK_NEAR(hair.kawaiiRadius, 0.01, 1e-9);
  const SpringGroupProfile& skirt = profiles.at(AccessoryGroup::Skirt);
  RIG_CHECK_NEAR(skirt.vrmStiffness, 0.5, 1e-9);
  RIG_CHECK_NEAR(skirt.kawaiiDamping, 0.1775, 1e-9);
  RIG_CHECK_NEAR(skirt.kawaiiRadius, 0.02, 1e-9);
  std::filesystem::remove(path);
}

RIG_TEST_CASE(SpringDataRejectsMissingOrInvalidFiles) {
  VrmSpringData springs;
  std::string error;
  RIG_CHECK(!springs.load("/nonexistent/labavatar/spring.vrm", error));
  RIG_CHECK(!error.empty());

  const std::filesystem::path path =
      writeTempVrmJson("{\"extensions\":{\"VRM\":{\"humanoid\":{}}}}",
                       "labavatar_test_spring_empty.json");
  RIG_CHECK(!springs.load(path.string(), error));
  RIG_CHECK(!springs.available);
  RIG_CHECK(!error.empty());
  std::filesystem::remove(path);
}

int main() { return rig_test::runAll("test_vrm_spring"); }
