#include <MomentumLib/Pose/SupportContacts.h>

#include <MomentumLib/Common/Checks.h>

#include <cmath>
#include <string_view>

namespace Momentum {

bool isFloorLocatorName(std::string_view name) {
  return name.size() >= 5 && name.substr(0, 5) == "Floor";
}

SupportContactList computeFloorLocatorSupportContacts(const SkeletonState& state,
                                                      const std::vector<Locator>& locators,
                                                      Scalar contactHeight,
                                                      const SupportPlane& supportPlane) {
  SupportContactList result;
  for (const Locator& locator : locators) {
    if (!isFloorLocatorName(locator.name)) continue;
    MOMENTUM_VALID_ARGUMENT(locator.parent >= 0 &&
                                static_cast<size_t>(locator.parent) < state.jointStates.size(),
                            "floor locator '", locator.name, "' parent joint out of range");
    const Transform& parentTransform =
        state.jointStates[static_cast<size_t>(locator.parent)].transform;
    const Vec3 position = parentTransform.transformPoint(locator.offset);
    MOMENTUM_REQUIRE(position.allFinite(), "floor locator '", locator.name,
                     "' evaluated to non-finite position");
    result.floorLocatorPositions.push_back(position);
    const Scalar signedDistance = supportPlane.signedDistance(position);
    if (signedDistance <= contactHeight) {
      // The locator offset is parent-local and already reconstructs the contact position.
      result.contacts.push_back(SupportContact{locator.parent, position, locator.offset});
    }
  }
  return result;
}

SupportContactList computeSupportContacts(const Character& character,
                                          const SkeletonState& state,
                                          Scalar contactHeight,
                                          const SupportPlane& supportPlane) {
  return computeFloorLocatorSupportContacts(state, character.locators, contactHeight, supportPlane);
}

std::vector<Vec3> computeSupportContactPositions(const Character& character,
                                                 const SkeletonState& state,
                                                 Scalar contactHeight,
                                                 const SupportPlane& supportPlane) {
  const SupportContactList list =
      computeSupportContacts(character, state, contactHeight, supportPlane);
  std::vector<Vec3> positions;
  positions.reserve(list.contacts.size());
  for (const SupportContact& contact : list.contacts) positions.push_back(contact.position);
  return positions;
}

}  // namespace Momentum
