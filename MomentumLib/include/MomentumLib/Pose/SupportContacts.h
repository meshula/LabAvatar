#pragma once

#include <MomentumLib/Math/Types.h>
#include <MomentumLib/Model/Character.h>
#include <MomentumLib/Model/SkeletonState.h>

#include <string_view>
#include <vector>

namespace Momentum {

/// Oriented support plane: normal . x = offset. Normal is normalized by the helpers.
struct SupportPlane {
  Vec3 normal{0, 1, 0};
  Scalar offset = 0;

  [[nodiscard]] Vec3 normalizedNormal() const {
    const Scalar norm = normal.norm();
    return norm > kEpsilon ? normal / norm : Vec3{0, 1, 0};
  }
  [[nodiscard]] Scalar signedDistance(const Vec3& point) const {
    const Scalar norm = normal.norm();
    return norm > kEpsilon ? (normal.dot(point) - offset) / norm
                           : (Vec3{0, 1, 0}.dot(point) - offset);
  }
  [[nodiscard]] Vec3 project(const Vec3& point) const {
    const Vec3 n = normalizedNormal();
    const Scalar d = n.dot(point) - signedDistance(point);
    return point - n * (n.dot(point) - d);
  }
};

/// A support contact selected from floor locators (or future collision contacts).
struct SupportContact {
  int parentJoint = kInvalidJoint;
  Vec3 position{};
  Vec3 parentOffset{};
};

struct SupportContactList {
  std::vector<SupportContact> contacts;
  std::vector<Vec3> floorLocatorPositions;
};

/// Momentum convention: locators whose names start with "Floor" are floor/support locators.
[[nodiscard]] bool isFloorLocatorName(std::string_view name);

/// Contacts from floor locators whose signed plane distance <= contactHeight.
/// `floorLocatorPositions` contains all floor-locator positions.
SupportContactList computeFloorLocatorSupportContacts(const SkeletonState& state,
                                                      const std::vector<Locator>& locators,
                                                      Scalar contactHeight,
                                                      const SupportPlane& supportPlane);

/// Character-level support contact query (currently floor locators; collision query deferred).
SupportContactList computeSupportContacts(const Character& character,
                                          const SkeletonState& state,
                                          Scalar contactHeight,
                                          const SupportPlane& supportPlane);

std::vector<Vec3> computeSupportContactPositions(const Character& character,
                                                 const SkeletonState& state,
                                                 Scalar contactHeight,
                                                 const SupportPlane& supportPlane);

}  // namespace Momentum
