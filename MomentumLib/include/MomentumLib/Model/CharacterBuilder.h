#pragma once

#include <MomentumLib/Model/Character.h>

#include <string>
#include <vector>

namespace Momentum {

/// Programmatic Character builder (no file loaders). Validates dimensions/references in build().
class CharacterBuilder {
 public:
  CharacterBuilder& setName(std::string nameIn);
  CharacterBuilder& setSkeleton(Skeleton skeletonIn);
  CharacterBuilder& setParameterTransform(ParameterTransform transformIn);
  CharacterBuilder& addLimit(const ParameterLimit& limit);
  CharacterBuilder& setLimits(ParameterLimits limits);
  CharacterBuilder& addLocator(const Locator& locator);
  CharacterBuilder& setLocators(std::vector<Locator> locatorsIn);
  CharacterBuilder& addCollisionShape(const CollisionShape& shape);
  CharacterBuilder& setCollision(CollisionGeometry collisionIn);
  CharacterBuilder& setMesh(Mesh meshIn);
  CharacterBuilder& setSkinWeights(SkinWeights skinIn);
  CharacterBuilder& setInverseBindPose(std::vector<Transform> inverseBindPoseIn);
  CharacterBuilder& addPhysicalProperties(const JointPhysicalProperties& properties);
  CharacterBuilder& setPhysicalProperties(PhysicalProperties propertiesIn);

  Character build() const;

 private:
  Character character_;
};

}  // namespace Momentum
