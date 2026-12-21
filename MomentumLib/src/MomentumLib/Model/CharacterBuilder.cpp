#include <MomentumLib/Model/CharacterBuilder.h>

#include <MomentumLib/Common/Checks.h>

#include <utility>

namespace Momentum {

CharacterBuilder& CharacterBuilder::setName(std::string nameIn) {
  character_.name = std::move(nameIn);
  return *this;
}

CharacterBuilder& CharacterBuilder::setSkeleton(Skeleton skeletonIn) {
  character_.skeleton = std::move(skeletonIn);
  return *this;
}

CharacterBuilder& CharacterBuilder::setParameterTransform(ParameterTransform transformIn) {
  character_.parameterTransform = std::move(transformIn);
  return *this;
}

CharacterBuilder& CharacterBuilder::addLimit(const ParameterLimit& limit) {
  character_.parameterLimits.push_back(limit);
  return *this;
}

CharacterBuilder& CharacterBuilder::setLimits(ParameterLimits limits) {
  character_.parameterLimits = std::move(limits);
  return *this;
}

CharacterBuilder& CharacterBuilder::addLocator(const Locator& locator) {
  character_.locators.push_back(locator);
  return *this;
}

CharacterBuilder& CharacterBuilder::setLocators(std::vector<Locator> locatorsIn) {
  character_.locators = std::move(locatorsIn);
  return *this;
}

CharacterBuilder& CharacterBuilder::addCollisionShape(const CollisionShape& shape) {
  character_.collision.shapes.push_back(shape);
  return *this;
}

CharacterBuilder& CharacterBuilder::setCollision(CollisionGeometry collisionIn) {
  character_.collision = std::move(collisionIn);
  return *this;
}

CharacterBuilder& CharacterBuilder::setMesh(Mesh meshIn) {
  character_.mesh = std::move(meshIn);
  return *this;
}

CharacterBuilder& CharacterBuilder::setSkinWeights(SkinWeights skinIn) {
  character_.skinWeights = std::move(skinIn);
  return *this;
}

CharacterBuilder& CharacterBuilder::setInverseBindPose(
    std::vector<Transform> inverseBindPoseIn) {
  character_.inverseBindPose = std::move(inverseBindPoseIn);
  return *this;
}

CharacterBuilder& CharacterBuilder::addPhysicalProperties(const JointPhysicalProperties& properties) {
  character_.physicalProperties.push_back(properties);
  return *this;
}

CharacterBuilder& CharacterBuilder::setPhysicalProperties(PhysicalProperties propertiesIn) {
  character_.physicalProperties = std::move(propertiesIn);
  return *this;
}

Character CharacterBuilder::build() const {
  Character result = character_;
  result.skeleton.validate();

  const int numJointParams = static_cast<int>(result.skeleton.jointParameterCount());
  MOMENTUM_VALID_ARGUMENT(result.parameterTransform.transform.rows() == numJointParams,
                          "parameter transform rows ", result.parameterTransform.transform.rows(),
                          " must equal skeleton joint parameter count ", numJointParams);
  MOMENTUM_VALID_ARGUMENT(
      result.parameterTransform.offsets.empty() ||
          static_cast<int>(result.parameterTransform.offsets.size()) == numJointParams,
      "parameter transform offsets size must be zero or match joint parameter count");
  if (result.parameterTransform.offsets.empty()) {
    result.parameterTransform.offsets.assign(static_cast<size_t>(numJointParams), Scalar(0));
  }
  if (result.parameterTransform.activeJointParams.empty()) {
    result.parameterTransform.rebuildActiveJointParams();
  } else {
    MOMENTUM_VALID_ARGUMENT(
        static_cast<int>(result.parameterTransform.activeJointParams.size()) == numJointParams,
        "activeJointParams size must match joint parameter count");
  }
  if (result.parameterTransform.names.empty() &&
      result.parameterTransform.transform.cols() > 0) {
    result.parameterTransform.names.resize(
        static_cast<size_t>(result.parameterTransform.transform.cols()));
    for (int i = 0; i < result.parameterTransform.transform.cols(); ++i) {
      result.parameterTransform.names[static_cast<size_t>(i)] = "param_" + std::to_string(i);
    }
  } else {
    MOMENTUM_VALID_ARGUMENT(
        static_cast<int>(result.parameterTransform.names.size()) ==
            result.parameterTransform.transform.cols(),
        "parameter transform name count must match model parameter column count");
  }

  const int numModelParams = result.parameterTransform.transform.cols();
  for (const ParameterLimit& limit : result.parameterLimits) {
    switch (limit.type) {
      case LimitType::MinMax:
        MOMENTUM_VALID_ARGUMENT(limit.parameterIndex < static_cast<size_t>(numModelParams),
                                "MinMax limit parameter index out of range");
        break;
      case LimitType::MinMaxJoint:
      case LimitType::MinMaxJointPassive:
        MOMENTUM_VALID_ARGUMENT(
            limit.jointIndex < result.skeleton.joints.size() &&
                limit.jointParameter < kParametersPerJoint,
            "joint MinMax limit index out of range");
        break;
      case LimitType::Linear:
        MOMENTUM_VALID_ARGUMENT(limit.referenceIndex < static_cast<size_t>(numModelParams) &&
                                    limit.targetIndex < static_cast<size_t>(numModelParams),
                                "Linear limit parameter index out of range");
        break;
      case LimitType::LinearJoint:
        MOMENTUM_VALID_ARGUMENT(
            limit.referenceJointIndex < result.skeleton.joints.size() &&
                limit.referenceJointParameter < kParametersPerJoint &&
                limit.targetJointIndex < result.skeleton.joints.size() &&
                limit.targetJointParameter < kParametersPerJoint,
            "LinearJoint limit index out of range");
        break;
      case LimitType::HalfPlane:
        MOMENTUM_VALID_ARGUMENT(limit.param1 < static_cast<size_t>(numModelParams) &&
                                    limit.param2 < static_cast<size_t>(numModelParams),
                                "HalfPlane limit parameter index out of range");
        break;
      case LimitType::Ellipsoid:
        MOMENTUM_VALID_ARGUMENT(limit.ellipsoidParent < result.skeleton.joints.size() &&
                                    limit.ellipsoidPointParent < result.skeleton.joints.size(),
                                "Ellipsoid limit joint index out of range");
        break;
    }
  }

  for (const Locator& locator : result.locators) {
    MOMENTUM_VALID_ARGUMENT(locator.parent >= 0 &&
                                static_cast<size_t>(locator.parent) < result.skeleton.joints.size(),
                            "locator '", locator.name, "' parent joint out of range");
  }
  for (const CollisionShape& shape : result.collision.shapes) {
    MOMENTUM_VALID_ARGUMENT(shape.parent >= 0 &&
                                static_cast<size_t>(shape.parent) < result.skeleton.joints.size(),
                            "collision shape '", shape.name, "' parent joint out of range");
  }
  if (!result.inverseBindPose.empty()) {
    MOMENTUM_VALID_ARGUMENT(result.inverseBindPose.size() == result.skeleton.joints.size(),
                            "inverse bind pose size must match skeleton joint count");
  }
  if (!result.skinWeights.jointIndices.empty()) {
    MOMENTUM_VALID_ARGUMENT(result.skinWeights.jointIndices.size() ==
                                result.skinWeights.weights.size(),
                            "skin weights index/weight arrays differ in size");
    if (!result.mesh.vertices.empty()) {
      MOMENTUM_VALID_ARGUMENT(result.skinWeights.vertexCount() == result.mesh.vertices.size(),
                              "skin vertex count must match mesh vertex count");
    }
  }
  for (JointPhysicalProperties& properties : result.physicalProperties) {
    if (properties.jointIndex == kInvalidJoint && !properties.jointName.empty()) {
      properties.jointIndex = result.skeleton.findJoint(properties.jointName);
    }
    MOMENTUM_VALID_ARGUMENT(properties.jointIndex >= 0 &&
                                static_cast<size_t>(properties.jointIndex) < result.skeleton.joints.size(),
                            "physical properties joint index out of range");
  }
  return result;
}

}  // namespace Momentum
