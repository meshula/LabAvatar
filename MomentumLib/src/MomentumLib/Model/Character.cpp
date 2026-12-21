#include <MomentumLib/Model/Character.h>

#include <MomentumLib/Common/Checks.h>

#include <vector>

namespace Momentum {

std::vector<Transform> computeSkinningTransforms(const SkeletonState& state,
                                                  const std::vector<Transform>& inverseBindPose) {
  return computeSkinningTransforms(state.jointStates, inverseBindPose);
}

std::vector<Transform> computeSkinningTransforms(const std::vector<JointState>& jointStates,
                                                  const std::vector<Transform>& inverseBindPose) {
  MOMENTUM_VALID_ARGUMENT(jointStates.size() == inverseBindPose.size(),
                          "inverse bind pose size ", inverseBindPose.size(),
                          " does not match joint count ", jointStates.size());
  std::vector<Transform> transforms;
  transforms.reserve(jointStates.size());
  for (size_t i = 0; i < jointStates.size(); ++i) {
    transforms.push_back(jointStates[i].transform * inverseBindPose[i]);
  }
  return transforms;
}

std::vector<Vec3> applySSD(const SkinWeights& skin,
                           const std::vector<Vec3>& points,
                           const std::vector<Transform>& skinningTransforms) {
  MOMENTUM_VALID_ARGUMENT(skin.jointIndices.size() == skin.weights.size(),
                          "skin weights index/weight arrays differ in size");
  MOMENTUM_VALID_ARGUMENT(points.size() == skin.jointIndices.size(),
                          "point count ", points.size(), " does not match skin vertex count ",
                          skin.jointIndices.size());
  std::vector<Vec3> out(points.size());
  for (size_t v = 0; v < points.size(); ++v) {
    Vec3 accumulated{};
    for (size_t k = 0; k < 4; ++k) {
      const Scalar weight = skin.weights[v][k];
      if (weight == 0) continue;
      const int jointIndex = skin.jointIndices[v][k];
      MOMENTUM_VALID_ARGUMENT(jointIndex >= 0 &&
                                  static_cast<size_t>(jointIndex) < skinningTransforms.size(),
                              "skin joint index out of range for vertex ", v);
      accumulated += skinningTransforms[static_cast<size_t>(jointIndex)].transformPoint(points[v]) * weight;
    }
    out[v] = accumulated;
  }
  return out;
}

std::vector<Vec3> applySSD(const std::vector<Transform>& inverseBindPose,
                           const SkinWeights& skin,
                           const std::vector<Vec3>& points,
                           const SkeletonState& state) {
  const std::vector<Transform> transforms = computeSkinningTransforms(state, inverseBindPose);
  return applySSD(skin, points, transforms);
}

void CharacterState::set(const Character& character,
                         const CharacterParameters& characterParameters,
                         bool applyLimits,
                         bool updateMesh) {
  parameters = characterParameters;
  jointParameters = character.parameterTransform.apply(characterParameters);
  if (applyLimits) {
    jointParameters = applyPassiveJointParameterLimits(character.parameterLimits, jointParameters);
  }
  skeletonState.set(jointParameters, character.skeleton, true);

  locatorPositions.clear();
  locatorPositions.reserve(character.locators.size());
  for (const Locator& locator : character.locators) {
    MOMENTUM_VALID_ARGUMENT(locator.parent >= 0 &&
                                static_cast<size_t>(locator.parent) < skeletonState.jointStates.size(),
                            "locator '", locator.name, "' parent joint out of range");
    const Transform& parentTransform =
        skeletonState.jointStates[static_cast<size_t>(locator.parent)].transform;
    locatorPositions.push_back(parentTransform.transformPoint(locator.offset));
  }

  meshPositions.clear();
  if (updateMesh && !character.mesh.vertices.empty() && !character.skinWeights.jointIndices.empty()) {
    MOMENTUM_VALID_ARGUMENT(!character.inverseBindPose.empty(),
                            "character has skin weights but no inverse bind pose");
    meshPositions = applySSD(character.inverseBindPose, character.skinWeights,
                             character.mesh.vertices, skeletonState);
  }
}

void CharacterState::set(const Character& character,
                         const ModelParameters& modelParameters,
                         bool applyLimits,
                         bool updateMesh) {
  CharacterParameters params;
  params.pose = modelParameters;
  set(character, params, applyLimits, updateMesh);
}

}  // namespace Momentum
