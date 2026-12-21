#pragma once

#include <MomentumLib/Math/Types.h>
#include <MomentumLib/Model/Joint.h>
#include <MomentumLib/Model/ParameterLimits.h>
#include <MomentumLib/Model/ParameterTransform.h>
#include <MomentumLib/Model/Skeleton.h>
#include <MomentumLib/Model/SkeletonState.h>

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace Momentum {

/// Named point offset attached to a joint (for example "FloorL"/"FloorR" support contacts,
/// interaction targets, or diagnostic markers).
struct Locator {
  std::string name;
  int parent = kInvalidJoint;
  Vec3 offset{};
};

enum class CollisionShapeType { Sphere, Capsule, Box };

/// Simple collision volume attached to a joint. Spheres use radius; capsules use radius and
/// height (segment length along the shape's local +Y axis); boxes use halfExtents.
struct CollisionShape {
  std::string name;
  CollisionShapeType type = CollisionShapeType::Sphere;
  int parent = kInvalidJoint;
  Vec3 offset{};
  Quat offsetRotation{0, 0, 0, 1};
  Scalar radius = 0;
  Scalar height = 0;
  Vec3 halfExtents{0, 0, 0};
};

struct CollisionGeometry {
  std::vector<CollisionShape> shapes;
  bool empty() const { return shapes.empty(); }
};

/// Minimal triangle mesh container for demo/renderer and skinning.
struct Mesh {
  std::vector<Vec3> vertices;
  std::vector<Vec3> normals;
  std::vector<Vec2> texcoords;
  std::vector<uint32_t> indices;
};

/// Per-vertex joint influences (up to 4) for linear blend skinning.
struct SkinWeights {
  std::vector<std::array<int, 4>> jointIndices;
  std::vector<std::array<Scalar, 4>> weights;

  size_t vertexCount() const { return jointIndices.size(); }
};

struct Character {
  std::string name;
  Skeleton skeleton;
  ParameterTransform parameterTransform;
  ParameterLimits parameterLimits;
  std::vector<Locator> locators;
  CollisionGeometry collision;
  Mesh mesh;
  SkinWeights skinWeights;
  std::vector<Transform> inverseBindPose;
  PhysicalProperties physicalProperties;
};

/// Compute `jointWorld * inverseBindPose` per joint.
std::vector<Transform> computeSkinningTransforms(const SkeletonState& state,
                                                  const std::vector<Transform>& inverseBindPose);
std::vector<Transform> computeSkinningTransforms(const std::vector<JointState>& jointStates,
                                                  const std::vector<Transform>& inverseBindPose);

/// Apply linear blend skinning to points using precomputed skinning transforms.
std::vector<Vec3> applySSD(const SkinWeights& skin,
                           const std::vector<Vec3>& points,
                           const std::vector<Transform>& skinningTransforms);
std::vector<Vec3> applySSD(const std::vector<Transform>& inverseBindPose,
                           const SkinWeights& skin,
                           const std::vector<Vec3>& points,
                           const SkeletonState& state);

/// Evaluated character state (parameters, skeleton state, locator positions, skinned vertices).
struct CharacterState {
  CharacterParameters parameters;
  JointParameters jointParameters;
  SkeletonState skeletonState;
  std::vector<Vec3> locatorPositions;
  std::vector<Vec3> meshPositions;

  void set(const Character& character,
           const CharacterParameters& characterParameters,
           bool applyLimits = true,
           bool updateMesh = true);
  void set(const Character& character,
           const ModelParameters& modelParameters,
           bool applyLimits = true,
           bool updateMesh = true);
};

}  // namespace Momentum
