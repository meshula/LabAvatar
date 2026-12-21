#include <MomentumLib/Model/SkeletonState.h>

#include <MomentumLib/Common/Checks.h>

#include <cmath>
#include <vector>

namespace Momentum {

namespace {

Vec3 axisVector(int index) {
  return index == 0 ? Vec3::unitX() : (index == 1 ? Vec3::unitY() : Vec3::unitZ());
}

void setMatrixColumn(Mat3& matrix, int col, const Vec3& value) {
  matrix.m[0][col] = value.x;
  matrix.m[1][col] = value.y;
  matrix.m[2][col] = value.z;
}

}  // namespace

void JointState::set(const Joint& joint,
                     const Scalar* parameters7,
                     const JointState* parentState,
                     bool computeDerivatives) {
  derivDirty = !computeDerivatives;

  localTransform.translation = joint.translationOffset +
                               Vec3{parameters7[TX], parameters7[TY], parameters7[TZ]};

  if (computeDerivatives) {
    if (parentState != nullptr) {
      translationAxis = parentState->transform.rotation.toMat3() * parentState->transform.scale;
    } else {
      translationAxis = Mat3::identity();
    }
    rotationAxis = Mat3::identity();
  }

  localTransform.rotation = joint.preRotation.normalized();
  const Quat parentRotation =
      parentState != nullptr ? parentState->transform.rotation.normalized() : Quat::identity();

  // Apply rotations in index order Z, Y, X so the product is pre * Rz * Ry * Rx.
  for (int index = 2; index >= 0; --index) {
    const Vec3 axis = axisVector(index);
    if (computeDerivatives) {
      const Vec3 worldAxis = (parentRotation * localTransform.rotation).rotate(axis);
      setMatrixColumn(rotationAxis, index, worldAxis);
    }
    const Quat delta = Quat::fromAxisAngle(axis, parameters7[RX + static_cast<size_t>(index)]);
    localTransform.rotation = (localTransform.rotation * delta).normalized();
  }

  localTransform.scale = std::exp2(parameters7[SC]);
  transform = parentState != nullptr ? parentState->transform * localTransform : localTransform;
}

Vec3 JointState::getRotationDerivative(int axis, const Vec3& ref) const {
  MOMENTUM_REQUIRE(!derivDirty, "derivative axes have not been computed");
  MOMENTUM_VALID_ARGUMENT(axis >= 0 && axis < 3, "rotation derivative axis out of range");
  return rotationAxis.col(axis).cross(ref);
}

Vec3 JointState::getTranslationDerivative(int axis) const {
  MOMENTUM_REQUIRE(!derivDirty, "derivative axes have not been computed");
  MOMENTUM_VALID_ARGUMENT(axis >= 0 && axis < 3, "translation derivative axis out of range");
  return translationAxis.col(axis);
}

Vec3 JointState::getScaleDerivative(const Vec3& ref) const {
  return ref * std::log(Scalar(2));
}

SkeletonState::SkeletonState(const JointParameters& parameters,
                             const Skeleton& skeleton,
                             bool computeDerivatives) {
  set(parameters, skeleton, computeDerivatives);
}

void SkeletonState::set(const JointParameters& parameters,
                        const Skeleton& skeleton,
                        bool computeDerivatives) {
  MOMENTUM_VALID_ARGUMENT(parameters.size() == skeleton.jointParameterCount(),
                          "joint parameter size ", parameters.size(),
                          " does not match skeleton joint count ", skeleton.joints.size());
  jointParameters = parameters;
  jointStates.resize(skeleton.joints.size());

  for (size_t i = 0; i < skeleton.joints.size(); ++i) {
    const Joint& joint = skeleton.joints[i];
    const JointState* parentState = nullptr;
    if (joint.parent != kInvalidJoint) {
      MOMENTUM_VALID_ARGUMENT(joint.parent >= 0 && static_cast<size_t>(joint.parent) < i,
                              "joint '", joint.name, "' parent index ", joint.parent,
                              " must precede child index ", i);
      parentState = &jointStates[static_cast<size_t>(joint.parent)];
    }
    jointStates[i].set(joint, &jointParameters[i * kParametersPerJoint], parentState,
                       computeDerivatives);
  }
}

std::vector<Transform> SkeletonState::toTransforms() const {
  std::vector<Transform> out;
  out.reserve(jointStates.size());
  for (const JointState& jointState : jointStates) {
    out.push_back(jointState.transform);
  }
  return out;
}

bool SkeletonState::allFinite() const {
  for (const JointState& jointState : jointStates) {
    if (!jointState.transform.allFinite()) return false;
  }
  return true;
}

Transform transformAtoB(int jointA,
                        int jointB,
                        const Skeleton& skeleton,
                        const SkeletonState& state) {
  MOMENTUM_VALID_ARGUMENT(jointA >= 0 && static_cast<size_t>(jointA) < skeleton.joints.size(),
                          "jointA out of range");
  MOMENTUM_VALID_ARGUMENT(jointB >= 0 && static_cast<size_t>(jointB) < skeleton.joints.size(),
                          "jointB out of range");
  const Transform& worldA = state.jointStates[static_cast<size_t>(jointA)].transform;
  const Transform& worldB = state.jointStates[static_cast<size_t>(jointB)].transform;
  return worldB.inverse() * worldA;
}

}  // namespace Momentum
