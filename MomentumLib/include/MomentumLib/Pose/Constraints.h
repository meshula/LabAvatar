#pragma once

#include <MomentumLib/Math/LinearAlgebra.h>
#include <MomentumLib/Math/Types.h>
#include <MomentumLib/Model/Character.h>
#include <MomentumLib/Model/ParameterLimits.h>
#include <MomentumLib/Solver/SkeletonErrorFunction.h>

#include <string>
#include <vector>

namespace Momentum {

// ---------------------------------------------------------------------------
// Position targets (3 residuals per constraint)
// ---------------------------------------------------------------------------

struct PositionConstraint {
  int parent = kInvalidJoint;
  Vec3 offset{};
  Vec3 target{};
  Scalar weight = 1;
  std::string name;
};

class PositionErrorFunction final : public SkeletonErrorFunction {
 public:
  void addConstraint(int parent,
                     const Vec3& offset,
                     const Vec3& target,
                     Scalar weight = 1,
                     std::string name = {});
  void addConstraint(const PositionConstraint& constraint);
  void setConstraints(std::vector<PositionConstraint> constraints);
  void clearConstraints();
  [[nodiscard]] const std::vector<PositionConstraint>& constraints() const { return constraints_; }
  [[nodiscard]] int jacobianSize() const override {
    return static_cast<int>(constraints_.size()) * 3;
  }
  void evaluate(const ModelParameters& parameters,
                const SkeletonState& state,
                const Character& character,
                int rowOffset,
                std::vector<Scalar>& residuals,
                DenseMatrix* jacobian) const override;

 private:
  std::vector<PositionConstraint> constraints_;
};

// ---------------------------------------------------------------------------
// Orientation targets (9 residuals per constraint: 3x3 rotation difference)
// ---------------------------------------------------------------------------

struct OrientationConstraint {
  int parent = kInvalidJoint;
  Quat offset{0, 0, 0, 1};
  Quat target{0, 0, 0, 1};
  Scalar weight = 1;
  std::string name;
};

class OrientationErrorFunction final : public SkeletonErrorFunction {
 public:
  void addConstraint(int parent,
                     const Quat& offset,
                     const Quat& target,
                     Scalar weight = 1,
                     std::string name = {});
  void addConstraint(const OrientationConstraint& constraint);
  void setConstraints(std::vector<OrientationConstraint> constraints);
  void clearConstraints();
  [[nodiscard]] const std::vector<OrientationConstraint>& constraints() const { return constraints_; }
  [[nodiscard]] int jacobianSize() const override {
    return static_cast<int>(constraints_.size()) * 9;
  }
  void evaluate(const ModelParameters& parameters,
                const SkeletonState& state,
                const Character& character,
                int rowOffset,
                std::vector<Scalar>& residuals,
                DenseMatrix* jacobian) const override;

 private:
  std::vector<OrientationConstraint> constraints_;
};

// ---------------------------------------------------------------------------
// Aim targets (3 residuals per constraint)
// ---------------------------------------------------------------------------

struct AimConstraint {
  int parent = kInvalidJoint;
  Vec3 localPoint{};
  Vec3 localDir{0, 0, 1};
  Vec3 globalTarget{};
  Scalar weight = 1;
  std::string name;
};

class AimErrorFunction final : public SkeletonErrorFunction {
 public:
  void addConstraint(int parent,
                     const Vec3& localPoint,
                     const Vec3& localDir,
                     const Vec3& globalTarget,
                     Scalar weight = 1,
                     std::string name = {});
  void addConstraint(const AimConstraint& constraint);
  void setConstraints(std::vector<AimConstraint> constraints);
  void clearConstraints();
  [[nodiscard]] const std::vector<AimConstraint>& constraints() const { return constraints_; }
  [[nodiscard]] int jacobianSize() const override {
    return static_cast<int>(constraints_.size()) * 3;
  }
  void evaluate(const ModelParameters& parameters,
                const SkeletonState& state,
                const Character& character,
                int rowOffset,
                std::vector<Scalar>& residuals,
                DenseMatrix* jacobian) const override;

 private:
  std::vector<AimConstraint> constraints_;
};

// ---------------------------------------------------------------------------
// Fixed-axis targets (3 residuals per constraint: local axis - global axis)
// ---------------------------------------------------------------------------

struct FixedAxisConstraint {
  int parent = kInvalidJoint;
  Vec3 localAxis{1, 0, 0};
  Vec3 globalAxis{1, 0, 0};
  Scalar weight = 1;
  std::string name;
};

class FixedAxisErrorFunction final : public SkeletonErrorFunction {
 public:
  void addConstraint(int parent,
                     const Vec3& localAxis,
                     const Vec3& globalAxis,
                     Scalar weight = 1,
                     std::string name = {});
  void addConstraint(const FixedAxisConstraint& constraint);
  void setConstraints(std::vector<FixedAxisConstraint> constraints);
  void clearConstraints();
  [[nodiscard]] const std::vector<FixedAxisConstraint>& constraints() const { return constraints_; }
  [[nodiscard]] int jacobianSize() const override {
    return static_cast<int>(constraints_.size()) * 3;
  }
  void evaluate(const ModelParameters& parameters,
                const SkeletonState& state,
                const Character& character,
                int rowOffset,
                std::vector<Scalar>& residuals,
                DenseMatrix* jacobian) const override;

 private:
  std::vector<FixedAxisConstraint> constraints_;
};

// ---------------------------------------------------------------------------
// Distance constraints (1 residual per constraint)
// ---------------------------------------------------------------------------

struct JointToJointDistanceConstraint {
  int joint1 = kInvalidJoint;
  Vec3 offset1{};
  int joint2 = kInvalidJoint;
  Vec3 offset2{};
  Scalar targetDistance = 0;
  Scalar weight = 1;
  std::string name;
};

class JointToJointDistanceErrorFunction final : public SkeletonErrorFunction {
 public:
  void addConstraint(int joint1,
                     const Vec3& offset1,
                     int joint2,
                     const Vec3& offset2,
                     Scalar targetDistance,
                     Scalar weight = 1,
                     std::string name = {});
  void addConstraint(const JointToJointDistanceConstraint& constraint);
  void clearConstraints();
  [[nodiscard]] const std::vector<JointToJointDistanceConstraint>& constraints() const {
    return constraints_;
  }
  [[nodiscard]] int jacobianSize() const override {
    return static_cast<int>(constraints_.size());
  }
  void evaluate(const ModelParameters& parameters,
                const SkeletonState& state,
                const Character& character,
                int rowOffset,
                std::vector<Scalar>& residuals,
                DenseMatrix* jacobian) const override;

 private:
  std::vector<JointToJointDistanceConstraint> constraints_;
};

struct DistanceConstraint {
  int joint = kInvalidJoint;
  Vec3 offset{};
  Vec3 origin{};
  Scalar targetDistance = 0;
  Scalar weight = 1;
  std::string name;
};

class DistanceErrorFunction final : public SkeletonErrorFunction {
 public:
  void addConstraint(int joint,
                     const Vec3& offset,
                     const Vec3& origin,
                     Scalar targetDistance,
                     Scalar weight = 1,
                     std::string name = {});
  void addConstraint(const DistanceConstraint& constraint);
  void clearConstraints();
  [[nodiscard]] const std::vector<DistanceConstraint>& constraints() const { return constraints_; }
  [[nodiscard]] int jacobianSize() const override {
    return static_cast<int>(constraints_.size());
  }
  void evaluate(const ModelParameters& parameters,
                const SkeletonState& state,
                const Character& character,
                int rowOffset,
                std::vector<Scalar>& residuals,
                DenseMatrix* jacobian) const override;

 private:
  std::vector<DistanceConstraint> constraints_;
};

// ---------------------------------------------------------------------------
// Parameter prior/regularization (one residual per selected model parameter)
// ---------------------------------------------------------------------------

struct ParameterPriorConstraint {
  size_t parameterIndex = 0;
  Scalar targetValue = 0;
  Scalar weight = 1;
  std::string name;
};

class ParameterPriorErrorFunction final : public SkeletonErrorFunction {
 public:
  void addConstraint(size_t parameterIndex,
                     Scalar targetValue,
                     Scalar weight = 1,
                     std::string name = {});
  void setTargets(const std::vector<Scalar>& targets, Scalar weight = 1);
  void clearConstraints();
  [[nodiscard]] const std::vector<ParameterPriorConstraint>& constraints() const {
    return constraints_;
  }
  [[nodiscard]] int jacobianSize() const override {
    return static_cast<int>(constraints_.size());
  }
  void evaluate(const ModelParameters& parameters,
                const SkeletonState& state,
                const Character& character,
                int rowOffset,
                std::vector<Scalar>& residuals,
                DenseMatrix* jacobian) const override;

 private:
  std::vector<ParameterPriorConstraint> constraints_;
};

// ---------------------------------------------------------------------------
// Parameter limits (one residual per active limit; Ellipsoid rows deferred = 0)
// ---------------------------------------------------------------------------

class LimitErrorFunction final : public SkeletonErrorFunction {
 public:
  LimitErrorFunction() = default;
  explicit LimitErrorFunction(const ParameterLimits& limits) : limits_(limits) {}

  void setLimits(const ParameterLimits& limits) { limits_ = limits; }
  void setLimits(const Character& character) { limits_ = character.parameterLimits; }
  [[nodiscard]] const ParameterLimits& limits() const { return limits_; }

  [[nodiscard]] int jacobianSize() const override;
  void evaluate(const ModelParameters& parameters,
                const SkeletonState& state,
                const Character& character,
                int rowOffset,
                std::vector<Scalar>& residuals,
                DenseMatrix* jacobian) const override;

 private:
  ParameterLimits limits_;
};

// ---------------------------------------------------------------------------
// Center of mass target (3 residuals per constraint)
// ---------------------------------------------------------------------------

struct CenterOfMassConstraint {
  std::vector<int> jointIndices;
  std::vector<Scalar> masses;
  std::vector<Vec3> offsets;  // empty or same size as jointIndices
  Vec3 target{};
  bool projectToPlane = false;
  Vec3 projectionNormal{0, 1, 0};
  Scalar projectionOffset = 0;
  Scalar weight = 1;
  std::string name;

  [[nodiscard]] Scalar totalMass() const;
};

class CenterOfMassErrorFunction final : public SkeletonErrorFunction {
 public:
  void addConstraint(const CenterOfMassConstraint& constraint);
  void setConstraints(std::vector<CenterOfMassConstraint> constraints);
  void clearConstraints();
  [[nodiscard]] const std::vector<CenterOfMassConstraint>& constraints() const { return constraints_; }
  [[nodiscard]] int jacobianSize() const override {
    return static_cast<int>(constraints_.size()) * 3;
  }
  void evaluate(const ModelParameters& parameters,
                const SkeletonState& state,
                const Character& character,
                int rowOffset,
                std::vector<Scalar>& residuals,
                DenseMatrix* jacobian) const override;

 private:
  std::vector<CenterOfMassConstraint> constraints_;
};

// ---------------------------------------------------------------------------
// Support-plane clearance (1 residual per point constraint; penalizes points below plane)
// ---------------------------------------------------------------------------

struct PlanePointConstraint {
  int parent = kInvalidJoint;
  Vec3 offset{};
  Scalar weight = 1;
  std::string name;
};

class PlaneErrorFunction : public SkeletonErrorFunction {
 public:
  PlaneErrorFunction() = default;
  PlaneErrorFunction(const Vec3& normal, Scalar offset) { setPlane(normal, offset); }

  void setPlane(const Vec3& normal, Scalar offset);
  [[nodiscard]] const Vec3& normal() const { return normal_; }
  [[nodiscard]] Scalar offset() const { return offset_; }

  void addConstraint(int parent,
                     const Vec3& offset,
                     Scalar weight = 1,
                     std::string name = {});
  void addConstraint(const PlanePointConstraint& constraint);
  void clearConstraints();
  [[nodiscard]] const std::vector<PlanePointConstraint>& constraints() const { return constraints_; }
  [[nodiscard]] int jacobianSize() const override {
    return static_cast<int>(constraints_.size());
  }
  void evaluate(const ModelParameters& parameters,
                const SkeletonState& state,
                const Character& character,
                int rowOffset,
                std::vector<Scalar>& residuals,
                DenseMatrix* jacobian) const override;

 private:
  Vec3 normal_{0, 1, 0};
  Scalar offset_ = 0;
  std::vector<PlanePointConstraint> constraints_;
};

class FloorErrorFunction : public PlaneErrorFunction {
 public:
  using PlaneErrorFunction::PlaneErrorFunction;
};

class PlaneCollisionErrorFunction : public PlaneErrorFunction {
 public:
  using PlaneErrorFunction::PlaneErrorFunction;
};

}  // namespace Momentum
