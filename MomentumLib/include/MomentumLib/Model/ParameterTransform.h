#pragma once

#include <MomentumLib/Math/SparseMatrix.h>
#include <MomentumLib/Math/Types.h>

#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace Momentum {

using ModelParameters = std::vector<Scalar>;
using JointParameters = std::vector<Scalar>;

/// Model pose parameters plus optional joint-space offsets (identity/bone-scale offsets).
struct CharacterParameters {
  ModelParameters pose;
  JointParameters offsets;
};

/// Maps model parameters to joint parameters: jointParams = transform * modelParams + offsets.
struct ParameterTransform {
  std::vector<std::string> names;
  SparseRowMatrix transform;
  std::vector<Scalar> offsets;
  std::vector<bool> activeJointParams;
  std::map<std::string, ParameterSet> parameterSets;

  static ParameterTransform empty(int numJointParameters);
  static ParameterTransform identity(const std::vector<std::string>& jointNames);

  /// Computes activeJointParams for the given enabled model parameter set.
  std::vector<bool> computeActiveJointParams(const ParameterSet& enabled) const;
  void rebuildActiveJointParams();

  int getParameterIdByName(std::string_view name) const;
  int getParameterIdByNameOrThrow(std::string_view name) const;

  JointParameters apply(const ModelParameters& modelParameters) const;
  JointParameters apply(const CharacterParameters& parameters) const;
  JointParameters zero() const;
  JointParameters bindPose() const;

  int numJointParameters() const { return transform.rows(); }
  int numModelParameters() const { return transform.cols(); }
};

}  // namespace Momentum
