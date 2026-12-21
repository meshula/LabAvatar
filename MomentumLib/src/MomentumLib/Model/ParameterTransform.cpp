#include <MomentumLib/Model/ParameterTransform.h>

#include <MomentumLib/Common/Checks.h>
#include <MomentumLib/Model/Joint.h>

#include <string>

namespace Momentum {

ParameterTransform ParameterTransform::empty(int numJointParameters) {
  MOMENTUM_VALID_ARGUMENT(numJointParameters >= 0, "negative joint parameter count");
  ParameterTransform result;
  result.transform.resize(numJointParameters, 0);
  result.offsets.assign(static_cast<size_t>(numJointParameters), Scalar(0));
  result.activeJointParams.assign(static_cast<size_t>(numJointParameters), false);
  return result;
}

ParameterTransform ParameterTransform::identity(const std::vector<std::string>& jointNames) {
  ParameterTransform result;
  const size_t nJoints = jointNames.size();
  const int nJointParameters = static_cast<int>(nJoints * kParametersPerJoint);
  result.offsets.assign(static_cast<size_t>(nJointParameters), Scalar(0));
  result.activeJointParams.assign(static_cast<size_t>(nJointParameters), true);
  result.transform.setIdentity(nJointParameters);
  result.names.resize(static_cast<size_t>(nJointParameters));
  for (size_t i = 0; i < nJoints; ++i) {
    for (size_t j = 0; j < kParametersPerJoint; ++j) {
      result.names[i * kParametersPerJoint + j] =
          jointNames[i] + "_" + kJointParameterNames[j];
    }
  }
  return result;
}

std::vector<bool> ParameterTransform::computeActiveJointParams(const ParameterSet& enabled) const {
  std::vector<bool> result(static_cast<size_t>(transform.rows()), false);
  MOMENTUM_VALID_ARGUMENT(static_cast<int>(enabled.size()) == transform.cols(),
                          "enabled parameter size ", enabled.size(),
                          " does not match transform columns ", transform.cols());
  for (int row = 0; row < transform.rows(); ++row) {
    for (const auto& entry : transform.row(row)) {
      if (enabled.test(static_cast<size_t>(entry.first))) {
        result[static_cast<size_t>(row)] = true;
        break;
      }
    }
  }
  return result;
}

void ParameterTransform::rebuildActiveJointParams() {
  activeJointParams = computeActiveJointParams(ParameterSet::all(static_cast<size_t>(transform.cols())));
}

int ParameterTransform::getParameterIdByName(std::string_view name) const {
  for (size_t i = 0; i < names.size(); ++i) {
    if (names[i] == name) return static_cast<int>(i);
  }
  return -1;
}

int ParameterTransform::getParameterIdByNameOrThrow(std::string_view name) const {
  const int index = getParameterIdByName(name);
  MOMENTUM_VALID_ARGUMENT(index >= 0, "model parameter '", name, "' not found");
  return index;
}

JointParameters ParameterTransform::apply(const ModelParameters& modelParameters) const {
  MOMENTUM_VALID_ARGUMENT(static_cast<int>(modelParameters.size()) == transform.cols(),
                          "model parameter size ", modelParameters.size(),
                          " does not match transform columns ", transform.cols());
  MOMENTUM_VALID_ARGUMENT(static_cast<int>(offsets.size()) == transform.rows(),
                          "transform offset size ", offsets.size(),
                          " does not match transform rows ", transform.rows());
  return transform.apply(modelParameters, offsets);
}

JointParameters ParameterTransform::apply(const CharacterParameters& parameters) const {
  MOMENTUM_VALID_ARGUMENT(static_cast<int>(parameters.pose.size()) == transform.cols(),
                          "pose parameter size ", parameters.pose.size(),
                          " does not match transform columns ", transform.cols());
  JointParameters result = transform.apply(parameters.pose);
  if (!parameters.offsets.empty()) {
    MOMENTUM_VALID_ARGUMENT(static_cast<int>(parameters.offsets.size()) == transform.rows(),
                            "joint offset size ", parameters.offsets.size(),
                            " does not match transform rows ", transform.rows());
    for (int i = 0; i < transform.rows(); ++i) {
      result[static_cast<size_t>(i)] += parameters.offsets[static_cast<size_t>(i)];
    }
  }
  return result;
}

JointParameters ParameterTransform::zero() const {
  MOMENTUM_VALID_ARGUMENT(static_cast<int>(offsets.size()) == transform.rows(),
                          "transform offset size does not match transform rows");
  return offsets;
}

JointParameters ParameterTransform::bindPose() const {
  return JointParameters(static_cast<size_t>(transform.rows()), Scalar(0));
}

}  // namespace Momentum
