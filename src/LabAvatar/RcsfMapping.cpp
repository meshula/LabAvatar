#include <LabAvatar/RcsfMapping.h>

#include <string_view>

namespace LabAvatar {

namespace {

struct RcsfJointRecord {
  const char* canonical;
  const char* vrm;
  const char* momentum;
};

#include "RcsfMappingData.inc"

std::string_view viewOrEmpty(const char* value) {
  return value != nullptr ? std::string_view(value) : std::string_view();
}

std::string_view trimAsciiWhitespace(std::string_view value) {
  while (!value.empty() && (value.front() == ' ' || value.front() == '\t')) {
    value.remove_prefix(1);
  }
  while (!value.empty() && (value.back() == ' ' || value.back() == '\t')) {
    value.remove_suffix(1);
  }
  return value;
}

// Upstream Momentum.toml uses '/' for some grouped rows and ', ' for others
// (e.g. foot rows "l_subtalar, l_transversetarsal").
std::string_view nextMomentumToken(std::string_view& spec) {
  const std::size_t separator = spec.find_first_of("/,");
  std::string_view token =
      separator == std::string_view::npos ? spec : spec.substr(0, separator);
  token = trimAsciiWhitespace(token);
  if (separator == std::string_view::npos) {
    spec = {};
  } else {
    spec.remove_prefix(separator + 1);
  }
  return token;
}

}  // namespace

const RcsfMapping& RcsfMapping::instance() {
  static const RcsfMapping mapping;
  return mapping;
}

RcsfMapping::RcsfMapping() {
  joints_.reserve(kRcsfJointCount);
  for (std::size_t i = 0; i < kRcsfJointCount; ++i) {
    const RcsfJointRecord& record = kRcsfJointRecords[i];
    CanonicalJoint joint;
    joint.index = i;
    joint.canonicalName = viewOrEmpty(record.canonical);
    joint.vrmHumanoidName = viewOrEmpty(record.vrm);
    joint.momentumJointSpec = viewOrEmpty(record.momentum);
    if (joint.hasVrm()) ++vrmMappedCount_;
    if (joint.hasMomentum()) ++momentumMappedCount_;
    joints_.push_back(joint);
  }
}

int RcsfMapping::findCanonical(std::string_view canonicalNameValue) const {
  for (const CanonicalJoint& joint : joints_) {
    if (joint.canonicalName == canonicalNameValue) return static_cast<int>(joint.index);
  }
  return -1;
}

int RcsfMapping::findVrm(std::string_view vrmHumanoidNameValue) const {
  if (vrmHumanoidNameValue.empty()) return -1;
  for (const CanonicalJoint& joint : joints_) {
    if (joint.vrmHumanoidName == vrmHumanoidNameValue) return static_cast<int>(joint.index);
  }
  return -1;
}

int RcsfMapping::findMomentum(std::string_view momentumJointName) const {
  if (momentumJointName.empty()) return -1;
  for (const CanonicalJoint& joint : joints_) {
    if (!joint.hasMomentum()) continue;
    std::string_view spec = joint.momentumJointSpec;
    while (!spec.empty()) {
      const std::string_view token = nextMomentumToken(spec);
      if (!token.empty() && token == momentumJointName) return static_cast<int>(joint.index);
    }
  }
  return -1;
}

std::string_view RcsfMapping::canonicalName(std::size_t index) const {
  return index < joints_.size() ? joints_[index].canonicalName : std::string_view();
}

std::string_view RcsfMapping::vrmName(std::size_t index) const {
  return index < joints_.size() ? joints_[index].vrmHumanoidName : std::string_view();
}

std::string_view RcsfMapping::momentumSpec(std::size_t index) const {
  return index < joints_.size() ? joints_[index].momentumJointSpec : std::string_view();
}

std::vector<std::string_view> RcsfMapping::momentumNamesFor(std::size_t index) const {
  std::vector<std::string_view> names;
  if (index >= joints_.size()) return names;
  std::string_view spec = joints_[index].momentumJointSpec;
  while (!spec.empty()) {
    const std::string_view token = nextMomentumToken(spec);
    if (!token.empty()) names.push_back(token);
  }
  return names;
}

std::string_view RcsfMapping::sourceCommit() {
  return "e53d4adc86e0b47dc80506f9c23a18bf40808135";
}

}  // namespace LabAvatar
