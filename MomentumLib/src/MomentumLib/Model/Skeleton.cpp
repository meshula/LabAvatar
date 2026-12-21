#include <MomentumLib/Model/Skeleton.h>

#include <MomentumLib/Common/Checks.h>

#include <vector>

namespace Momentum {

void Skeleton::validate() const {
  for (size_t i = 0; i < joints.size(); ++i) {
    const int parent = joints[i].parent;
    if (parent == kInvalidJoint) {
      continue;
    }
    MOMENTUM_VALID_ARGUMENT(parent >= 0 && static_cast<size_t>(parent) < i,
                            "joint '", joints[i].name, "' parent index ", parent,
                            " must be earlier than child index ", i);
  }
}

int Skeleton::findJoint(std::string_view name) const {
  for (size_t i = 0; i < joints.size(); ++i) {
    if (joints[i].name == name) {
      return static_cast<int>(i);
    }
  }
  return kInvalidJoint;
}

int Skeleton::findJointOrThrow(std::string_view name) const {
  const int index = findJoint(name);
  MOMENTUM_VALID_ARGUMENT(index != kInvalidJoint, "joint '", name, "' not found");
  return index;
}

std::vector<std::string> Skeleton::jointNames() const {
  std::vector<std::string> names;
  names.reserve(joints.size());
  for (const Joint& joint : joints) {
    names.push_back(joint.name);
  }
  return names;
}

std::vector<int> Skeleton::childrenOf(int jointIndex, bool recursive) const {
  MOMENTUM_VALID_ARGUMENT(jointIndex >= 0 && static_cast<size_t>(jointIndex) < joints.size(),
                          "joint index out of range: ", jointIndex);
  std::vector<int> result;
  if (!recursive) {
    for (size_t i = 0; i < joints.size(); ++i) {
      if (joints[i].parent == jointIndex) {
        result.push_back(static_cast<int>(i));
      }
    }
    return result;
  }

  std::vector<int> frontier{jointIndex};
  while (!frontier.empty()) {
    const int current = frontier.back();
    frontier.pop_back();
    for (size_t i = 0; i < joints.size(); ++i) {
      if (joints[i].parent == current) {
        result.push_back(static_cast<int>(i));
        frontier.push_back(static_cast<int>(i));
      }
    }
  }
  return result;
}

bool Skeleton::isAncestor(int jointIndex, int ancestorIndex) const {
  if (jointIndex < 0 || static_cast<size_t>(jointIndex) >= joints.size()) return false;
  if (ancestorIndex < 0 || static_cast<size_t>(ancestorIndex) >= joints.size()) return false;
  if (jointIndex == ancestorIndex) return true;
  const int parent = joints[static_cast<size_t>(jointIndex)].parent;
  if (parent == kInvalidJoint) return false;
  return isAncestor(parent, ancestorIndex);
}

int Skeleton::commonAncestor(int jointA, int jointB) const {
  if (jointA < 0 || static_cast<size_t>(jointA) >= joints.size() ||
      jointB < 0 || static_cast<size_t>(jointB) >= joints.size()) {
    return kInvalidJoint;
  }
  std::vector<int> ancestorsA;
  int current = jointA;
  while (current != kInvalidJoint) {
    ancestorsA.push_back(current);
    current = joints[static_cast<size_t>(current)].parent;
  }
  current = jointB;
  while (current != kInvalidJoint) {
    for (int ancestor : ancestorsA) {
      if (ancestor == current) return current;
    }
    current = joints[static_cast<size_t>(current)].parent;
  }
  return kInvalidJoint;
}

}  // namespace Momentum
