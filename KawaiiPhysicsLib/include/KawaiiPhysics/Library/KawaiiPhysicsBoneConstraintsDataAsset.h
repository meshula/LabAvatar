#pragma once

#include <KawaiiPhysics/Library/KawaiiPhysicsBoneConstraintTypes.h>

#include <vector>

namespace KawaiiPhysics {

// Portable plain-data replacement for the upstream bone constraints DataAsset.
// Asset reflection/editor regex generation is outside the portable library.
struct BoneConstraintsData {
    std::vector<ModifyBoneConstraintData> boneConstraintsData;

    std::vector<ModifyBoneConstraint> generateBoneConstraints() const;
};

} // namespace KawaiiPhysics
