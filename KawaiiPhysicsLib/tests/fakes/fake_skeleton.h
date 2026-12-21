#pragma once

#include <KawaiiPhysics/Integration/Pose.h>
#include <KawaiiPhysics/Integration/Skeleton.h>

#include <string>
#include <vector>

namespace kawaii_test_fakes {

class FakeSkeleton : public KawaiiPhysics::SkeletonView {
public:
    std::vector<std::string> names;
    std::vector<KawaiiPhysics::BoneIndex> parents;
    std::vector<KawaiiPhysics::Transform> refLocal;

    KawaiiPhysics::BoneIndex addBone(const std::string& name, KawaiiPhysics::BoneIndex parent,
                                     const KawaiiPhysics::Vec3& localTranslation = KawaiiPhysics::Vec3::zero()) {
        const auto index = static_cast<KawaiiPhysics::BoneIndex>(names.size());
        names.push_back(name);
        parents.push_back(parent);
        KawaiiPhysics::Transform local;
        local.translation = localTranslation;
        refLocal.push_back(local);
        return index;
    }

    int boneCount() const override { return static_cast<int>(names.size()); }
    std::string_view boneName(KawaiiPhysics::BoneIndex bone) const override {
        return names[static_cast<std::size_t>(bone)];
    }
    KawaiiPhysics::BoneIndex parent(KawaiiPhysics::BoneIndex bone) const override {
        return parents[static_cast<std::size_t>(bone)];
    }
    KawaiiPhysics::Transform refPoseLocal(KawaiiPhysics::BoneIndex bone) const override {
        return refLocal[static_cast<std::size_t>(bone)];
    }
    KawaiiPhysics::BoneIndex findBone(std::string_view name) const override {
        for (std::size_t index = 0; index < names.size(); ++index) {
            if (names[index] == name) {
                return static_cast<KawaiiPhysics::BoneIndex>(index);
            }
        }
        return KawaiiPhysics::kInvalidBone;
    }
};

class FakePose : public KawaiiPhysics::PoseBuffer {
public:
    std::vector<KawaiiPhysics::Transform> local;
    std::vector<KawaiiPhysics::Transform> component;

    void resizeTo(const FakeSkeleton& skeleton) {
        local.assign(static_cast<std::size_t>(skeleton.boneCount()), KawaiiPhysics::Transform{});
        component.assign(static_cast<std::size_t>(skeleton.boneCount()), KawaiiPhysics::Transform{});
        std::vector<KawaiiPhysics::Transform> refs;
        // Compute simple ref component transforms directly.
        for (int index = 0; index < skeleton.boneCount(); ++index) {
            const auto bone = static_cast<KawaiiPhysics::BoneIndex>(index);
            const auto parent = skeleton.parent(bone);
            local[static_cast<std::size_t>(index)] = skeleton.refPoseLocal(bone);
            if (parent != KawaiiPhysics::kInvalidBone) {
                component[static_cast<std::size_t>(index)] =
                    component[static_cast<std::size_t>(parent)] * local[static_cast<std::size_t>(index)];
            } else {
                component[static_cast<std::size_t>(index)] = local[static_cast<std::size_t>(index)];
            }
        }
    }

    KawaiiPhysics::Transform getLocalSpace(KawaiiPhysics::BoneIndex bone) const override {
        return local[static_cast<std::size_t>(bone)];
    }
    void setLocalSpace(KawaiiPhysics::BoneIndex bone, const KawaiiPhysics::Transform& transform) override {
        local[static_cast<std::size_t>(bone)] = transform;
    }
    KawaiiPhysics::Transform getComponentSpace(KawaiiPhysics::BoneIndex bone) const override {
        return component[static_cast<std::size_t>(bone)];
    }
    void setComponentSpace(KawaiiPhysics::BoneIndex bone, const KawaiiPhysics::Transform& transform) override {
        component[static_cast<std::size_t>(bone)] = transform;
    }
    void setComponentTranslation(KawaiiPhysics::BoneIndex bone, const KawaiiPhysics::Vec3& translation) {
        component[static_cast<std::size_t>(bone)].translation = translation;
    }
};

} // namespace kawaii_test_fakes
