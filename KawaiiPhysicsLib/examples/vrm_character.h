#pragma once

#include <KawaiiPhysics/Library/CoreTypes.h>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace demo {

// Column-major 4x4 matrix in glTF convention.
struct Mat4f {
    float m[16] = {
        1, 0, 0, 0,
        0, 1, 0, 0,
        0, 0, 1, 0,
        0, 0, 0, 1,
    };
};

struct VrmVertex {
    KawaiiPhysics::Vec3 position{};
    KawaiiPhysics::Vec3 normal{};
    KawaiiPhysics::Vec2 uv{};
    std::array<int32_t, 4> joints{0, 0, 0, 0};
    std::array<float, 4> weights{1.0f, 0.0f, 0.0f, 0.0f};
};

struct VrmSubmesh {
    std::string name;
    std::string meshName;
    int32_t nodeIndex = -1;
    int32_t skinIndex = -1;
    int32_t materialIndex = -1;
    std::vector<uint32_t> indices;
    std::vector<VrmVertex> vertices;
};

struct VrmMaterial {
    std::string name;
    std::array<float, 4> baseColorFactor{1.0f, 1.0f, 1.0f, 1.0f};
    float metallicFactor = 1.0f;
    float roughnessFactor = 1.0f;
    int32_t baseColorTexture = -1;
    int32_t normalTexture = -1;
    int32_t emissiveTexture = -1;
    bool doubleSided = false;
    bool unlit = false;
    int32_t alphaMode = 0; // 0 opaque, 1 mask, 2 blend
};

struct VrmTexture {
    std::string name;
    std::string mimeType;
    std::vector<uint8_t> bytes; // encoded PNG/JPEG bytes from the VRM container
};

struct VrmBone {
    std::string name;
    int32_t nodeIndex = -1;
    int32_t parentBone = -1;
    KawaiiPhysics::Transform localRest{};
    KawaiiPhysics::Transform componentRest{}; // node world/rest transform
    bool isSkinJoint = false;
    std::string humanoidName;
};

struct VrmHumanoidBone {
    std::string boneName;
    int32_t nodeIndex = -1;
    int32_t boneIndex = -1;
};

struct VrmSkinJoint {
    int32_t nodeIndex = -1;
    Mat4f inverseBind{};
};

struct VrmSkin {
    std::vector<VrmSkinJoint> joints;
};

struct VrmCharacterSummary {
    std::string name;
    size_t submeshCount = 0;
    size_t vertexCount = 0;
    size_t triangleCount = 0;
    size_t materialCount = 0;
    size_t textureCount = 0;
    size_t boneCount = 0;
    size_t skinJointCount = 0;
    size_t humanoidCount = 0;
    size_t skirtBoneCount = 0;
};

// Loaded VRM character with geometry, materials/textures, skin weights,
// skeleton hierarchy and humanoid mapping. Raw glTF/VRM units and coordinate
// conventions are preserved so scene/physics adapters can convert explicitly.
struct VrmCharacter {
    std::string name;
    std::string sourcePath;
    std::vector<VrmSubmesh> submeshes;
    std::vector<VrmMaterial> materials;
    std::vector<VrmTexture> textures;
    std::vector<VrmBone> bones;
    std::vector<VrmHumanoidBone> humanoid;
    std::vector<VrmSkin> skins;
    KawaiiPhysics::Vec3 boundsMin{};
    KawaiiPhysics::Vec3 boundsMax{};

    bool load(const std::string& path, std::string& error);
    int32_t findBoneIndex(const std::string& boneName) const;
    int32_t findHumanoidNode(const std::string& humanoidName) const;
    VrmCharacterSummary summary() const;
};

} // namespace demo
