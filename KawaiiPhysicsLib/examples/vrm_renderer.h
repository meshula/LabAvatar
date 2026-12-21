#pragma once

#include "vrm_character.h"

#include <KawaiiPhysics/Library/CoreTypes.h>

#include <cstdint>
#include <string>
#include <vector>

namespace demo {

// CPU-skinned character renderer for VrmCharacter using LabGL's compatibility
// draw path. Source geometry is compacted to triangle-referenced vertices and
// re-skinned from the current skeleton component transforms each update.
class VrmRenderer {
public:
    VrmRenderer() = default;
    ~VrmRenderer();

    VrmRenderer(const VrmRenderer&) = delete;
    VrmRenderer& operator=(const VrmRenderer&) = delete;

    bool init(const VrmCharacter& character, std::string& error);
    void shutdown();
    void updateSkinning(const std::vector<KawaiiPhysics::Transform>& componentTransforms);
    void draw() const;

    bool isReady() const { return ready_; }
    const VrmCharacter* character() const { return character_; }
    const KawaiiPhysics::Vec3& boundsMin() const { return boundsMin_; }
    const KawaiiPhysics::Vec3& boundsMax() const { return boundsMax_; }
    const KawaiiPhysics::Vec3& center() const { return center_; }
    double radius() const { return radius_; }
    size_t textureCount() const { return textures_.size(); }
    size_t texturedMaterialCount() const { return uploadedTextureCount_; }
    size_t skinnedVertexCount() const;

private:
    struct SkinnedVertex {
        KawaiiPhysics::Vec3 position{};
        KawaiiPhysics::Vec3 normal{};
        KawaiiPhysics::Vec2 uv{};
    };
    struct DrawSubmesh {
        std::vector<VrmVertex> sourceVertices;
        std::vector<uint32_t> indices;
        std::vector<SkinnedVertex> vertices;
        int32_t materialIndex = -1;
        int32_t skinIndex = -1;
        int32_t nodeIndex = -1;
    };
    struct SkinData {
        std::vector<int32_t> jointNodes;
        std::vector<Mat4f> inverseBinds;
    };
    struct GlTexture {
        uint32_t id = 0;
        int width = 0;
        int height = 0;
    };

    void skinVertices(const std::vector<KawaiiPhysics::Transform>& componentTransforms,
                      bool computeBounds);

    const VrmCharacter* character_ = nullptr;
    bool ready_ = false;
    std::vector<DrawSubmesh> submeshes_;
    std::vector<SkinData> skins_;
    std::vector<GlTexture> textures_;
    size_t uploadedTextureCount_ = 0;
    KawaiiPhysics::Vec3 boundsMin_{};
    KawaiiPhysics::Vec3 boundsMax_{};
    KawaiiPhysics::Vec3 center_{};
    double radius_ = 0.0;
};

} // namespace demo
