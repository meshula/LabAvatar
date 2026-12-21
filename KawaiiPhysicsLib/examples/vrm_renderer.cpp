#include "vrm_renderer.h"

#include <labgl/labgl_dispatch.h>
#include <labgl/labgl_redefine.h>

#define STB_IMAGE_IMPLEMENTATION
#include <stb_image.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

namespace demo {
namespace {

using KawaiiPhysics::Quat;
using KawaiiPhysics::Transform;
using KawaiiPhysics::Vec2;
using KawaiiPhysics::Vec3;

Mat4f mat4FromTransform(const Transform& transform) {
    const Quat q = transform.rotation.normalized();
    const double x = q.x;
    const double y = q.y;
    const double z = q.z;
    const double w = q.w;
    const double xx = x * x;
    const double yy = y * y;
    const double zz = z * z;
    const double xy = x * y;
    const double xz = x * z;
    const double yz = y * z;
    const double wx = w * x;
    const double wy = w * y;
    const double wz = w * z;

    Mat4f matrix;
    matrix.m[0] = static_cast<float>((1.0 - 2.0 * (yy + zz)) * transform.scale.x);
    matrix.m[1] = static_cast<float>((2.0 * (xy + wz)) * transform.scale.x);
    matrix.m[2] = static_cast<float>((2.0 * (xz - wy)) * transform.scale.x);
    matrix.m[3] = 0.0f;
    matrix.m[4] = static_cast<float>((2.0 * (xy - wz)) * transform.scale.y);
    matrix.m[5] = static_cast<float>((1.0 - 2.0 * (xx + zz)) * transform.scale.y);
    matrix.m[6] = static_cast<float>((2.0 * (yz + wx)) * transform.scale.y);
    matrix.m[7] = 0.0f;
    matrix.m[8] = static_cast<float>((2.0 * (xz + wy)) * transform.scale.z);
    matrix.m[9] = static_cast<float>((2.0 * (yz - wx)) * transform.scale.z);
    matrix.m[10] = static_cast<float>((1.0 - 2.0 * (xx + yy)) * transform.scale.z);
    matrix.m[11] = 0.0f;
    matrix.m[12] = static_cast<float>(transform.translation.x);
    matrix.m[13] = static_cast<float>(transform.translation.y);
    matrix.m[14] = static_cast<float>(transform.translation.z);
    matrix.m[15] = 1.0f;
    return matrix;
}

// Column-major matrix multiply: out = a * b.
Mat4f multiply(const Mat4f& a, const Mat4f& b) {
    Mat4f out;
    for (int col = 0; col < 4; ++col) {
        for (int row = 0; row < 4; ++row) {
            float value = 0.0f;
            for (int k = 0; k < 4; ++k) {
                value += a.m[k * 4 + row] * b.m[col * 4 + k];
            }
            out.m[col * 4 + row] = value;
        }
    }
    return out;
}

Vec3 transformPoint(const Mat4f& matrix, const Vec3& point) {
    const double x = matrix.m[0] * point.x + matrix.m[4] * point.y + matrix.m[8] * point.z + matrix.m[12];
    const double y = matrix.m[1] * point.x + matrix.m[5] * point.y + matrix.m[9] * point.z + matrix.m[13];
    const double z = matrix.m[2] * point.x + matrix.m[6] * point.y + matrix.m[10] * point.z + matrix.m[14];
    const double w = matrix.m[3] * point.x + matrix.m[7] * point.y + matrix.m[11] * point.z + matrix.m[15];
    if (std::fabs(w) > 1e-12 && std::fabs(w - 1.0) > 1e-6) {
        return {x / w, y / w, z / w};
    }
    return {x, y, z};
}

Vec3 transformDirection(const Mat4f& matrix, const Vec3& direction) {
    return {
        matrix.m[0] * direction.x + matrix.m[4] * direction.y + matrix.m[8] * direction.z,
        matrix.m[1] * direction.x + matrix.m[5] * direction.y + matrix.m[9] * direction.z,
        matrix.m[2] * direction.x + matrix.m[6] * direction.y + matrix.m[10] * direction.z,
    };
}

} // namespace

VrmRenderer::~VrmRenderer() {
    shutdown();
}

bool VrmRenderer::init(const VrmCharacter& character, std::string& error) {
    shutdown();
    error.clear();
    if (character.submeshes.empty() || character.bones.empty()) {
        error = "character has no geometry or bones";
        return false;
    }
    character_ = &character;

    // Retain inverse-bind matrices and joint node indices so skinning matrices
    // can be rebuilt from the live pose on every update.
    skins_.resize(character.skins.size());
    for (size_t skinIndex = 0; skinIndex < character.skins.size(); ++skinIndex) {
        const VrmSkin& sourceSkin = character.skins[skinIndex];
        SkinData& skin = skins_[skinIndex];
        skin.jointNodes.reserve(sourceSkin.joints.size());
        skin.inverseBinds.reserve(sourceSkin.joints.size());
        for (const VrmSkinJoint& joint : sourceSkin.joints) {
            skin.jointNodes.push_back(joint.nodeIndex);
            skin.inverseBinds.push_back(joint.inverseBind);
        }
    }

    // Compact each submesh to only the vertices referenced by triangles; the
    // hair-heavy VRoid asset has far more source vertices than indexed ones.
    submeshes_.reserve(character.submeshes.size());
    for (const VrmSubmesh& source : character.submeshes) {
        DrawSubmesh target;
        target.materialIndex = source.materialIndex;
        target.skinIndex = source.skinIndex;
        target.nodeIndex = source.nodeIndex;
        std::vector<int32_t> remap(source.vertices.size(), -1);
        target.indices.reserve(source.indices.size());
        for (const uint32_t sourceIndex : source.indices) {
            if (static_cast<size_t>(sourceIndex) >= source.vertices.size()) {
                continue;
            }
            int32_t& mapped = remap[static_cast<size_t>(sourceIndex)];
            if (mapped < 0) {
                mapped = static_cast<int32_t>(target.sourceVertices.size());
                target.sourceVertices.push_back(source.vertices[static_cast<size_t>(sourceIndex)]);
            }
            target.indices.push_back(static_cast<uint32_t>(mapped));
        }
        target.vertices.resize(target.sourceVertices.size());
        submeshes_.push_back(std::move(target));
    }

    // Initial rest-pose skinning establishes the camera-fit bounds.
    std::vector<Transform> restComponents;
    restComponents.reserve(character.bones.size());
    for (const VrmBone& bone : character.bones) {
        restComponents.push_back(bone.componentRest);
    }
    skinVertices(restComponents, true);

    // Decode embedded texture bytes and upload them to LabGL.
    textures_.resize(character.textures.size());
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    for (size_t index = 0; index < character.textures.size(); ++index) {
        const VrmTexture& sourceTexture = character.textures[index];
        if (sourceTexture.bytes.empty()) {
            continue;
        }
        int width = 0;
        int height = 0;
        int channels = 0;
        unsigned char* pixels = stbi_load_from_memory(
            sourceTexture.bytes.data(), static_cast<int>(sourceTexture.bytes.size()),
            &width, &height, &channels, 4);
        if (!pixels || width <= 0 || height <= 0) {
            if (pixels) {
                stbi_image_free(pixels);
            }
            continue;
        }
        GLuint textureId = 0;
        glGenTextures(1, &textureId);
        glBindTexture(GL_TEXTURE_2D, textureId);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, pixels);
        glBindTexture(GL_TEXTURE_2D, 0);
        stbi_image_free(pixels);
        textures_[index].id = textureId;
        textures_[index].width = width;
        textures_[index].height = height;
        ++uploadedTextureCount_;
    }
    if (uploadedTextureCount_ == 0) {
        std::fprintf(stderr, "kawaii_demo: VRM textures could not be decoded/uploaded; using material colors\n");
    }

    ready_ = true;
    return true;
}

void VrmRenderer::shutdown() {
    for (GlTexture& texture : textures_) {
        if (texture.id != 0) {
            GLuint id = texture.id;
            glDeleteTextures(1, &id);
            texture.id = 0;
        }
    }
    textures_.clear();
    submeshes_.clear();
    skins_.clear();
    uploadedTextureCount_ = 0;
    character_ = nullptr;
    ready_ = false;
}

size_t VrmRenderer::skinnedVertexCount() const {
    size_t count = 0;
    for (const DrawSubmesh& submesh : submeshes_) {
        count += submesh.vertices.size();
    }
    return count;
}

void VrmRenderer::updateSkinning(const std::vector<Transform>& componentTransforms) {
    if (!ready_ || !character_) {
        return;
    }
    skinVertices(componentTransforms, false);
}

void VrmRenderer::skinVertices(const std::vector<Transform>& componentTransforms, bool computeBounds) {
    if (!character_) {
        return;
    }

    // Build per-skin skinning matrices: joint world/component * inverse bind.
    std::vector<std::vector<Mat4f>> skinMatrices(skins_.size());
    for (size_t skinIndex = 0; skinIndex < skins_.size(); ++skinIndex) {
        const SkinData& skin = skins_[skinIndex];
        auto& matrices = skinMatrices[skinIndex];
        matrices.resize(skin.jointNodes.size());
        for (size_t jointIndex = 0; jointIndex < skin.jointNodes.size(); ++jointIndex) {
            const int32_t nodeIndex = skin.jointNodes[jointIndex];
            Mat4f jointWorld;
            if (nodeIndex >= 0 && static_cast<size_t>(nodeIndex) < componentTransforms.size()) {
                jointWorld = mat4FromTransform(componentTransforms[static_cast<size_t>(nodeIndex)]);
            }
            matrices[jointIndex] = multiply(jointWorld, skin.inverseBinds[jointIndex]);
        }
    }

    bool hasBounds = false;
    if (computeBounds) {
        boundsMin_ = {std::numeric_limits<double>::max(), std::numeric_limits<double>::max(),
                      std::numeric_limits<double>::max()};
        boundsMax_ = {std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest(),
                      std::numeric_limits<double>::lowest()};
    }

    for (DrawSubmesh& submesh : submeshes_) {
        const bool hasSkin = submesh.skinIndex >= 0 &&
                             static_cast<size_t>(submesh.skinIndex) < skinMatrices.size();
        Mat4f nodeWorld;
        bool hasNodeWorld = false;
        if (submesh.nodeIndex >= 0 &&
            static_cast<size_t>(submesh.nodeIndex) < componentTransforms.size()) {
            nodeWorld = mat4FromTransform(componentTransforms[static_cast<size_t>(submesh.nodeIndex)]);
            hasNodeWorld = true;
        }
        const auto* matrices = hasSkin ? &skinMatrices[static_cast<size_t>(submesh.skinIndex)] : nullptr;

        for (size_t vertexIndex = 0; vertexIndex < submesh.sourceVertices.size(); ++vertexIndex) {
            const VrmVertex& sourceVertex = submesh.sourceVertices[vertexIndex];
            Vec3 position = sourceVertex.position;
            Vec3 normal = sourceVertex.normal;
            if (matrices) {
                Vec3 skinnedPosition{};
                Vec3 skinnedNormal{};
                double weightSum = 0.0;
                for (int channel = 0; channel < 4; ++channel) {
                    const float weight = sourceVertex.weights[static_cast<size_t>(channel)];
                    const int32_t jointIndex = sourceVertex.joints[static_cast<size_t>(channel)];
                    if (weight <= 0.0f || jointIndex < 0 ||
                        static_cast<size_t>(jointIndex) >= matrices->size()) {
                        continue;
                    }
                    const Mat4f& matrix = (*matrices)[static_cast<size_t>(jointIndex)];
                    skinnedPosition += transformPoint(matrix, sourceVertex.position) *
                                       static_cast<double>(weight);
                    skinnedNormal += transformDirection(matrix, sourceVertex.normal) *
                                     static_cast<double>(weight);
                    weightSum += weight;
                }
                if (weightSum > 1e-6) {
                    position = skinnedPosition / weightSum;
                    normal = skinnedNormal.safeNormalized(sourceVertex.normal);
                } else if (hasNodeWorld) {
                    position = transformPoint(nodeWorld, sourceVertex.position);
                    normal = transformDirection(nodeWorld, sourceVertex.normal)
                                 .safeNormalized(sourceVertex.normal);
                }
            } else if (hasNodeWorld) {
                position = transformPoint(nodeWorld, sourceVertex.position);
                normal = transformDirection(nodeWorld, sourceVertex.normal)
                             .safeNormalized(sourceVertex.normal);
            }

            SkinnedVertex& out = submesh.vertices[vertexIndex];
            out.position = position;
            out.normal = normal;
            out.uv = sourceVertex.uv;
            if (computeBounds) {
                boundsMin_.x = std::min(boundsMin_.x, position.x);
                boundsMin_.y = std::min(boundsMin_.y, position.y);
                boundsMin_.z = std::min(boundsMin_.z, position.z);
                boundsMax_.x = std::max(boundsMax_.x, position.x);
                boundsMax_.y = std::max(boundsMax_.y, position.y);
                boundsMax_.z = std::max(boundsMax_.z, position.z);
                hasBounds = true;
            }
        }
    }

    if (computeBounds) {
        if (!hasBounds) {
            boundsMin_ = Vec3::zero();
            boundsMax_ = Vec3::zero();
        }
        center_ = (boundsMin_ + boundsMax_) * 0.5;
        radius_ = (boundsMax_ - boundsMin_).length() * 0.5;
        if (radius_ <= 1e-6) {
            radius_ = 1.0;
        }
    }
}

void VrmRenderer::draw() const {
    if (!ready_ || !character_) {
        return;
    }

    glDisable(GL_LIGHTING);
    glDisable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);

    for (const DrawSubmesh& submesh : submeshes_) {
        if (submesh.indices.empty() || submesh.vertices.empty()) {
            continue;
        }
        const VrmMaterial* material = nullptr;
        if (submesh.materialIndex >= 0 &&
            static_cast<size_t>(submesh.materialIndex) < character_->materials.size()) {
            material = &character_->materials[static_cast<size_t>(submesh.materialIndex)];
        }

        GLuint textureId = 0;
        if (material && material->baseColorTexture >= 0 &&
            static_cast<size_t>(material->baseColorTexture) < textures_.size()) {
            textureId = textures_[static_cast<size_t>(material->baseColorTexture)].id;
        }
        if (textureId != 0) {
            glEnable(GL_TEXTURE_2D);
            glBindTexture(GL_TEXTURE_2D, textureId);
        } else {
            glDisable(GL_TEXTURE_2D);
        }

        if (material) {
            glColor4f(material->baseColorFactor[0], material->baseColorFactor[1],
                      material->baseColorFactor[2], material->baseColorFactor[3]);
            if (material->alphaMode == 1) {
                glEnable(GL_ALPHA_TEST);
                glAlphaFunc(GL_GREATER, 0.5f);
            } else {
                glDisable(GL_ALPHA_TEST);
            }
            if (material->alphaMode == 2) {
                glEnable(GL_BLEND);
                glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            } else {
                glDisable(GL_BLEND);
            }
        } else {
            glColor4f(0.8f, 0.8f, 0.8f, 1.0f);
            glDisable(GL_ALPHA_TEST);
            glDisable(GL_BLEND);
        }

        glBegin(GL_TRIANGLES);
        for (const uint32_t index : submesh.indices) {
            if (static_cast<size_t>(index) >= submesh.vertices.size()) {
                continue;
            }
            const SkinnedVertex& vertex = submesh.vertices[static_cast<size_t>(index)];
            if (textureId != 0) {
                glTexCoord2f(static_cast<float>(vertex.uv.x),
                             static_cast<float>(1.0 - vertex.uv.y));
            }
            glNormal3f(static_cast<float>(vertex.normal.x), static_cast<float>(vertex.normal.y),
                       static_cast<float>(vertex.normal.z));
            glVertex3f(static_cast<float>(vertex.position.x), static_cast<float>(vertex.position.y),
                       static_cast<float>(vertex.position.z));
        }
        glEnd();
    }

    glBindTexture(GL_TEXTURE_2D, 0);
    glDisable(GL_TEXTURE_2D);
    glDisable(GL_ALPHA_TEST);
    glDisable(GL_BLEND);
}

} // namespace demo
