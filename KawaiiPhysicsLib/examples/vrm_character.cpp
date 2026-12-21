#include "vrm_character.h"

#include "cgltf/cgltf.h"
#include "cgltf_vrm/cgltf_vrm.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>

namespace demo {
namespace {

using KawaiiPhysics::Quat;
using KawaiiPhysics::Transform;
using KawaiiPhysics::Vec3;

Transform transformFromColumnMajor(const float m[16]) {
    const Vec3 c0{m[0], m[1], m[2]};
    const Vec3 c1{m[4], m[5], m[6]};
    const Vec3 c2{m[8], m[9], m[10]};

    const double sx = c0.length();
    const double sy = c1.length();
    const double sz = c2.length();
    double sign = 1.0;
    if (c0.cross(c1).dot(c2) < 0.0) {
        sign = -1.0;
    }

    Vec3 xAxis = sx > 1e-12 ? c0 / sx : Vec3{1.0, 0.0, 0.0};
    Vec3 yAxis = sy > 1e-12 ? c1 / sy : Vec3{0.0, 1.0, 0.0};
    Vec3 zAxis = sz > 1e-12 ? c2 / sz : Vec3{0.0, 0.0, 1.0};
    if (sign < 0.0) {
        // Flip the Z basis to make the rotation proper; negative Z scale
        // restores the original (reflected) column.
        zAxis = -zAxis;
    }

    const double r00 = xAxis.x;
    const double r10 = xAxis.y;
    const double r20 = xAxis.z;
    const double r01 = yAxis.x;
    const double r11 = yAxis.y;
    const double r21 = yAxis.z;
    const double r02 = zAxis.x;
    const double r12 = zAxis.y;
    const double r22 = zAxis.z;

    Quat q{};
    const double trace = r00 + r11 + r22;
    if (trace > 0.0) {
        const double s = std::sqrt(trace + 1.0) * 2.0;
        q.w = 0.25 * s;
        q.x = (r21 - r12) / s;
        q.y = (r02 - r20) / s;
        q.z = (r10 - r01) / s;
    } else if (r00 > r11 && r00 > r22) {
        const double s = std::sqrt(std::max(0.0, 1.0 + r00 - r11 - r22)) * 2.0;
        q.w = (r21 - r12) / s;
        q.x = 0.25 * s;
        q.y = (r01 + r10) / s;
        q.z = (r02 + r20) / s;
    } else if (r11 > r22) {
        const double s = std::sqrt(std::max(0.0, 1.0 + r11 - r00 - r22)) * 2.0;
        q.w = (r02 - r20) / s;
        q.x = (r01 + r10) / s;
        q.y = 0.25 * s;
        q.z = (r12 + r21) / s;
    } else {
        const double s = std::sqrt(std::max(0.0, 1.0 + r22 - r00 - r11)) * 2.0;
        q.w = (r10 - r01) / s;
        q.x = (r02 + r20) / s;
        q.y = (r12 + r21) / s;
        q.z = 0.25 * s;
    }
    q = q.normalized();

    Transform result;
    result.translation = {m[12], m[13], m[14]};
    result.rotation = q;
    result.scale = {sx, sy, sz * sign};
    return result;
}

Mat4f mat4FromFloat16(const float m[16]) {
    Mat4f result;
    for (int index = 0; index < 16; ++index) {
        result.m[index] = m[index];
    }
    return result;
}

int32_t findNodeIndex(const cgltf_data* data, const cgltf_node* node) {
    if (!node || !data) {
        return -1;
    }
    return static_cast<int32_t>(node - data->nodes);
}

int32_t findTextureIndex(const cgltf_data* data, const cgltf_texture_view& view) {
    if (!view.texture || !data || !data->textures) {
        return -1;
    }
    return static_cast<int32_t>(view.texture - data->textures);
}

std::string nodeName(const cgltf_node& node, size_t index) {
    if (node.name && *node.name) {
        return node.name;
    }
    return "node_" + std::to_string(index);
}

bool readFileBytes(const std::string& path, std::vector<uint8_t>& outBytes) {
    std::ifstream stream(path, std::ios::binary);
    if (!stream) {
        return false;
    }
    stream.seekg(0, std::ios::end);
    const std::streamoff size = stream.tellg();
    if (size <= 0) {
        return false;
    }
    stream.seekg(0, std::ios::beg);
    outBytes.resize(static_cast<size_t>(size));
    stream.read(reinterpret_cast<char*>(outBytes.data()), size);
    return stream.good() || stream.gcount() == size;
}

std::string directoryOf(const std::string& path) {
    const size_t slash = path.find_last_of("/\\");
    return slash == std::string::npos ? std::string() : path.substr(0, slash + 1);
}

const cgltf_attribute* findAttribute(const cgltf_primitive& primitive, cgltf_attribute_type type, int index = 0) {
    for (cgltf_size attrIndex = 0; attrIndex < primitive.attributes_count; ++attrIndex) {
        const cgltf_attribute& attribute = primitive.attributes[attrIndex];
        if (attribute.type == type && attribute.index == index) {
            return &attribute;
        }
    }
    return nullptr;
}

} // namespace

bool VrmCharacter::load(const std::string& path, std::string& error) {
    *this = VrmCharacter{};
    sourcePath = path;
    error.clear();

    cgltf_options options{};
    cgltf_data* data = nullptr;
    cgltf_result result = cgltf_parse_file(&options, path.c_str(), &data);
    if (result != cgltf_result_success || !data) {
        error = "cgltf_parse_file failed (" + std::to_string(static_cast<int>(result)) + ") for " + path;
        return false;
    }
    result = cgltf_load_buffers(&options, data, path.c_str());
    if (result != cgltf_result_success) {
        error = "cgltf_load_buffers failed (" + std::to_string(static_cast<int>(result)) + ") for " + path;
        cgltf_free(data);
        return false;
    }

    cgltf_vrm_data vrm{};
    const cgltf_result vrmResult = cgltf_vrm_parse_cgltf_data(&options, data, &vrm);
    const bool parsedVrm = (vrmResult == cgltf_result_success);
    const bool hasVrm = (parsedVrm && vrm.core.humanoid.human_bones_count > 0);
    if (hasVrm && vrm.core.meta.name && *vrm.core.meta.name) {
        name = vrm.core.meta.name;
    } else {
        const size_t slash = path.find_last_of("/\\");
        const size_t dot = path.find_last_of('.');
        name = path.substr(slash == std::string::npos ? 0 : slash + 1,
                           (dot == std::string::npos || dot < slash ? path.size() : dot) -
                               (slash == std::string::npos ? 0 : slash + 1));
        if (name.empty()) {
            name = "vrm_character";
        }
    }

    // --- Skeleton nodes / rest transforms -------------------------------------
    bones.reserve(data->nodes_count);
    for (cgltf_size index = 0; index < data->nodes_count; ++index) {
        const cgltf_node& node = data->nodes[index];
        VrmBone bone;
        bone.name = nodeName(node, index);
        bone.nodeIndex = static_cast<int32_t>(index);
        float localMatrix[16];
        cgltf_node_transform_local(&node, localMatrix);
        bone.localRest = transformFromColumnMajor(localMatrix);
        float worldMatrix[16];
        cgltf_node_transform_world(&node, worldMatrix);
        bone.componentRest = transformFromColumnMajor(worldMatrix);
        bones.push_back(bone);
    }
    // Parent links via children lists.
    for (cgltf_size index = 0; index < data->nodes_count; ++index) {
        const cgltf_node& node = data->nodes[index];
        for (cgltf_size childIndex = 0; childIndex < node.children_count; ++childIndex) {
            const cgltf_node* child = node.children[childIndex];
            const int32_t childBone = findNodeIndex(data, child);
            if (childBone >= 0 && static_cast<size_t>(childBone) < bones.size()) {
                bones[static_cast<size_t>(childBone)].parentBone = static_cast<int32_t>(index);
            }
        }
    }

    // --- Skins ----------------------------------------------------------------
    skins.reserve(data->skins_count);
    for (cgltf_size skinIndex = 0; skinIndex < data->skins_count; ++skinIndex) {
        const cgltf_skin& sourceSkin = data->skins[skinIndex];
        VrmSkin skin;
        skin.joints.reserve(sourceSkin.joints_count);
        for (cgltf_size jointIndex = 0; jointIndex < sourceSkin.joints_count; ++jointIndex) {
            const cgltf_node* jointNode = sourceSkin.joints[jointIndex];
            VrmSkinJoint joint;
            joint.nodeIndex = findNodeIndex(data, jointNode);
            if (sourceSkin.inverse_bind_matrices && jointIndex < sourceSkin.inverse_bind_matrices->count) {
                float matrix[16];
                if (cgltf_accessor_read_float(sourceSkin.inverse_bind_matrices, jointIndex, matrix, 16)) {
                    joint.inverseBind = mat4FromFloat16(matrix);
                }
            }
            skin.joints.push_back(joint);
            if (joint.nodeIndex >= 0 && static_cast<size_t>(joint.nodeIndex) < bones.size()) {
                bones[static_cast<size_t>(joint.nodeIndex)].isSkinJoint = true;
            }
        }
        skins.push_back(std::move(skin));
    }

    // --- Humanoid map ---------------------------------------------------------
    if (hasVrm) {
        humanoid.reserve(vrm.core.humanoid.human_bones_count);
        for (cgltf_size index = 0; index < vrm.core.humanoid.human_bones_count; ++index) {
            const cgltf_vrm_humanoid_bone& sourceBone = vrm.core.humanoid.human_bones[index];
            VrmHumanoidBone bone;
            bone.boneName = sourceBone.name ? sourceBone.name : "";
            bone.nodeIndex = findNodeIndex(data, sourceBone.node);
            bone.boneIndex = bone.nodeIndex;
            if (bone.nodeIndex >= 0 && static_cast<size_t>(bone.nodeIndex) < bones.size()) {
                bones[static_cast<size_t>(bone.nodeIndex)].humanoidName = bone.boneName;
            }
            humanoid.push_back(std::move(bone));
        }
    }

    // --- Textures (embedded bytes or external URI files) ----------------------
    textures.reserve(data->textures_count);
    const std::string baseDir = directoryOf(path);
    for (cgltf_size textureIndex = 0; textureIndex < data->textures_count; ++textureIndex) {
        const cgltf_texture& sourceTexture = data->textures[textureIndex];
        VrmTexture texture;
        if (sourceTexture.image) {
            const cgltf_image& image = *sourceTexture.image;
            texture.name = image.name && *image.name ? image.name : ("texture_" + std::to_string(textureIndex));
            texture.mimeType = image.mime_type ? image.mime_type : "";
            if (image.buffer_view && image.buffer_view->buffer && image.buffer_view->buffer->data) {
                const auto* base = static_cast<const uint8_t*>(image.buffer_view->buffer->data) +
                                   image.buffer_view->offset;
                texture.bytes.assign(base, base + image.buffer_view->size);
            } else if (image.uri && *image.uri) {
                readFileBytes(baseDir + image.uri, texture.bytes);
            }
        } else {
            texture.name = "texture_" + std::to_string(textureIndex);
        }
        textures.push_back(std::move(texture));
    }

    // --- Materials ------------------------------------------------------------
    materials.reserve(data->materials_count);
    for (cgltf_size materialIndex = 0; materialIndex < data->materials_count; ++materialIndex) {
        const cgltf_material& source = data->materials[materialIndex];
        VrmMaterial material;
        material.name = source.name && *source.name ? source.name : ("material_" + std::to_string(materialIndex));
        if (source.has_pbr_metallic_roughness) {
            const cgltf_pbr_metallic_roughness& pbr = source.pbr_metallic_roughness;
            for (int channel = 0; channel < 4; ++channel) {
                material.baseColorFactor[static_cast<size_t>(channel)] = pbr.base_color_factor[channel];
            }
            material.metallicFactor = pbr.metallic_factor;
            material.roughnessFactor = pbr.roughness_factor;
            material.baseColorTexture = findTextureIndex(data, pbr.base_color_texture);
        }
        material.normalTexture = findTextureIndex(data, source.normal_texture);
        material.emissiveTexture = findTextureIndex(data, source.emissive_texture);
        material.doubleSided = source.double_sided != 0;
        material.unlit = source.unlit != 0;
        material.alphaMode = static_cast<int32_t>(source.alpha_mode);
        materials.push_back(std::move(material));
    }

    // --- Mesh primitives with vertices/skin weights ----------------------------
    boundsMin = {std::numeric_limits<double>::max(), std::numeric_limits<double>::max(), std::numeric_limits<double>::max()};
    boundsMax = {std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest()};
    bool hasBounds = false;

    for (cgltf_size nodeIndex = 0; nodeIndex < data->nodes_count; ++nodeIndex) {
        const cgltf_node& node = data->nodes[nodeIndex];
        if (!node.mesh) {
            continue;
        }
        int32_t submeshSkinIndex = -1;
        if (node.skin && data->skins &&
            node.skin >= data->skins && node.skin < data->skins + data->skins_count) {
            submeshSkinIndex = static_cast<int32_t>(node.skin - data->skins);
        }
        for (cgltf_size primitiveIndex = 0; primitiveIndex < node.mesh->primitives_count; ++primitiveIndex) {
            const cgltf_primitive& primitive = node.mesh->primitives[primitiveIndex];
            if (primitive.type != cgltf_primitive_type_triangles) {
                continue;
            }
            const cgltf_attribute* positionAttribute = findAttribute(primitive, cgltf_attribute_type_position);
            if (!positionAttribute || !positionAttribute->data) {
                continue;
            }
            const cgltf_accessor* positionAccessor = positionAttribute->data;
            const cgltf_size vertexCount = positionAccessor->count;
            if (vertexCount == 0) {
                continue;
            }

            VrmSubmesh submesh;
            submesh.meshName = node.mesh->name && *node.mesh->name ? node.mesh->name : "mesh";
            submesh.name = nodeName(node, nodeIndex) + "/" + submesh.meshName + "/" +
                           std::to_string(primitiveIndex);
            submesh.nodeIndex = static_cast<int32_t>(nodeIndex);
            submesh.skinIndex = submeshSkinIndex;
            submesh.materialIndex = primitive.material && data->materials
                                        ? static_cast<int32_t>(primitive.material - data->materials)
                                        : -1;
            submesh.vertices.resize(static_cast<size_t>(vertexCount));

            const cgltf_accessor* normalAccessor = nullptr;
            const cgltf_accessor* uvAccessor = nullptr;
            const cgltf_accessor* jointsAccessor = nullptr;
            const cgltf_accessor* weightsAccessor = nullptr;
            if (const cgltf_attribute* attr = findAttribute(primitive, cgltf_attribute_type_normal)) {
                normalAccessor = attr->data;
            }
            if (const cgltf_attribute* attr = findAttribute(primitive, cgltf_attribute_type_texcoord, 0)) {
                uvAccessor = attr->data;
            }
            if (const cgltf_attribute* attr = findAttribute(primitive, cgltf_attribute_type_joints, 0)) {
                jointsAccessor = attr->data;
            }
            if (const cgltf_attribute* attr = findAttribute(primitive, cgltf_attribute_type_weights, 0)) {
                weightsAccessor = attr->data;
            }

            for (cgltf_size vertexIndex = 0; vertexIndex < vertexCount; ++vertexIndex) {
                VrmVertex& vertex = submesh.vertices[static_cast<size_t>(vertexIndex)];
                float position[3] = {0.0f, 0.0f, 0.0f};
                if (cgltf_accessor_read_float(positionAccessor, vertexIndex, position, 3)) {
                    vertex.position = {position[0], position[1], position[2]};
                    boundsMin.x = std::min(boundsMin.x, vertex.position.x);
                    boundsMin.y = std::min(boundsMin.y, vertex.position.y);
                    boundsMin.z = std::min(boundsMin.z, vertex.position.z);
                    boundsMax.x = std::max(boundsMax.x, vertex.position.x);
                    boundsMax.y = std::max(boundsMax.y, vertex.position.y);
                    boundsMax.z = std::max(boundsMax.z, vertex.position.z);
                    hasBounds = true;
                }
                if (normalAccessor && vertexIndex < normalAccessor->count) {
                    float normal[3] = {0.0f, 0.0f, 1.0f};
                    if (cgltf_accessor_read_float(normalAccessor, vertexIndex, normal, 3)) {
                        vertex.normal = {normal[0], normal[1], normal[2]};
                    }
                }
                if (uvAccessor && vertexIndex < uvAccessor->count) {
                    float uv[2] = {0.0f, 0.0f};
                    if (cgltf_accessor_read_float(uvAccessor, vertexIndex, uv, 2)) {
                        vertex.uv = {uv[0], uv[1]};
                    }
                }
                if (jointsAccessor && vertexIndex < jointsAccessor->count) {
                    cgltf_uint joints[4] = {0, 0, 0, 0};
                    if (cgltf_accessor_read_uint(jointsAccessor, vertexIndex, joints, 4)) {
                        for (int channel = 0; channel < 4; ++channel) {
                            vertex.joints[static_cast<size_t>(channel)] = static_cast<int32_t>(joints[channel]);
                        }
                    }
                }
                if (weightsAccessor && vertexIndex < weightsAccessor->count) {
                    float weights[4] = {1.0f, 0.0f, 0.0f, 0.0f};
                    if (cgltf_accessor_read_float(weightsAccessor, vertexIndex, weights, 4)) {
                        double sum = 0.0;
                        for (int channel = 0; channel < 4; ++channel) {
                            vertex.weights[static_cast<size_t>(channel)] = weights[channel];
                            sum += weights[channel];
                        }
                        if (sum > 1e-6) {
                            for (int channel = 0; channel < 4; ++channel) {
                                vertex.weights[static_cast<size_t>(channel)] =
                                    static_cast<float>(weights[channel] / sum);
                            }
                        }
                    }
                }
            }

            if (primitive.indices) {
                const cgltf_size indexCount = primitive.indices->count;
                submesh.indices.reserve(static_cast<size_t>(indexCount));
                for (cgltf_size index = 0; index < indexCount; ++index) {
                    const cgltf_size value = cgltf_accessor_read_index(primitive.indices, index);
                    if (value < vertexCount) {
                        submesh.indices.push_back(static_cast<uint32_t>(value));
                    }
                }
            } else {
                submesh.indices.reserve(static_cast<size_t>(vertexCount));
                for (cgltf_size index = 0; index < vertexCount; ++index) {
                    submesh.indices.push_back(static_cast<uint32_t>(index));
                }
            }
            submeshes.push_back(std::move(submesh));
        }
    }

    if (!hasBounds) {
        boundsMin = Vec3::zero();
        boundsMax = Vec3::zero();
    }

    if (parsedVrm) {
        cgltf_vrm_free(&vrm);
    }
    cgltf_free(data);
    return true;
}

int32_t VrmCharacter::findBoneIndex(const std::string& boneName) const {
    for (size_t index = 0; index < bones.size(); ++index) {
        if (bones[index].name == boneName) {
            return static_cast<int32_t>(index);
        }
    }
    return -1;
}

int32_t VrmCharacter::findHumanoidNode(const std::string& humanoidName) const {
    for (const VrmHumanoidBone& bone : humanoid) {
        if (bone.boneName == humanoidName) {
            return bone.nodeIndex;
        }
    }
    return -1;
}

VrmCharacterSummary VrmCharacter::summary() const {
    VrmCharacterSummary summary;
    summary.name = name;
    summary.submeshCount = submeshes.size();
    for (const VrmSubmesh& submesh : submeshes) {
        summary.vertexCount += submesh.vertices.size();
        summary.triangleCount += submesh.indices.size() / 3;
    }
    summary.materialCount = materials.size();
    summary.textureCount = textures.size();
    summary.boneCount = bones.size();
    summary.humanoidCount = humanoid.size();
    if (!skins.empty()) {
        summary.skinJointCount = skins.front().joints.size();
    }
    for (const VrmBone& bone : bones) {
        if (bone.name.find("Skirt") != std::string::npos || bone.name.find("skirt") != std::string::npos) {
            ++summary.skirtBoneCount;
        }
    }
    return summary;
}

} // namespace demo
