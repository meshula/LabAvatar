#include <LabAvatar/VrmSpring.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <string_view>
#include <utility>

namespace LabAvatar {

namespace {

struct JsonValue {
  enum class Type { Null, Bool, Number, String, Array, Object };
  Type type = Type::Null;
  bool boolean = false;
  double number = 0.0;
  std::string string;
  std::vector<JsonValue> array;
  std::vector<std::pair<std::string, JsonValue>> object;

  const JsonValue* find(std::string_view key) const {
    if (type != Type::Object) return nullptr;
    for (const auto& entry : object) {
      if (entry.first == key) return &entry.second;
    }
    return nullptr;
  }
  const JsonValue* at(size_t index) const {
    return type == Type::Array && index < array.size() ? &array[index] : nullptr;
  }
  const JsonValue* member(std::string_view key) const { return find(key); }
  double numberOr(std::string_view key, double fallback) const {
    const JsonValue* v = find(key);
    return v && v->type == Type::Number ? v->number : fallback;
  }
  std::string stringOr(std::string_view key, const std::string& fallback = {}) const {
    const JsonValue* v = find(key);
    return v && v->type == Type::String ? v->string : fallback;
  }
};

class JsonParser {
 public:
  explicit JsonParser(std::string_view text) : text_(text) {}

  bool parse(JsonValue& out) {
    skipWhitespace();
    if (!parseValue(out, 0)) return false;
    skipWhitespace();
    return pos_ == text_.size();
  }

 private:
  std::string_view text_;
  size_t pos_ = 0;
  static constexpr int kMaxDepth = 256;

  void skipWhitespace() {
    while (pos_ < text_.size()) {
      const char c = text_[pos_];
      if (c == ' ' || c == '\t' || c == '\n' || c == '\r') ++pos_;
      else break;
    }
  }
  bool consume(char expected) {
    skipWhitespace();
    if (pos_ < text_.size() && text_[pos_] == expected) {
      ++pos_;
      return true;
    }
    return false;
  }
  bool parseValue(JsonValue& out, int depth) {
    if (depth > kMaxDepth) return false;
    skipWhitespace();
    if (pos_ >= text_.size()) return false;
    const char c = text_[pos_];
    if (c == '{') return parseObject(out, depth);
    if (c == '[') return parseArray(out, depth);
    if (c == '"') {
      out.type = JsonValue::Type::String;
      return parseString(out.string);
    }
    if (c == 't' && text_.substr(pos_, 4) == "true") {
      pos_ += 4;
      out.type = JsonValue::Type::Bool;
      out.boolean = true;
      return true;
    }
    if (c == 'f' && text_.substr(pos_, 5) == "false") {
      pos_ += 5;
      out.type = JsonValue::Type::Bool;
      out.boolean = false;
      return true;
    }
    if (c == 'n' && text_.substr(pos_, 4) == "null") {
      pos_ += 4;
      out.type = JsonValue::Type::Null;
      return true;
    }
    if (c == '-' || (c >= '0' && c <= '9')) return parseNumber(out);
    return false;
  }
  bool parseNumber(JsonValue& out) {
    const size_t start = pos_;
    if (pos_ < text_.size() && text_[pos_] == '-') ++pos_;
    while (pos_ < text_.size() && text_[pos_] >= '0' && text_[pos_] <= '9') ++pos_;
    if (pos_ < text_.size() && text_[pos_] == '.') {
      ++pos_;
      while (pos_ < text_.size() && text_[pos_] >= '0' && text_[pos_] <= '9') ++pos_;
    }
    if (pos_ < text_.size() && (text_[pos_] == 'e' || text_[pos_] == 'E')) {
      ++pos_;
      if (pos_ < text_.size() && (text_[pos_] == '+' || text_[pos_] == '-')) ++pos_;
      while (pos_ < text_.size() && text_[pos_] >= '0' && text_[pos_] <= '9') ++pos_;
    }
    if (pos_ == start) return false;
    const std::string token(text_.substr(start, pos_ - start));
    char* end = nullptr;
    const double value = std::strtod(token.c_str(), &end);
    if (end == token.c_str() || *end != '\0' || !std::isfinite(value)) return false;
    out.type = JsonValue::Type::Number;
    out.number = value;
    return true;
  }
  static void appendUtf8(std::string& out, unsigned int cp) {
    if (cp <= 0x7F) {
      out.push_back(static_cast<char>(cp));
    } else if (cp <= 0x7FF) {
      out.push_back(static_cast<char>(0xC0 | ((cp >> 6) & 0x1F)));
      out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    } else {
      out.push_back(static_cast<char>(0xE0 | ((cp >> 12) & 0x0F)));
      out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
      out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    }
  }
  bool parseString(std::string& out) {
    if (pos_ >= text_.size() || text_[pos_] != '"') return false;
    ++pos_;
    out.clear();
    while (pos_ < text_.size()) {
      const unsigned char c = static_cast<unsigned char>(text_[pos_++]);
      if (c == '"') return true;
      if (c == '\\') {
        if (pos_ >= text_.size()) return false;
        const char esc = text_[pos_++];
        switch (esc) {
          case '"': out.push_back('"'); break;
          case '\\': out.push_back('\\'); break;
          case '/': out.push_back('/'); break;
          case 'b': out.push_back('\b'); break;
          case 'f': out.push_back('\f'); break;
          case 'n': out.push_back('\n'); break;
          case 'r': out.push_back('\r'); break;
          case 't': out.push_back('\t'); break;
          case 'u': {
            if (pos_ + 4 > text_.size()) return false;
            unsigned int cp = 0;
            for (int i = 0; i < 4; ++i) {
              const char h = text_[pos_++];
              cp <<= 4;
              if (h >= '0' && h <= '9') cp |= static_cast<unsigned int>(h - '0');
              else if (h >= 'a' && h <= 'f') cp |= static_cast<unsigned int>(h - 'a' + 10);
              else if (h >= 'A' && h <= 'F') cp |= static_cast<unsigned int>(h - 'A' + 10);
              else return false;
            }
            appendUtf8(out, cp);
            break;
          }
          default: return false;
        }
      } else {
        out.push_back(static_cast<char>(c));
      }
    }
    return false;
  }
  bool parseArray(JsonValue& out, int depth) {
    out.type = JsonValue::Type::Array;
    out.array.clear();
    ++pos_;  // '['
    skipWhitespace();
    if (pos_ < text_.size() && text_[pos_] == ']') {
      ++pos_;
      return true;
    }
    while (pos_ < text_.size()) {
      JsonValue element;
      if (!parseValue(element, depth + 1)) return false;
      out.array.push_back(std::move(element));
      skipWhitespace();
      if (pos_ < text_.size() && text_[pos_] == ',') {
        ++pos_;
        continue;
      }
      if (pos_ < text_.size() && text_[pos_] == ']') {
        ++pos_;
        return true;
      }
      return false;
    }
    return false;
  }
  bool parseObject(JsonValue& out, int depth) {
    out.type = JsonValue::Type::Object;
    out.object.clear();
    ++pos_;  // '{'
    skipWhitespace();
    if (pos_ < text_.size() && text_[pos_] == '}') {
      ++pos_;
      return true;
    }
    while (pos_ < text_.size()) {
      skipWhitespace();
      std::string key;
      if (!parseString(key)) return false;
      if (!consume(':')) return false;
      JsonValue value;
      if (!parseValue(value, depth + 1)) return false;
      out.object.emplace_back(std::move(key), std::move(value));
      skipWhitespace();
      if (pos_ < text_.size() && text_[pos_] == ',') {
        ++pos_;
        continue;
      }
      if (pos_ < text_.size() && text_[pos_] == '}') {
        ++pos_;
        return true;
      }
      return false;
    }
    return false;
  }
};

bool readFile(const std::string& path, std::vector<uint8_t>& bytes, std::string& error) {
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    error = "cannot open '" + path + "'";
    return false;
  }
  file.seekg(0, std::ios::end);
  const std::streamoff size = file.tellg();
  if (size < 0) {
    error = "cannot determine size of '" + path + "'";
    return false;
  }
  file.seekg(0, std::ios::beg);
  bytes.resize(static_cast<size_t>(size));
  if (size > 0 && !file.read(reinterpret_cast<char*>(bytes.data()), size)) {
    error = "cannot read '" + path + "'";
    return false;
  }
  return true;
}

bool extractJsonChunk(const std::vector<uint8_t>& bytes, std::string& json, std::string& error) {
  if (bytes.size() >= 12 && std::memcmp(bytes.data(), "glTF", 4) == 0) {
    uint32_t totalLength = 0;
    std::memcpy(&totalLength, bytes.data() + 8, 4);
    size_t offset = 12;
    const size_t limit = std::min<size_t>(bytes.size(), totalLength > 0 ? totalLength : bytes.size());
    while (offset + 8 <= limit) {
      uint32_t chunkLength = 0;
      uint32_t chunkType = 0;
      std::memcpy(&chunkLength, bytes.data() + offset, 4);
      std::memcpy(&chunkType, bytes.data() + offset + 4, 4);
      offset += 8;
      if (offset + chunkLength > limit) {
        error = "malformed GLB chunk";
        return false;
      }
      if (chunkType == 0x4E4F534A) {  // JSON
        json.assign(reinterpret_cast<const char*>(bytes.data() + offset), chunkLength);
        return true;
      }
      offset += chunkLength;
    }
    error = "GLB has no JSON chunk";
    return false;
  }
  json.assign(reinterpret_cast<const char*>(bytes.data()), bytes.size());
  return !json.empty();
}

std::vector<int> intArray(const JsonValue* value) {
  std::vector<int> out;
  if (!value || value->type != JsonValue::Type::Array) return out;
  out.reserve(value->array.size());
  for (const JsonValue& item : value->array) {
    if (item.type == JsonValue::Type::Number) out.push_back(static_cast<int>(item.number));
  }
  return out;
}

std::array<double, 3> vec3Or(const JsonValue* value, std::array<double, 3> fallback) {
  if (!value || value->type != JsonValue::Type::Object) return fallback;
  return {value->numberOr("x", fallback[0]), value->numberOr("y", fallback[1]),
          value->numberOr("z", fallback[2])};
}

void parseVrm0(const JsonValue& root, VrmSpringData& out) {
  const JsonValue* secondary = root.find("secondaryAnimation");
  if (!secondary || secondary->type != JsonValue::Type::Object) return;
  out.available = true;
  out.format = "VRM0.secondaryAnimation";
  if (const JsonValue* groups = secondary->find("boneGroups");
      groups && groups->type == JsonValue::Type::Array) {
    for (const JsonValue& item : groups->array) {
      if (item.type != JsonValue::Type::Object) continue;
      VrmSpringBoneGroup group;
      group.name = item.stringOr("comment");
      group.stiffness = item.numberOr("stiffiness", item.numberOr("stiffness", 0.5));
      group.gravityPower = item.numberOr("gravityPower", 0.0);
      group.gravityDir = vec3Or(item.find("gravityDir"), {0.0, -1.0, 0.0});
      group.dragForce = item.numberOr("dragForce", 0.05);
      group.hitRadius = item.numberOr("hitRadius", 0.02);
      group.bones = intArray(item.find("bones"));
      group.colliderGroups = intArray(item.find("colliderGroups"));
      out.groups.push_back(std::move(group));
    }
  }
  if (const JsonValue* cgroups = secondary->find("colliderGroups");
      cgroups && cgroups->type == JsonValue::Type::Array) {
    out.colliderGroupCount = static_cast<int>(cgroups->array.size());
    for (const JsonValue& cg : cgroups->array) {
      if (const JsonValue* colliders = cg.find("colliders");
          colliders && colliders->type == JsonValue::Type::Array) {
        out.colliderCount += static_cast<int>(colliders->array.size());
      }
    }
  }
}

void parseVrm1(const JsonValue& root, VrmSpringData& out) {
  const JsonValue* springBone = root.find("springBone");
  if (!springBone || springBone->type != JsonValue::Type::Object) return;
  out.available = true;
  out.format = "VRMC_springBone";
  if (const JsonValue* colliders = springBone->find("colliders");
      colliders && colliders->type == JsonValue::Type::Array) {
    out.colliderCount = static_cast<int>(colliders->array.size());
  }
  if (const JsonValue* cgroups = springBone->find("colliderGroups");
      cgroups && cgroups->type == JsonValue::Type::Array) {
    out.colliderGroupCount = static_cast<int>(cgroups->array.size());
  }
  if (const JsonValue* springs = springBone->find("springs");
      springs && springs->type == JsonValue::Type::Array) {
    for (const JsonValue& spring : springs->array) {
      if (spring.type != JsonValue::Type::Object) continue;
      VrmSpringBoneGroup group;
      group.name = spring.stringOr("name");
      group.colliderGroups = intArray(spring.find("colliderGroups"));
      const JsonValue* joints = spring.find("joints");
      if (!joints || joints->type != JsonValue::Type::Array || joints->array.empty()) continue;
      double stiffnessSum = 0.0;
      double dragSum = 0.0;
      double gravitySum = 0.0;
      double radiusSum = 0.0;
      std::array<double, 3> gravityDir{0.0, -1.0, 0.0};
      int count = 0;
      for (const JsonValue& joint : joints->array) {
        if (joint.type != JsonValue::Type::Object) continue;
        if (const JsonValue* node = joint.find("node");
            node && node->type == JsonValue::Type::Number) {
          group.bones.push_back(static_cast<int>(node->number));
        }
        stiffnessSum += joint.numberOr("stiffness", 0.5);
        dragSum += joint.numberOr("dragForce", 0.05);
        gravitySum += joint.numberOr("gravityPower", 0.0);
        radiusSum += joint.numberOr("hitRadius", 0.02);
        const JsonValue* dir = joint.find("gravityDir");
        if (dir && dir->type == JsonValue::Type::Object) {
          gravityDir = vec3Or(dir, gravityDir);
        }
        ++count;
      }
      if (count > 0) {
        group.stiffness = stiffnessSum / count;
        group.dragForce = dragSum / count;
        group.gravityPower = gravitySum / count;
        group.hitRadius = radiusSum / count;
        group.gravityDir = gravityDir;
      }
      if (!group.bones.empty()) out.groups.push_back(std::move(group));
    }
  }
}

}  // namespace

bool VrmSpringData::load(const std::string& path, std::string& error) {
  *this = VrmSpringData{};
  error.clear();
  std::vector<uint8_t> bytes;
  if (!readFile(path, bytes, error)) return false;
  std::string json;
  if (!extractJsonChunk(bytes, json, error)) return false;
  JsonValue root;
  JsonParser parser(json);
  if (!parser.parse(root) || root.type != JsonValue::Type::Object) {
    error = "failed to parse VRM JSON";
    return false;
  }
  const JsonValue* extensions = root.find("extensions");
  if (!extensions || extensions->type != JsonValue::Type::Object) {
    error = "VRM has no extensions";
    return false;
  }
  if (const JsonValue* vrm = extensions->find("VRM");
      vrm && vrm->type == JsonValue::Type::Object) {
    parseVrm0(*vrm, *this);
  }
  if (!available) {
    if (const JsonValue* springBone = extensions->find("VRMC_springBone");
        springBone && springBone->type == JsonValue::Type::Object) {
      const JsonValue wrapper = *springBone;  // parseVrm1 expects a root-like object
      JsonValue synthetic;
      synthetic.type = JsonValue::Type::Object;
      synthetic.object.emplace_back("springBone", wrapper);
      parseVrm1(synthetic, *this);
    }
  }
  if (!available) {
    error = "VRM file has no secondaryAnimation/springBone data";
    return false;
  }
  return true;
}

bool deriveSpringProfiles(const VrmSpringData& springs,
                          const RigModel& model,
                          std::map<AccessoryGroup, SpringGroupProfile>& out,
                          std::string& error) {
  out.clear();
  error.clear();
  if (!springs.available) {
    error = "VRM spring data unavailable";
    return false;
  }
  // Map source bone index -> chain id / accessory group.
  std::vector<int> chainForBone(static_cast<size_t>(model.boneCount()), -1);
  for (const AccessoryChain& chain : model.chains()) {
    for (int bone : chain.nodes) {
      if (bone >= 0 && static_cast<size_t>(bone) < chainForBone.size()) {
        chainForBone[static_cast<size_t>(bone)] = chain.id;
      }
    }
  }
  struct Acc {
    double stiffness = 0.0;
    double drag = 0.0;
    double gravity = 0.0;
    double radius = 0.0;
    int weight = 0;
    int chains = 0;
    std::map<int, bool> matchedChains;
    std::map<int, bool> matchedGroups;
  };
  std::map<AccessoryGroup, Acc> accum;
  for (size_t groupIndex = 0; groupIndex < springs.groups.size(); ++groupIndex) {
    const VrmSpringBoneGroup& group = springs.groups[groupIndex];
    std::map<AccessoryGroup, int> chainCounts;
    for (int node : group.bones) {
      if (node < 0 || static_cast<size_t>(node) >= chainForBone.size()) continue;
      const int chainId = chainForBone[static_cast<size_t>(node)];
      if (chainId < 0 || static_cast<size_t>(chainId) >= model.chains().size()) continue;
      const AccessoryGroup chainGroup = model.chains()[static_cast<size_t>(chainId)].group;
      chainCounts[chainGroup] += 1;
    }
    for (const auto& entry : chainCounts) {
      Acc& acc = accum[entry.first];
      const double weight = static_cast<double>(entry.second);
      acc.stiffness += group.stiffness * weight;
      acc.drag += group.dragForce * weight;
      acc.gravity += group.gravityPower * weight;
      acc.radius += group.hitRadius * weight;
      acc.weight += entry.second;
      acc.chains += entry.second;
      acc.matchedGroups[static_cast<int>(groupIndex)] = true;
      for (int node : group.bones) {
        if (node >= 0 && static_cast<size_t>(node) < chainForBone.size() &&
            chainForBone[static_cast<size_t>(node)] >= 0) {
          acc.matchedChains[chainForBone[static_cast<size_t>(node)]] = true;
        }
      }
    }
  }
  for (const auto& entry : accum) {
    const Acc& acc = entry.second;
    if (acc.weight <= 0) continue;
    SpringGroupProfile profile;
    profile.group = entry.first;
    profile.vrmGroupCount = static_cast<int>(acc.matchedGroups.size());
    profile.chainCount = static_cast<int>(acc.matchedChains.size());
    profile.vrmStiffness = acc.stiffness / acc.weight;
    profile.vrmDragForce = acc.drag / acc.weight;
    profile.vrmGravityPower = acc.gravity / acc.weight;
    profile.vrmHitRadius = acc.radius / acc.weight;
    // Calibrated VRM -> Kawaii mapping: VRM stiffness (0..1 spring return) and dragForce
    // (0..1 damping) use different scales than Kawaii's per-substep stiffness/damping.
    profile.kawaiiStiffness = std::clamp(profile.vrmStiffness * 0.35, 0.02, 0.90);
    profile.kawaiiDamping = std::clamp(0.16 + 0.35 * profile.vrmDragForce, 0.05, 0.75);
    profile.kawaiiRadius = std::clamp(profile.vrmHitRadius, 0.005, 0.06);
    out[entry.first] = profile;
  }
  if (out.empty()) {
    error = "no VRM spring bone groups matched rig accessory chains";
    return false;
  }
  return true;
}

}  // namespace LabAvatar
