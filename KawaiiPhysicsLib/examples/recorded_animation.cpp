#include "recorded_animation.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <unordered_map>

namespace demo {
namespace {

void trimInPlace(std::string& text) {
    const size_t first = text.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
        text.clear();
        return;
    }
    const size_t last = text.find_last_not_of(" \t\r\n");
    text = text.substr(first, last - first + 1);
}

bool finiteQuat(const KawaiiPhysics::Quat& q) {
    return std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w);
}

bool finiteVec(const KawaiiPhysics::Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

} // namespace

bool RecordedAnimation::load(const std::string& path, const VrmCharacter& character, std::string& error) {
    *this = RecordedAnimation{};
    sourcePath_ = path;
    error.clear();

    std::ifstream stream(path);
    if (!stream) {
        error = "cannot open animation file '" + path + "'";
        return false;
    }

    bool sawHeader = false;
    bool durationSpecified = false;
    std::unordered_map<std::string, size_t> trackLookup;
    std::string line;
    int lineNumber = 0;

    while (std::getline(stream, line)) {
        ++lineNumber;
        const size_t comment = line.find('#');
        if (comment != std::string::npos) {
            line.resize(comment);
        }
        trimInPlace(line);
        if (line.empty()) {
            continue;
        }

        std::istringstream tokens(line);
        std::string keyword;
        tokens >> keyword;
        if (keyword == "kawaii-anim") {
            int version = 0;
            if (!(tokens >> version) || version != 1) {
                error = "line " + std::to_string(lineNumber) +
                        ": expected 'kawaii-anim 1'";
                return false;
            }
            sawHeader = true;
        } else if (keyword == "name") {
            std::getline(tokens, name_);
            trimInPlace(name_);
            if (name_.empty()) {
                name_ = "recorded";
            }
        } else if (keyword == "duration") {
            double value = 0.0;
            if (!(tokens >> value) || !std::isfinite(value) || value <= 0.0) {
                error = "line " + std::to_string(lineNumber) + ": invalid duration";
                return false;
            }
            duration_ = value;
            durationSpecified = true;
        } else if (keyword == "loop") {
            int value = 0;
            if (!(tokens >> value) || (value != 0 && value != 1)) {
                error = "line " + std::to_string(lineNumber) + ": loop must be 0 or 1";
                return false;
            }
            loop_ = value != 0;
        } else if (keyword == "bone") {
            std::string boneName;
            double time = 0.0;
            float tx = 0.0f, ty = 0.0f, tz = 0.0f;
            float qx = 0.0f, qy = 0.0f, qz = 0.0f, qw = 1.0f;
            if (!(tokens >> boneName >> time >> tx >> ty >> tz >> qx >> qy >> qz >> qw)) {
                error = "line " + std::to_string(lineNumber) +
                        ": expected 'bone <name> <time> <tx> <ty> <tz> <qx> <qy> <qz> <qw>'";
                return false;
            }
            const KawaiiPhysics::Vec3 translation{tx, ty, tz};
            KawaiiPhysics::Quat rotation{qx, qy, qz, qw};
            if (!std::isfinite(time) || time < -1e-6 || !finiteVec(translation) ||
                !finiteQuat(rotation) || rotation.lengthSquared() <= 1e-12) {
                error = "line " + std::to_string(lineNumber) + ": invalid key values";
                return false;
            }
            rotation = rotation.normalized();
            const int32_t boneIndex = character.findBoneIndex(boneName);
            if (boneIndex < 0) {
                error = "line " + std::to_string(lineNumber) + ": unknown bone '" + boneName + "'";
                return false;
            }
            auto found = trackLookup.find(boneName);
            size_t trackIndex = 0;
            if (found == trackLookup.end()) {
                trackIndex = tracks_.size();
                Track track;
                track.boneName = boneName;
                track.boneIndex = boneIndex;
                tracks_.push_back(std::move(track));
                trackLookup[boneName] = trackIndex;
            } else {
                trackIndex = found->second;
            }
            Track& track = tracks_[trackIndex];
            track.keys.push_back(Key{std::max(0.0, time), translation, rotation});
        } else {
            error = "line " + std::to_string(lineNumber) + ": unknown directive '" + keyword + "'";
            return false;
        }
    }

    if (!sawHeader) {
        error = "missing 'kawaii-anim 1' header";
        return false;
    }
    if (tracks_.empty()) {
        error = "animation contains no bone tracks";
        return false;
    }

    double maxKeyTime = 0.0;
    for (Track& track : tracks_) {
        std::stable_sort(track.keys.begin(), track.keys.end(),
                         [](const Key& a, const Key& b) { return a.time < b.time; });
        maxKeyTime = std::max(maxKeyTime, track.keys.back().time);
    }
    if (!durationSpecified) {
        duration_ = maxKeyTime;
    }
    if (duration_ <= 0.0) {
        error = "animation duration must be positive";
        return false;
    }
    if (maxKeyTime > duration_ + 1e-4) {
        error = "bone key at time " + std::to_string(maxKeyTime) +
                " exceeds declared duration " + std::to_string(duration_);
        return false;
    }
    return true;
}

size_t RecordedAnimation::keyCount() const {
    size_t count = 0;
    for (const Track& track : tracks_) {
        count += track.keys.size();
    }
    return count;
}

void RecordedAnimation::apply(VrmPose& pose, double timeSeconds, bool loopPlayback) const {
    pose.resetToRest();
    if (tracks_.empty() || duration_ <= 0.0) {
        return;
    }

    double sampleTime = timeSeconds;
    if (loopPlayback) {
        sampleTime = std::fmod(sampleTime, duration_);
        if (sampleTime < 0.0) {
            sampleTime += duration_;
        }
    } else {
        sampleTime = std::max(0.0, std::min(sampleTime, duration_));
    }

    for (const Track& track : tracks_) {
        if (track.boneIndex < 0 || track.keys.empty()) {
            continue;
        }
        Key sample = track.keys.front();
        if (sampleTime >= track.keys.back().time) {
            sample = track.keys.back();
        } else if (sampleTime > track.keys.front().time) {
            const auto next = std::upper_bound(
                track.keys.begin(), track.keys.end(), sampleTime,
                [](double time, const Key& key) { return time < key.time; });
            if (next != track.keys.begin() && next != track.keys.end()) {
                const Key& b = *next;
                const Key& a = *(next - 1);
                const double span = b.time - a.time;
                const double alpha = span > 1e-12 ? (sampleTime - a.time) / span : 0.0;
                sample.time = sampleTime;
                sample.translationDelta =
                    a.translationDelta + (b.translationDelta - a.translationDelta) * alpha;
                sample.rotationDelta = KawaiiPhysics::quatSlerp(a.rotationDelta, b.rotationDelta, alpha)
                                           .normalized();
            }
        }

        KawaiiPhysics::Transform transform = pose.getLocalSpace(track.boneIndex);
        transform.translation += sample.translationDelta;
        transform.rotation = (transform.rotation * sample.rotationDelta).normalized();
        pose.setLocalSpace(track.boneIndex, transform);
    }
}

} // namespace demo
