#pragma once

#include "vrm_character.h"
#include "vrm_physics.h"

#include <KawaiiPhysics/Library/CoreTypes.h>

#include <string>
#include <vector>

namespace demo {

// Recorded skeletal/root-motion clip in a small plain-text format (see
// examples/README.md and docs/recorded-animation.md). Each key stores a local
// translation delta (added in parent space to the rest local translation) and a
// local rotation delta (composed after the rest local rotation) relative to the
// VRM rest pose. Root motion is authored on the hips bone track.
class RecordedAnimation {
public:
    struct Key {
        double time = 0.0;
        KawaiiPhysics::Vec3 translationDelta{};
        KawaiiPhysics::Quat rotationDelta{};
    };

    struct Track {
        std::string boneName;
        int32_t boneIndex = -1;
        std::vector<Key> keys;
    };

    bool load(const std::string& path, const VrmCharacter& character, std::string& error);
    void apply(VrmPose& pose, double timeSeconds, bool loopPlayback) const;

    const std::string& name() const { return name_; }
    const std::string& sourcePath() const { return sourcePath_; }
    double duration() const { return duration_; }
    bool loop() const { return loop_; }
    size_t trackCount() const { return tracks_.size(); }
    size_t keyCount() const;

private:
    std::string name_;
    std::string sourcePath_;
    double duration_ = 0.0;
    bool loop_ = true;
    std::vector<Track> tracks_;
};

} // namespace demo
