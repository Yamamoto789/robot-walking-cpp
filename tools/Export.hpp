#pragma once
#include "Glb.hpp"
#include "Model.hpp"

namespace glb {
// Both the diagnostic stream and the GLB writer receive the same preorder IDs.
struct Export {
    File f;
    struct Track {
        int node;
        string path;
        std::vector<V4> rows;
    };
    std::vector<Track> tracks;
    std::map<std::pair<int, string>, size_t> lookup;
    string clip;
    int rate = 0;
    Export();
    void node(const ModelNode &, int parent, const Vector3f &, const Quaternionf &, string finish);
    void start(string name, int hz);
    void sample(int id, const Vector3f &, const Quaternionf &, std::optional<float> beam);
    void flush();
    void validate(bool motion, bool film) const;
};
} // namespace glb
