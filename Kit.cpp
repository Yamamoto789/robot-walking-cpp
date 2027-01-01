#include "Enamel.hpp"
#include "robert.hpp"
#include <algorithm>
#include <array>
#include <cstdint>
#include <fstream>
#include <stdexcept>

namespace {
struct Atlas {
    unsigned w = 0, h = 0;
    std::vector<uint8_t> rgb;
    void load(std::istream& f);
    Vector3f sample(Vector2f st) const {
        const float x = std::clamp(st.x() * w - .5f, 0.f, float(w - 1));
        const float y = std::clamp(st.y() * h - .5f, 0.f, float(h - 1));
        const unsigned i = std::min(unsigned(x), w - 2), j = std::min(unsigned(y), h - 2);
        auto at = [&](unsigned a, unsigned b) {
            const auto* p = rgb.data() + 3 * (a + b * w);
            return Vector3f(p[0], p[1], p[2]);
        };
        const float u = x - i, v = y - j;
        return (((1 - u) * at(i, j) + u * at(i + 1, j)) * (1 - v) +
                ((1 - u) * at(i, j + 1) + u * at(i + 1, j + 1)) * v) /
               255.f;
    }
};
std::array<Atlas, 3> maps;
bool enabled = false;
bool armed = true;

// The model07 tool emits a build-local stream of joint-local triangle batches.
// Keep the skeleton topology intact for pose copying, release and telemetry.
void clearShell(ModelNode& n) {
    n.mesh.clear();
    // Keep hasGeometry unchanged: the motion exporter samples the original
    // pivots.
    n.kit = true;
    for (auto& child : n.children)
        clearShell(*child);
}
template <class T> T read(std::istream& input) {
    T value{};
    input.read(reinterpret_cast<char*>(&value), sizeof(T));
    return value;
}
void Atlas::load(std::istream& f) {
    w = read<uint32_t>(f);
    h = read<uint32_t>(f);
    if (w < 2 || h < 2 || w > 4096 || h > 4096)
        throw std::runtime_error("Invalid paint atlas size");
    rgb.resize(w * h * 3);
    f.read(reinterpret_cast<char*>(rgb.data()), rgb.size());
}
} // namespace

void sampleEnamel(fragment_shader_payload& p, const Vector3f& du, const Vector3f& dv) {
    const Vector3f tint = maps[0].sample(p.tex_coords);
    const Vector3f properties = maps[1].sample(p.tex_coords);
    const Vector3f bump = maps[2].sample(p.tex_coords) * 2 - Vector3f::Ones();
    p.color = tint;
    p.roughness = properties.y();
    p.metallic = properties.z();
    const Vector3f t = (du - p.normal * du.dot(p.normal)).normalized();
    Vector3f b = p.normal.cross(t);
    if (b.dot(dv) < 0)
        b = -b;
    p.normal = (t * bump.x() + b * bump.y() + p.normal * bump.z()).normalized();
}

void use_model07(bool active) { enabled = active; }
void set_equipment(bool value) { armed = value; }
bool equipment() { return armed; }

void fit_model07(ModelNode& root, bool includeEquipment) {
    if (!enabled)
        return;
    std::ifstream f(MODEL07_CACHE, std::ios::binary);
    f.exceptions(std::ios::badbit | std::ios::failbit);
    if (read<std::array<char, 4>>(f) != std::array{'M', '0', '7', 'B'})
        throw std::runtime_error("Rebuild the Model 07 cache");
    clearShell(root);
    auto groups = read<uint32_t>(f);
    while (groups--) {
        auto name = read<std::array<char, 64>>(f);
        auto finish = read<uint8_t>(f);
        auto weapon = read<uint8_t>(f);
        auto painted = read<uint8_t>(f);
        auto count = read<uint32_t>(f);
        if (name.back() || finish > 4 || count > 100000)
            throw std::runtime_error("Malformed Model 07 batch");
        auto n = findNodeByName(&root, std::string("Robert ") + name.data());
        if (!n)
            throw std::runtime_error(std::string("Unknown driver: ") + name.data());
        if (weapon && !includeEquipment) {
            constexpr unsigned bytesPerFace = 3 * (8 * sizeof(float) + 3);
            f.seekg(count * bytesPerFace, std::ios::cur);
            continue;
        }
        auto& dst = weapon ? n->equipmentMesh : n->mesh;
        dst.reserve(dst.size() + count);
        while (count--) {
            auto& face = dst.emplace_back();
            face.enamel = painted;
            face.doubleSided = true;
            face.finish = static_cast<Finish>(finish);
            for (int i = 0; i < 3; ++i) {
                auto v = read<std::array<float, 8>>(f);
                auto c = read<std::array<uint8_t, 3>>(f);
                face.v[i] = {v[0], v[1], v[2], 1};
                face.normal[i] = {v[3], v[4], v[5]};
                face.tex_coords[i] = {v[6], v[7]};
                face.color[i] = Vector3f(c[0], c[1], c[2]) / 255.f;
            }
        }
    }
    if (maps.back().rgb.empty()) {
        std::array<Atlas, 3> loaded;
        for (auto& map : loaded)
            map.load(f);
        maps = std::move(loaded);
    }
}
