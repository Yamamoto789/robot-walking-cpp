#include "Export.hpp"
#include <numeric>
namespace glb {
namespace {
J material(Vector3f rgb, const string &finish) {
    static const std::map<string, std::pair<double, double>> finishes = {{"paint", {0, .36}},
                                                                         {"metal", {.65, .34}},
                                                                         {"frame", {.22, .55}},
                                                                         {"rubber", {0, .74}},
                                                                         {"sensor", {0, .21}}};
    auto [metal, rough] = finishes.at(finish);
    J rgba = J::array();
    for (int i = 0; i < 3; i++) {
        double v = rgb[i] / 255.;
        rgba.push_back(v <= .04045 ? v / 12.92 : std::pow((v + .055) / 1.055, 2.4));
    }
    J mat = {{"name", finish}};
    if (finish == "sensor")
        mat["emissiveFactor"] = rgba;
    rgba.push_back(1);
    mat["pbrMetallicRoughness"] = {
        {"baseColorFactor", rgba}, {"metallicFactor", metal}, {"roughnessFactor", rough}};
    return mat;
}

// One aligned bufferView per packed array. Only vertex/index views have GPU targets.
template <class T> size_t append(File &f, const std::vector<T> &rows, string kind, int target = 0) {
    align(f.data);
    size_t offset = f.data.size();
    for (const auto &v : rows)
        put(f.data, v);
    J view = {{"buffer", 0}, {"byteOffset", offset}, {"byteLength", f.data.size() - offset}};
    if (target)
        view["target"] = target;
    J a = {{"bufferView", f.add("bufferViews", view)},
           {"componentType", target == 34963 ? 5123 : 5126},
           {"count", rows.size()},
           {"type", kind}};
    if constexpr (std::is_same_v<T, float>) {
        a["min"] = {rows.front()};
        a["max"] = {rows.back()};
    }
    return f.add("accessors", a);
}
} // namespace
Export::Export() {
    f.doc = {{"asset", {{"version", "2.0"}, {"generator", "Robot Walking"}}},
             {"scene", 0},
             {"scenes", J::array({J{{"nodes", {0}}}})}};
    for (auto key : {"nodes", "materials", "meshes", "bufferViews", "accessors"})
        f.doc[key] = J::array();
}
void Export::node(const ModelNode &src, int parent, const Vector3f &p, const Quaternionf &q,
                  string finish) {
    auto name = src.name.starts_with("Robert ") ? src.name.substr(7) : src.name;
    check(p.allFinite() && q.coeffs().allFinite(), "Invalid transform");
    size_t id = f.add("nodes", {{"name", name},
                                {"translation", {p.x(), p.y(), p.z()}},
                                {"rotation", {q.x(), q.y(), q.z(), q.w()}}});
    auto &nodes = f.doc.at("nodes");
    if (name == "Muzzle")
        nodes[id]["scale"] = {0, 0, 0};
    if (parent >= 0)
        nodes.at(parent)["children"].push_back(id);
    if (src.mesh.empty())
        return;
    // Split sharp edges by treating the normal as part of the vertex key.
    std::map<std::array<float, 6>, size_t> seen;
    std::vector<V3> pos, norm;
    std::vector<uint16_t> indices;
    V3 lo{INFINITY, INFINITY, INFINITY}, hi{-INFINITY, -INFINITY, -INFINITY};
    for (const auto &tri : src.mesh)
        for (int i = 0; i < 3; ++i) {
            const auto &v = tri.v[i];
            const auto &n = tri.normal[i];
            check(v.head<3>().allFinite() && n.allFinite() && std::abs(n.norm() - 1) < 1e-4,
                  "Invalid vertex in " + name);
            auto [it, fresh] = seen.try_emplace({v[0], v[1], v[2], n[0], n[1], n[2]}, seen.size());
            check(it->second <= UINT16_MAX, "Too many vertices in " + name);
            indices.push_back(it->second);
            if (!fresh)
                continue;
            pos.push_back({v[0], v[1], v[2]});
            norm.push_back({n[0], n[1], n[2]});
            for (int k = 0; k < 3; k++) {
                lo[k] = std::min(lo[k], v[k]);
                hi[k] = std::max(hi[k], v[k]);
            }
        }
    size_t xyz = append(f, pos, "VEC3", 34962);
    auto &a = f.doc.at("accessors").at(xyz);
    a["min"] = lo;
    a["max"] = hi;
    J attrs = {{"POSITION", xyz}, {"NORMAL", append(f, norm, "VEC3", 34962)}};
    auto &mats = f.doc.at("materials");
    J coat = material(src.color, finish);
    auto index = std::find(mats.begin(), mats.end(), coat) - mats.begin();
    if (size_t(index) == mats.size())
        mats.push_back(coat);
    J primitive = {
        {"attributes", attrs}, {"indices", append(f, indices, "SCALAR", 34963)}, {"material", index}};
    nodes[id]["mesh"] = f.add("meshes", {{"name", name}, {"primitives", J::array({primitive})}});
}
void Export::start(string name, int hz) {
    flush();
    clip = name;
    rate = hz;
}
void Export::sample(int id, const Vector3f &p, const Quaternionf &q, std::optional<float> beam) {
    auto add = [&](string path, V4 row) {
        for (auto v : row)
            check(std::isfinite(v), "Invalid animation sample");
        auto [it, fresh] = lookup.emplace(std::make_pair(id, path), tracks.size());
        if (fresh)
            tracks.push_back({id, path, {}});
        auto &rows = tracks.at(it->second).rows;
        // q and -q represent the same orientation. Avoid flips at the heading seam.
        if (path == "rotation" && !rows.empty() &&
            std::inner_product(row.begin(), row.end(), rows.back().begin(), 0.) < 0)
            for (auto &v : row)
                v = -v;
        rows.push_back(row);
    };
    if (beam)
        add("scale", {*beam, *beam, *beam, 0});
    add("rotation", {q.x(), q.y(), q.z(), q.w()});
    add("translation", {p.x(), p.y(), p.z(), 0});
}
void Export::flush() {
    if (clip.empty())
        return;
    check(!tracks.empty() && rate > 0, "Missing animation samples");
    std::vector<float> times;
    for (size_t i = 0; i < tracks.front().rows.size(); i++)
        times.push_back(double(i) / rate);
    auto input = append(f, times, "SCALAR");
    J animation = {{"name", clip}, {"samplers", J::array()}, {"channels", J::array()}};
    for (const auto &[id, path, rows] : tracks) {
        check(rows.size() == times.size(), "Inconsistent animation length");
        if (std::all_of(rows.begin(), rows.end(), [&](auto v) { return v == rows.front(); }))
            continue;
        size_t output;
        if (path == "rotation")
            output = append(f, rows, "VEC4");
        else {
            std::vector<V3> values;
            for (auto v : rows)
                values.push_back({v[0], v[1], v[2]});
            output = append(f, values, "VEC3");
        }
        animation["channels"].push_back(
            {{"sampler", animation["samplers"].size()}, {"target", {{"node", id}, {"path", path}}}});
        animation["samplers"].push_back(
            {{"input", input}, {"output", output}, {"interpolation", "LINEAR"}});
    }
    f.add("animations", animation);
    clip.clear();
    lookup.clear();
    tracks.clear();
}

void Export::validate(bool motion, bool film) const {
    auto d = J::parse(f.doc.dump());
    const std::set<string> sensors = {"Rear beacon", "Left Sensor glint", "Right Sensor glint",
                                      "Muzzle"};
    std::map<string, J> coats;
    for (const auto &m : d.at("meshes")) {
        string name = m.at("name");
        const auto &mat = d.at("materials").at(m.at("primitives").at(0).at("material").get<size_t>());
        bool emits = false;
        if (mat.contains("emissiveFactor"))
            for (double c : mat.at("emissiveFactor"))
                emits |= c != 0;
        check(emits == sensors.contains(name) && emits == (mat.at("name") == "sensor"),
              "Unexpected emission for " + name);
        coats[name] = mat;
    }
    for (auto [part, finish] : std::map<string, string>{{"Helmet", "paint"},
                                                        {"Rear beacon", "sensor"},
                                                        {"Face Frame", "rubber"},
                                                        {"Hip housing", "frame"},
                                                        {"Belt lock", "metal"}})
        check(coats.at(part).at("name") == finish, "Unexpected finish for " + part);
    check(coats.at("Belt lock").at("pbrMetallicRoughness").at("metallicFactor") >
              coats.at("Hip housing").at("pbrMetallicRoughness").at("metallicFactor"),
          "Metallic factor mismatch");
    if (!motion && !film)
        return;
    std::vector<string> names = {"Sprint", "Pivot",       "SoftGround", "ReducedPower",
                                 "Trip",   "SectionLoss", "LineBreak",  "Washout"};
    if (film)
        names = {"LastStand"};
    check(d.at("animations").size() == names.size(), "Missing clips");
    for (size_t i = 0; i < names.size(); ++i) {
        auto &anim = d.at("animations").at(i);
        const auto &name = names[i];
        check(anim.at("name") == name, "Missing " + name);
        std::set<std::pair<string, string>> required = {{"Pack mount", "rotation"},
                                                        {"Left Hip Joint", "rotation"},
                                                        {"Lower Torso", "translation"},
                                                        {"Pelvis", "translation"}};
        if (film)
            required.insert({{"Muzzle", "scale"},
                             {"Head", "translation"},
                             {"Head", "rotation"},
                             {"Right Shoulder Joint", "rotation"},
                             {"Projector", "rotation"}});
        if (name == "SectionLoss")
            required.emplace("Left Knee linkage", "translation");
        if (name == "Pivot")
            required.emplace("Left Toe axis", "rotation");
        if (name == "Trip" || name == "SectionLoss" || name == "Washout")
            required.emplace("Lower Torso", "rotation");
        for (auto &c : anim.at("channels")) {
            auto &t = c.at("target");
            required.erase({d.at("nodes").at(t.at("node").get<size_t>()).at("name").get<string>(),
                            t.at("path").get<string>()});
        }
        check(required.empty(), "Missing channels in " + name);
    }
}
} // namespace glb
