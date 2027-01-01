#include "Glb.hpp"
#include <Eigen/Geometry>
#include <cctype>

namespace glb {
namespace {
using Vec = Eigen::Vector3d;
using Basis = Eigen::Matrix3d;
struct Frame {
    string driver;
    Vec pivot;
    Basis axes = Basis::Identity();
    Vec scale = Vec::Constant(.38);
    Vec inset = Vec::Zero();
};

Basis basis(Vec up, double yaw = 0) {
    Vec y = up.normalized(), x = y.cross(Vec(std::sin(yaw), 0, std::cos(yaw))).normalized();
    check(x.norm() > .99, "Degenerate limb");
    Basis result;
    result.row(0) = x.transpose();
    result.row(1) = y.transpose();
    result.row(2) = x.cross(y).transpose();
    return result;
}

// Convert inspection-pose coordinates to the walking rig's local joint frames.
Frame frame(string parent, string name, const std::map<string, Vec> &pivots) {
    auto has = [&](std::initializer_list<string> tags) {
        for (const auto &tag : tags)
            if (name.find(tag) != string::npos)
                return true;
        return false;
    };
    if (parent == "Neck swivel")
        return {"Head", {0, 17, .19}};
    if (parent == "Pelvis") {
        if ((name.starts_with("Waist ") && has({"/"})) ||
            has({"Front Skirt", "Upper skirt", "Skirt ", "Vent divider"})) {
            bool right = name.starts_with("Right") || name.starts_with("Waist R");
            return {right ? "Right Skirt Hinge" : "Left Skirt Hinge",
                    {right ? -1.17 : 1.17, 12.1, 1.34},
                    basis({0, 1, -.28})};
        }
        return {"Pelvis", {0, 11.29, .12}};
    }
    if (parent == "Waist swivel") {
        if (has({"Shoulder", "Grille", "Transfers"})) {
            bool right = name.starts_with("Right") || name.starts_with("Transfers R");
            return {right ? "Right Pauldron pivot" : "Left Pauldron pivot",
                    {(right ? -1 : 1) * 1.12 / .38, 15.366, .12}};
        }
        return {has({"Pack", "Pylon", "Exhaust"}) ? "Pack mount" : "Upper Torso", {0, 14.55, .12}};
    }
    auto split = parent.find(' ');
    check(split != string::npos && split + 1 < parent.size(), "Unknown joint " + parent);
    string side = parent.substr(0, split + 1), segment = parent.substr(split + 1);
    int sign = side == "Right " ? -1 : 1;
    Vec pivot = pivots.at(parent);
    if (segment == "ankle")
        return {side + "Toe axis",
                {pivot.x(), 0, pivot.z()},
                basis(Vec::UnitY(), sign * .49),
                {.36, .422, .36},
                {0, -.74, 0}};
    string joint = segment;
    joint[0] = std::toupper(static_cast<unsigned char>(joint[0]));
    joint += " Joint";
    auto limb = [&](string a, string b, double span, double yaw = 0) {
        Vec up = pivots.at(side + a) - pivots.at(side + b);
        return Frame{side + joint, pivot, basis(up, yaw), {.38, span / up.norm(), .38}};
    };
    if (segment == "hip")
        return limb("hip", "knee", 1.362, sign * .125);
    if (segment == "knee") {
        if (name.starts_with("Knee ") || has({"Knee Armor", "Knee inset", "Knee latch", " tine"}))
            joint = "Knee linkage";
        return limb("knee", "ankle", 2.29, sign * .125);
    }
    if (segment == "shoulder")
        return limb("shoulder", "elbow", .743);
    return limb("elbow", "wrist", .957);
}

void transform(File &f, const J &attrs, const Frame &frame) {
    for (string key : {"POSITION", "NORMAL", "TANGENT"}) {
        if (key == "TANGENT" && !attrs.contains(key))
            continue;
        size_t id = attrs.at(key);
        // Preserve tangent handedness. Normals use the inverse transpose.
        auto apply = [&](auto values) {
            Vec lo = Vec::Constant(INFINITY), hi = -lo;
            for (auto &v : values) {
                Vec local(v[0], v[1], v[2]);
                if (key == "POSITION")
                    local -= frame.pivot;
                local = frame.axes * local;
                if (key == "NORMAL")
                    local = local.cwiseQuotient(frame.scale);
                else
                    local = local.cwiseProduct(frame.scale);
                if (key == "POSITION")
                    local += frame.inset;
                else
                    local.normalize();
                check(local.allFinite(), "Invalid transformed attribute");
                for (int k = 0; k < 3; k++) {
                    v[k] = local[k];
                    lo[k] = std::min<double>(lo[k], v[k]);
                    hi[k] = std::max<double>(hi[k], v[k]);
                }
            }
            f.replace(id, values);
            if (key == "POSITION") {
                auto &a = f.doc.at("accessors").at(id);
                a["min"] = {lo.x(), lo.y(), lo.z()};
                a["max"] = {hi.x(), hi.y(), hi.z()};
            }
        };
        if (key == "TANGENT")
            apply(f.values<V4>(id, "VEC4"));
        else
            apply(f.values<V3>(id, "VEC3"));
    }
}

template <class T> size_t batch(File &f, size_t id, const std::vector<T> &rows) {
    J a = f.doc.at("accessors").at(id),
      v = f.doc.at("bufferViews").at(a.at("bufferView").get<size_t>());
    align(f.data);
    v["byteOffset"] = f.data.size();
    v["byteLength"] = rows.size() * sizeof(T);
    for (const auto &row : rows)
        put(f.data, row);
    a["byteOffset"] = 0;
    a["count"] = rows.size();
    a["bufferView"] = f.add("bufferViews", v);
    if constexpr (std::is_same_v<T, uint32_t>)
        a["componentType"] = 5125;
    return f.add("accessors", a);
}

// Split complete triangles at the two shoulder seams. Gather each vertex's
// attributes with the same remap so UV islands and hard edges stay intact.
void shoulders(File &f, Parents &parent) {
    auto &nodes = f.doc.at("nodes");
    auto &meshes = f.doc.at("meshes");
    for (size_t i = 0, n = nodes.size(); i < n; ++i) {
        J node = nodes[i];
        if (!node.at("name").get<string>().starts_with("Torso /"))
            continue;
        size_t mid = node.at("mesh");
        J mesh = meshes.at(mid), p = mesh.at("primitives").at(0);
        auto ids = f.values<uint32_t>(p.at("indices"), "SCALAR");
        auto pos = f.values<V3>(p.at("attributes").at("POSITION"), "VEC3");
        std::map<string, std::vector<uint32_t>> groups;
        std::vector<string> order;
        for (size_t j = 0; j < ids.size(); j += 3) {
            bool left = true, right = true;
            for (size_t k = 0; k < 3; ++k) {
                auto v = pos.at(ids.at(j + k));
                left &= v[1] > 14.5 && v[0] > 2.1;
                right &= v[1] > 14.5 && v[0] < -2.1;
            }
            string side = left ? "Left" : right ? "Right" : "";
            if (!groups.contains(side))
                order.push_back(side);
            groups[side].insert(groups[side].end(), ids.begin() + j, ids.begin() + j + 3);
        }
        if (order == std::vector<string>{""})
            continue;
        for (const auto &side : order) {
            std::map<uint32_t, uint32_t> remap;
            std::vector<uint32_t> keys, indices;
            for (auto id : groups.at(side)) {
                auto [it, fresh] = remap.emplace(id, keys.size());
                if (fresh)
                    keys.push_back(id);
                indices.push_back(it->second);
            }
            J part = p;
            for (auto &[key, index] : part.at("attributes").items()) {
                auto gather = [&](auto src) {
                    decltype(src) rows;
                    for (auto id : keys)
                        rows.push_back(src.at(id));
                    index = batch(f, index, rows);
                };
                if (key == "TANGENT")
                    gather(f.values<V4>(index, "VEC4"));
                else if (key == "TEXCOORD_0")
                    gather(f.values<V2>(index, "VEC2"));
                else
                    gather(f.values<V3>(index, "VEC3"));
            }
            part["indices"] = batch(f, p.at("indices"), indices);
            string name = mesh.at("name");
            name =
                (side.empty() ? "Torso" : side + " Shoulder overlay") + name.substr(name.rfind(" / "));
            J body = {{"name", name}, {"primitives", J::array({part})}};
            if (side == order.front()) {
                nodes[i]["name"] = name;
                meshes[mid] = body;
            } else {
                parent[nodes.size()] = parent.at(i);
                node["name"] = name;
                node["mesh"] = f.add("meshes", body);
                nodes.push_back(node);
            }
        }
    }
}

// Retain animated pivots and their ancestors, then compact the dependent
// index spaces in order, preserving shared timelines and texture views.
void compact(File &f) {
    auto &d = f.doc;
    std::vector<J *> refs;
    auto keep = [&](string key, std::set<size_t> ids = {}) {
        for (auto ref : refs)
            ids.insert(ref->get<size_t>());
        J list = J::array();
        std::map<size_t, size_t> remap;
        for (auto i : ids) {
            remap[i] = list.size();
            list.push_back(std::move(d.at(key).at(i)));
        }
        for (auto ref : refs)
            *ref = remap.at(ref->get<size_t>());
        refs.clear();
        d.at(key) = std::move(list);
    };
    auto &nodes = d.at("nodes");
    std::set<size_t> live;
    for (auto &clip : d.at("animations"))
        for (auto &c : clip.at("channels")) {
            auto &id = c.at("target").at("node");
            live.insert(id.get<size_t>());
            refs.push_back(&id);
        }
    for (auto &scene : d.at("scenes"))
        for (auto &id : scene.at("nodes"))
            refs.push_back(&id);
    for (size_t i = nodes.size(); i-- > 0;) {
        auto &node = nodes[i];
        J children = J::array();
        if (node.contains("children"))
            for (size_t id : node.at("children"))
                if (live.contains(id))
                    children.push_back(id);
        if (!children.empty() || node.contains("mesh"))
            live.insert(i);
        if (children.empty())
            node.erase("children");
        else {
            node["children"] = children;
            for (auto &id : node.at("children"))
                refs.push_back(&id);
        }
    }
    keep("nodes", live);
    for (auto &node : nodes)
        if (node.contains("mesh"))
            refs.push_back(&node.at("mesh"));
    keep("meshes");
    for (auto &m : d.at("meshes"))
        for (auto &p : m.at("primitives"))
            refs.push_back(&p.at("material"));
    keep("materials");
    for (auto &m : d.at("meshes"))
        for (auto &p : m.at("primitives")) {
            refs.push_back(&p.at("indices"));
            for (auto &v : p.at("attributes"))
                refs.push_back(&v);
        }
    for (auto &clip : d.at("animations"))
        for (auto &s : clip.at("samplers"))
            for (auto key : {"input", "output"})
                refs.push_back(&s.at(key));
    keep("accessors");
    for (auto key : {"accessors", "images"})
        for (auto &a : d.at(key))
            refs.push_back(&a.at("bufferView"));
    keep("bufferViews");
    Bytes data;
    for (size_t i = 0; i < d.at("bufferViews").size(); ++i) {
        auto bytes = f.view(i);
        align(data);
        d.at("bufferViews")[i]["byteOffset"] = data.size();
        data.insert(data.end(), bytes.begin(), bytes.end());
    }
    f.data = std::move(data);
}
} // namespace

void bindKit(File f, File controller, const Path &output) {
    auto &d = f.doc;
    auto &old = controller.doc;
    auto &rig = old.at("nodes");
    std::map<string, size_t> bones;
    std::map<size_t, size_t> imported;
    auto copy = [&](size_t index) {
        if (!imported.contains(index)) {
            J a = old.at("accessors").at(index),
              v = old.at("bufferViews").at(a.at("bufferView").get<size_t>());
            auto bytes = controller.view(a.at("bufferView"));
            align(f.data);
            v["byteOffset"] = f.data.size();
            f.data.insert(f.data.end(), bytes.begin(), bytes.end());
            a["bufferView"] = f.add("bufferViews", v);
            imported[index] = f.add("accessors", a);
        }
        return imported.at(index);
    };
    const std::set<string> props = {"Coupler", "Grip",        "Breech",       "Receiver",
                                    "Barrel",  "Muzzle band", "Emitter",      "Muzzle",
                                    "Sight",   "Rangefinder", "Sight bracket"};
    for (size_t i = 0; i < rig.size(); ++i) {
        auto &node = rig[i];
        string name = node.at("name");
        bones[name] = i;
        if (!node.contains("mesh"))
            continue;
        size_t id = node.at("mesh");
        node.erase("mesh");
        if (!name.starts_with("Contact ") && !name.starts_with("Cooling rib ") && !props.contains(name))
            continue;
        J mesh = old.at("meshes").at(id);
        for (auto &p : mesh.at("primitives")) {
            p.at("indices") = copy(p.at("indices"));
            for (auto &attr : p.at("attributes"))
                attr = copy(attr);
            p.at("material") =
                f.add("materials", old.at("materials").at(p.at("material").get<size_t>()));
        }
        node["mesh"] = f.add("meshes", mesh);
    }
    for (auto &clip : old.at("animations"))
        for (auto &s : clip.at("samplers"))
            for (auto key : {"input", "output"})
                s.at(key) = copy(s.at(key));
    d["animations"] = old.at("animations");
    d["scenes"] = old.at("scenes");
    auto &nodes = d.at("nodes");
    auto parent = parents(nodes);
    shoulders(f, parent);
    std::map<string, Vec> pivots;
    for (size_t i = 0; i < nodes.size(); ++i)
        if (nodes[i].contains("mesh")) {
            auto t = nodes[i].at("translation").get<std::array<double, 3>>();
            pivots[parent.at(i)] = -Vec(t.data());
        }
    for (size_t i = 0; i < nodes.size(); ++i) {
        const auto &n = nodes[i];
        string name = n.at("name");
        if (!n.contains("mesh") || (bones.contains("Projector") &&
                                    (name.starts_with("Shield /") || name.starts_with("Rifle /"))))
            continue;
        auto mapping = frame(parent.at(i), name, pivots);
        for (auto &p : d.at("meshes").at(n.at("mesh").get<size_t>()).at("primitives"))
            transform(f, p.at("attributes"), mapping);
        rig.at(bones.at(mapping.driver))["children"].push_back(rig.size());
        rig.push_back({{"name", "Kit " + name},
                       {"mesh", n.at("mesh")},
                       {"extras", {{"driver", mapping.driver}}}});
    }
    nodes = std::move(rig);
    auto &gen = d.at("asset").at("generator");
    gen = gen.get<string>() + " + Walking rigid bind";
    compact(f);
    f.save(output);
}
} // namespace glb
