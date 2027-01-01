#include "Export.hpp"
#include "LastStand.hpp"
#include "Plant.hpp"
#include "Primitives.hpp"
#include "Scenarios.hpp"
#include "robert.hpp"
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {
// Send named finishes across the exporter boundary. Enum ordinals are
// internal and must never act as indices into a separate material table.
const char *finishName(Finish value) {
    switch (value) {
    case Finish::Paint:
        return "paint";
    case Finish::Metal:
        return "metal";
    case Finish::Frame:
        return "frame";
    case Finish::Sensor:
        return "sensor";
    case Finish::Rubber:
        return "rubber";
    }
    throw std::invalid_argument("Unknown finish");
}

// Depth-first stream: name, transform/material header, then one position
// and one normal per triangle corner. Local transforms preserve all pivots.
void emit(const ModelNode &node, int parent, int &next, glb::Export *out) {
    const int index = next++;
    const auto q = Quaternionf(rotationMatrix(node.rotation).topLeftCorner<3, 3>()).normalized();
    Vector3f pos = node.position;
    if (parent < 0)
        pos.y() -= groundPlane;
    if (out)
        out->node(node, parent, pos, q, finishName(node.finish));
    else {
        std::cout << node.name << '\n'
                  << parent << ' ' << pos.transpose() << ' ' << q.coeffs().transpose() << ' '
                  << node.color.transpose() << ' ' << finishName(node.finish) << ' ' << node.mesh.size()
                  << '\n';
        for (const auto &t : node.mesh)
            for (int i = 0; i < 3; ++i)
                std::cout << t.v[i].head<3>().transpose() << ' ' << t.normal[i].transpose() << '\n';
    }
    for (const auto &child : node.children)
        emit(*child, index, next, out);
}

// Use the same preorder indices as the geometry stream, sampling only
// pivots. The static mesh vertices stay local to the animated hierarchy.
void pose(const ModelNode &node, int &next, glb::Export *out, float beam = 0) {
    const int id = next++;
    if (!node.hasGeometry) {
        Vector3f p = node.position;
        if (id == 0)
            p.y() -= groundPlane;
        const auto q = Quaternionf(rotationMatrix(node.rotation).topLeftCorner<3, 3>()).normalized();
        if (out)
            out->sample(id, p, q,
                        node.name == "Robert Muzzle" ? std::optional<float>(beam) : std::nullopt);
        else {
            std::cout << id << ' ' << p.transpose() << ' ' << q.coeffs().transpose();
            if (node.name == "Robert Muzzle")
                std::cout << ' ' << beam;
            std::cout << '\n';
        }
    }
    for (const auto &child : node.children)
        pose(*child, next, out, beam);
}

bool clip(glb::Export *out, const char *name, bool turn, PlantConfig config = {}, int failure = -1) {
    if (!initialize_walk())
        return false;
    configure_plant(config);
    if (out)
        out->start(name, motion::hz);
    else
        std::cout << "clip " << name << " " << motion::hz << "\n";
    const int last = failure < 0 ? motion::ticks : scenarios::ticks;
    for (int tick = 0; tick <= last; ++tick) {
        int next = 0;
        pose(current_robot(), next, out);
        if (tick == last)
            break;
        if (failure >= 0) {
            scenarios::step(scenarios::Case(failure), tick);
            continue;
        }
        const auto m = motion::input(tick, turn);
        update_model(m.dx, m.dz, 1.f / motion::hz, m.sprint);
    }
    return bool(std::cout);
}
} // namespace

static int generate(std::string mode, glb::Export *out) {
    std::cout << std::setprecision(9);
    if (mode == "--last-stand") {
        LastStand scene;
        int next = 0;
        // A GLB viewer has no film-space bloom. Add a short emissive
        // cylinder rooted at the muzzle and animate its scale instead.
        auto tip = scene.part("Muzzle");
        tip->mesh = radialPart(.052f, .055f, 3.6f, 16);
        for (auto &face : tip->mesh)
            for (auto &v : face.v)
                v.y() -= 1.8f;
        tip->finish = Finish::Sensor;
        tip->color = {255, 157, 118};
        emit(*scene.rig, -1, next, out);
        return std::cout ? 0 : 1;
    }
    if (mode == "--last-stand-clip") {
        LastStand scene;
        if (out)
            out->start("LastStand", LastStand::hz);
        else
            std::cout << "clip LastStand " << LastStand::hz << "\n";
        for (int i = 0; i <= LastStand::ticks; i++) {
            int next = 0;
            pose(*scene.rig, next, out, scene.beam());
            scene.advance();
        }
        return std::cout ? 0 : 1;
    }
    if (mode == "--clips") {
        if (!clip(out, "Sprint", false) || !clip(out, "Pivot", true) ||
            !clip(out, "SoftGround", false, {Terrain::Clay}) ||
            !clip(out, "ReducedPower", false, {Terrain::Deck, .25f, 0.f}))
            return 1;
        for (int i = 0; i < 4; ++i)
            if (!clip(out, scenarios::names[i], false, {}, i))
                return 1;
        return 0;
    }
    if (!mode.empty())
        return 2;
    if (!initialize_walk())
        return 1;
    int next = 0;
    emit(current_robot(), -1, next, out);
    return std::cout ? 0 : 1;
}

int main(int argc, char **argv) try {
    bool kit = false, validate = false;
    std::string mode;
    std::optional<glb::Path> path;
    for (int i = 1; i < argc; i++) {
        std::string arg = argv[i];
        if (arg == "--kit")
            kit = true;
        else if (arg == "--check")
            validate = true;
        else if (arg == "--output" && !path && i + 1 < argc)
            path = argv[++i];
        else if (mode.empty() && (arg == "--motion" || arg == "--last-stand" ||
                                  arg == "--last-stand-clip" || arg == "--clips"))
            mode = arg;
        else
            throw std::runtime_error("Invalid export arguments");
    }
    if (!path && !validate) {
        use_model07(kit);
        return generate(mode, nullptr);
    }
    bool film = mode == "--last-stand", motion = mode == "--motion";
    glb::check(!(path && validate) && (mode.empty() || film || motion),
               "Usage: export_model [--kit] [--motion | --last-stand] (--check | --output FILE)");
    // Keep the reference preorder IDs. Only the contact simulation uses fitted armour.
    glb::Export out;
    glb::check(generate(film ? mode : "", &out) == 0, "Cannot build rig");
    if (film || motion) {
        use_model07(kit);
        glb::check(generate(film ? "--last-stand-clip" : "--clips", &out) == 0, "Cannot sample rig");
        out.flush();
    }
    if (validate)
        out.validate(motion, film);
    else
        out.f.save(*path);
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
