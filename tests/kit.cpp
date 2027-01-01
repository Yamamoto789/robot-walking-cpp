#include "Scenarios.hpp"
#include "Studio.hpp"
#include "robert.hpp"
#include <iostream>
#include <stdexcept>

namespace {
void require(bool ok, const char* why) {
    if (!ok)
        throw std::runtime_error(why);
}
const ModelNode& driver(const std::string& name) {
    auto* n = findNodeByName(const_cast<ModelNode*>(&current_robot()), "Robert " + name);
    require(n && n->kit && !n->mesh.empty(), "Missing rigid kit attachment");
    return *n;
}
size_t count() {
    std::vector<Triangle> faces;
    collectRobertMeshes(&current_robot(), Matrix4f::Identity(), faces);
    return faces.size();
}
} // namespace
int main() {
    use_model07(true);
    require(initialize_walk(), "init");
    const auto armed = count();
    require(armed == 96598, "Incomplete kit");
    for (auto name : {"Head", "Left Pauldron pivot", "Left Skirt Hinge", "Left Knee linkage",
                      "Right Toe axis", "Left Wrist Joint", "Pack mount"})
        driver(name);
    require(!driver("Right Wrist Joint").equipmentMesh.empty(), "rifle");
    require(!driver("Left Elbow Joint").equipmentMesh.empty(), "shield");
    set_equipment(false);
    const auto unarmed = count();
    require(unarmed < armed && unarmed > 60000, "unarmed");
    set_equipment(true);
    require(count() == armed, "equipment toggle changed model");
    float low = 1, high = -1;
    for (int i = 0; i < motion::ticks; i++) {
        auto m = motion::input(i, false);
        update_model(m.dx, m.dz, 1.f / motion::hz, m.sprint);
        if (i % 6)
            continue;
        float y = 10;
        for (auto side : {"Right Toe axis", "Left Toe axis"}) {
            const auto& shoe = driver(side);
            auto pose = jointPose(&shoe);
            for (const auto& tri : shoe.mesh)
                for (const auto& v : tri.v)
                    y = std::min(y, pose.row(1).dot(v) - groundPlane);
        }
        low = std::min(low, y);
        high = std::max(high, y);
    }
    std::cout << armed << " / " << unarmed << " triangles, tread range " << low << " to " << high
              << std::endl;
    require(std::abs(low) < .001f && high > .001f, "ground or flight");
    require(initialize_walk(), "restart");
    for (int i = 0; i < scenarios::ticks; i++)
        scenarios::step(scenarios::SectionLoss, i);
    const auto& p = current_plant();
    std::cout << "fragment travel " << p.fragmentTravel << " m" << std::endl;
    require(p.detached && p.fragmentTravel > 2 && p.clearance >= -.0001f, "panel release or collision");
}
