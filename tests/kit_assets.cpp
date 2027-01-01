// Exercise the files served by Pages, including their joint and paint contracts.
#include "Glb.hpp"
using namespace glb;

void inspect(const File &f, bool film) {
    const auto &d = f.doc;
    const auto &nodes = d.at("nodes");
    auto parent = parents(nodes);
    std::map<string, std::vector<string>> groups;
    for (size_t i = 0; i < nodes.size(); i++) {
        const auto &n = nodes[i];
        if (!n.contains("extras") || !n.at("extras").contains("driver"))
            continue;
        check(parent.at(i) == n.at("extras").at("driver").get<string>(), "Driver mismatch");
        groups[parent.at(i)].push_back(n.at("name").get<string>());
    }
    auto attached = [&](string joint, string prefix, bool expected = true) {
        const auto &parts = groups.at(joint);
        check(std::any_of(parts.begin(), parts.end(),
                          [&](const string &s) { return s.starts_with(prefix); }) == expected,
              "Unexpected loadout for " + prefix);
    };
    attached("Head", "Kit Head /");
    attached("Left Knee linkage", "Kit Left Knee Armor");
    attached("Left Skirt Hinge", "Kit Waist L /");
    attached("Left Pauldron pivot", "Kit Transfers L /");
    attached("Right Toe axis", "Kit Right Sole");
    attached("Right Wrist Joint", "Kit Finger R");
    attached("Left Elbow Joint", "Kit Shield /", !film);
    attached("Right Wrist Joint", "Kit Rifle /", !film);
    for (const auto &mesh : d.at("meshes"))
        for (const auto &p : mesh.at("primitives")) {
            const auto &mat = d.at("materials").at(p.at("material").get<size_t>());
            if (mat.at("pbrMetallicRoughness").contains("baseColorTexture"))
                check(p.at("attributes").contains("TANGENT") && mat.contains("normalTexture"),
                      "Missing paint basis");
        }
    std::map<string, const J *> clips;
    for (const auto &c : d.at("animations"))
        clips.emplace(c.at("name").get<string>(), &c);
    check(clips.size() == (film ? 1 : 8), "Clip count");
    std::set<std::pair<string, string>> required;
    if (film)
        required = {{"Head", "translation"}, {"Muzzle", "scale"}};
    else
        required = {{"Left Knee linkage", "translation"}};
    for (const auto &c : clips.at(film ? "LastStand" : "SectionLoss")->at("channels")) {
        const auto &t = c.at("target");
        required.erase({nodes.at(t.at("node").get<size_t>()).at("name").get<string>(),
                        t.at("path").get<string>()});
    }
    check(required.empty(), "Missing separation or discharge track");
}
int main(int argc, char **argv) try {
    check(argc == 2, "Expected asset directory");
    inspect(File::read(Path(argv[1]) / "Model-07.glb"), false);
    inspect(File::read(Path(argv[1]) / "Model-07-Last-Stand.glb"), true);
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
