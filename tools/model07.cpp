#include "Glb.hpp"
#include <png.h>
namespace glb {
namespace {
// The CPU reader expects three RGB8 texture maps following the triangle records.
void atlas(const File &f, size_t id, std::ostream &out) {
    auto bytes = f.view(f.doc.at("images").at(id).at("bufferView"));
    png_image img{};
    img.version = PNG_IMAGE_VERSION;
    std::unique_ptr<png_image, decltype(&png_image_free)> guard(&img, png_image_free);
    check(png_image_begin_read_from_memory(&img, bytes.data(), bytes.size()), "Bad texture PNG");
    check(img.width >= 2 && img.height >= 2 && img.width <= 8192 && img.height <= 8192 &&
              img.format == PNG_FORMAT_RGB,
          "Expected RGB8 atlas");
    Bytes rgb(PNG_IMAGE_SIZE(img));
    check(png_image_finish_read(&img, nullptr, rgb.data(), 0, nullptr), "Cannot decode texture");
    out.write(reinterpret_cast<const char *>(&img.width), 4);
    out.write(reinterpret_cast<const char *>(&img.height), 4);
    out.write(reinterpret_cast<const char *>(rgb.data()), rgb.size());
}
} // namespace
void writeCache(const File &f, const Path &path) {
    const auto &d = f.doc;
    std::ofstream out(path, std::ios::binary);
    check(bool(out), "Cannot open model cache");
    auto write = [&](const auto &v) { out.write(reinterpret_cast<const char *>(&v), sizeof(v)); };
    const auto &nodes = d.at("nodes");
    auto bound = [](const J &n) { return n.contains("extras") && n.at("extras").contains("driver"); };
    uint32_t count = std::count_if(nodes.begin(), nodes.end(), bound);
    check(count > 0, "No bound meshes");
    out.write("M07B", 4);
    write(count);
    for (const auto &node : nodes) {
        if (!bound(node))
            continue;
        string name = node.at("name"), driver = node.at("extras").at("driver");
        std::array<char, 64> field{};
        check(driver.size() < field.size(), "Driver name too long");
        std::copy(driver.begin(), driver.end(), field.begin());
        const auto &primitives = d.at("meshes").at(node.at("mesh").get<size_t>()).at("primitives");
        check(primitives.size() == 1, "Expected one primitive per kit node");
        const auto &p = primitives.at(0);
        const auto &mat = d.at("materials").at(p.at("material").get<size_t>());
        const auto &pbr = mat.at("pbrMetallicRoughness");
        const auto &attr = p.at("attributes");
        auto pos = f.values<V3>(attr.at("POSITION"), "VEC3");
        auto normal = f.values<V3>(attr.at("NORMAL"), "VEC3");
        auto indices = f.values<uint32_t>(p.at("indices"), "SCALAR");
        bool textured = pbr.contains("baseColorTexture");
        std::vector<V2> uv;
        if (textured)
            uv = f.values<V2>(attr.at("TEXCOORD_0"), "VEC2");
        std::array<uint8_t, 3> solid{};
        for (size_t i = 0; i < 3; ++i) {
            double x =
                pbr.contains("baseColorFactor") ? pbr.at("baseColorFactor").at(i).get<double>() : 1;
            check(x >= 0 && x <= 1, "Invalid colour");
            solid[i] =
                std::nearbyint(255 * (x > .0031308 ? 1.055 * std::pow(x, 1 / 2.4) - .055 : 12.92 * x));
        }
        string kind = mat.at("name");
        uint8_t finish = kind == "metal" ? 1 : kind == "frame" ? 2 : kind == "rubber" ? 4 : 0;
        if (mat.contains("emissiveFactor"))
            for (double c : mat.at("emissiveFactor"))
                if (c != 0)
                    finish = 3;
        check(indices.size() % 3 == 0, "Incomplete triangle");
        write(field);
        write(finish);
        write(uint8_t(name.starts_with("Kit Rifle /") || name.starts_with("Kit Shield /")));
        write(uint8_t(textured));
        write(uint32_t(indices.size() / 3));
        for (auto i : indices) {
            write(pos.at(i));
            write(normal.at(i));
            write(textured ? uv.at(i) : V2{});
            write(solid);
        }
    }
    for (int i = 0; i < 3; ++i)
        atlas(f, i, out);
    out.close();
    check(bool(out), "Cache write failed");
}
} // namespace glb
int main(int argc, char **argv) try {
    using namespace glb;
    if (argc == 4 && string(argv[1]) == "--cache") {
        check(!std::filesystem::exists(argv[3]) || !std::filesystem::equivalent(argv[2], argv[3]),
              "Output must differ from source");
        writeCache(File::read(argv[2]), argv[3]);
    } else if (argc == 5 && string(argv[1]) == "--bind")
        bindKit(File::read(argv[2]), File::read(argv[3]), argv[4]);
    else
        throw std::runtime_error("Usage: model07 --cache model.glb cache.bin | --bind inspection.glb "
                                 "controller.glb output.glb");
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
