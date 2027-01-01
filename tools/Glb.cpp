#include "Glb.hpp"
namespace glb {
File File::read(const Path &path) {
    std::ifstream in(path, std::ios::binary);
    check(bool(in), "Cannot read " + path.string());
    auto word = [&]() {
        uint32_t n;
        in.read(reinterpret_cast<char *>(&n), 4);
        check(bool(in), "Truncated GLB");
        return n;
    };
    check(word() == 0x46546c67 && word() == 2, "Expected GLB 2.0");
    auto size = word();
    check(size == std::filesystem::file_size(path) && size >= 28, "Incorrect GLB size");
    auto length = word();
    check(word() == 0x4e4f534a && length <= size - 28, "Bad JSON chunk");
    string json(length, ' ');
    in.read(json.data(), length);
    auto n = word();
    check(word() == 0x004e4942 && n == size - 28 - length, "Bad BIN chunk");
    File f{J::parse(json), Bytes(n)};
    in.read(reinterpret_cast<char *>(f.data.data()), n);
    check(bool(in), "Truncated BIN chunk");
    return f;
}
void File::save(const Path &path) const {
    J header = doc;
    header["buffers"] = J::array({J{{"byteLength", data.size()}}});
    auto text = header.dump();
    while (text.size() % 4)
        text.push_back(' ');
    size_t padding = (4 - data.size() % 4) % 4;
    auto size = 28 + text.size() + data.size() + padding;
    check(size <= UINT32_MAX, "GLB too large");
    std::ofstream file(path, std::ios::binary | std::ios::noreplace);
    check(bool(file), "Choose a new output path");
    auto word = [&](uint32_t n) { file.write(reinterpret_cast<const char *>(&n), 4); };
    word(0x46546c67);
    word(2);
    word(size);
    word(text.size());
    word(0x4e4f534a);
    file.write(text.data(), text.size());
    word(data.size() + padding);
    word(0x004e4942);
    file.write(reinterpret_cast<const char *>(data.data()), data.size());
    file.write("\0\0\0", padding);
    file.close();
    check(bool(file), "GLB write failed");
}
std::span<const unsigned char> File::view(size_t index) const {
    const auto &v = doc.at("bufferViews").at(index);
    size_t offset = v.value("byteOffset", size_t{}), n = v.at("byteLength");
    check(v.at("buffer") == 0 && !v.contains("byteStride") && offset <= data.size() &&
              n <= data.size() - offset,
          "Expected packed GLB data");
    return std::span(data).subspan(offset, n);
}
Parents parents(const J &nodes) {
    Parents result;
    for (const auto &n : nodes)
        if (n.contains("children"))
            for (size_t i : n.at("children")) {
                check(i < nodes.size() && result.emplace(i, n.at("name").get<string>()).second,
                      "Invalid GLB hierarchy");
            }
    return result;
}
} // namespace glb
