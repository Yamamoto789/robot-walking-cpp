#pragma once
// Shared container for the project's rigid, tightly packed GLB layouts.
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <span>
#include <stdexcept>
#include <string_view>
#include <type_traits>
#include <vector>
namespace glb {
using J = nlohmann::ordered_json;
using Bytes = std::vector<unsigned char>;
using Path = std::filesystem::path;
using std::string;
static_assert(std::endian::native == std::endian::little);
inline void check(bool valid, const string &what) {
    if (!valid)
        throw std::runtime_error(what);
}
inline void align(Bytes &dst) {
    while (dst.size() % 4)
        dst.push_back(0);
}
template <class T> void put(Bytes &b, const T &value) {
    static_assert(std::is_trivially_copyable_v<T>);
    auto p = reinterpret_cast<const unsigned char *>(&value);
    b.insert(b.end(), p, p + sizeof(T));
}
struct File {
    J doc;
    Bytes data;
    static File read(const Path &);
    void save(const Path &) const;
    size_t add(const string &key, J value) {
        auto &list = doc[key];
        list.push_back(std::move(value));
        return list.size() - 1;
    }
    std::span<const unsigned char> view(size_t index) const;
    template <class T> std::vector<T> values(size_t index, const string &type) const {
        const auto &a = doc.at("accessors").at(index);
        auto bytes = view(a.at("bufferView"));
        size_t offset = a.value("byteOffset", size_t{}), count = a.at("count");
        int component = a.at("componentType");
        check(a.at("type") == type && !a.contains("sparse") && offset <= bytes.size(), "Bad accessor");
        std::vector<T> result;
        check(count > 0, "Empty accessor");
        if constexpr (std::is_same_v<T, uint32_t>) {
            if (component == 5123) {
                check(count <= (bytes.size() - offset) / 2, "Truncated indices");
                for (size_t i = 0; i < count; ++i) {
                    uint16_t v;
                    std::memcpy(&v, bytes.data() + offset + 2 * i, 2);
                    result.push_back(v);
                }
                return result;
            }
            check(component == 5125, "Expected unsigned indices");
        } else
            check(component == 5126, "Expected float attribute");
        check(count <= (bytes.size() - offset) / sizeof(T), "Truncated accessor");
        result.resize(count);
        std::memcpy(result.data(), bytes.data() + offset, count * sizeof(T));
        return result;
    }
    template <class T> void replace(size_t id, const std::vector<T> &values) {
        auto &a = doc.at("accessors").at(id);
        auto bytes = view(a.at("bufferView"));
        size_t offset = a.value("byteOffset", size_t{});
        check(offset <= bytes.size() && values.size() <= (bytes.size() - offset) / sizeof(T),
              "Invalid attribute span");
        std::memcpy(data.data() + (bytes.data() - data.data()) + offset, values.data(),
                    values.size() * sizeof(T));
    }
};
using V2 = std::array<float, 2>;
using V3 = std::array<float, 3>;
using V4 = std::array<float, 4>;
using Parents = std::map<size_t, string>;
Parents parents(const J &nodes);
void bindKit(File source, File controller, const Path &output);
void writeCache(const File &, const Path &);
} // namespace glb
