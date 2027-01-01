#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace {
using Path = std::filesystem::path;
using Bytes = std::vector<unsigned char>;
void require(bool condition, const char *error) {
    if (!condition)
        throw std::runtime_error(error);
}
Bytes read(const Path &path, size_t expected) {
    require(std::filesystem::file_size(path) == expected, "Incorrect media length");
    std::ifstream in(path, std::ios::binary);
    Bytes b(expected);
    require(bool(in.read(reinterpret_cast<char *>(b.data()), expected)), "Cannot read media");
    return b;
}
void film(const Path &root) {
    constexpr size_t size = 160 * 120 * 3;
    auto frame = [&](int n) {
        return read(root / (std::to_string(n) + ".rgb"), n == 245 ? 2 * size : size);
    };
    for (int n : {12, 44, 68, 104, 132, 174, 223, 265}) {
        auto rgb = frame(n);
        auto [lo, hi] = std::minmax_element(rgb.begin(), rgb.end());
        require(*lo < 70 && *hi > 180, "Missing backdrop or armour");
        int blue = 0;
        for (size_t i = 0; i < size; i += 3)
            blue += rgb[i + 2] - rgb[i];
        if (n == 12)
            require(blue > 0, "Missing cool hangar light");
        if (n == 265)
            require(blue < 0, "Missing fire behind the beam");
    }
    auto range = frame(245);
    require(std::equal(range.begin() + size, range.end(), frame(246).begin()), "Range changed shot");
    require(frame(172) == frame(173) && frame(173) != frame(174), "Incorrect two-frame hold");
    require(frame(54) != frame(55) && frame(252) != frame(253), "Missing impact or firing exposure");
}
void sound(const Path &root) {
    constexpr int rate = 48000, bytes = 11 * rate * 4;
    auto wav = read(root / "effects.wav", 44 + bytes);
    auto word = [&](int i) { return int(wav[i]) + 256 * wav[i + 1]; };
    auto dword = [&](int i) { return word(i) + 65536u * word(i + 2); };
    auto tag = [&](int i, std::string_view s) {
        return std::equal(s.begin(), s.end(), wav.begin() + i);
    };
    require(tag(0, "RIFF") && tag(8, "WAVEfmt ") && tag(36, "data") && dword(4) == 36 + bytes &&
                dword(16) == 16 && dword(40) == bytes,
            "Invalid RIFF");
    require(word(20) == 1 && word(22) == 2 && dword(24) == rate && dword(28) == 4 * rate &&
                word(32) == 4 && word(34) == 16,
            "Expected stereo 48 kHz PCM16");
    auto rms = [&](int ms, int channel) {
        double power = 0;
        for (int i = ms * 48; i < (ms + 50) * 48; i++) {
            auto sample = static_cast<int16_t>(word(44 + i * 4 + 2 * channel));
            power += double(sample) * sample;
        }
        return std::sqrt(power / 2400);
    };
    for (int ch : {0, 1}) {
        require(rms(1800, ch) > 3500 && rms(8400, ch) > 3500, "Missing impact or firing sound");
        require(rms(8320, ch) < .35 * rms(8400, ch), "Missing pre-shot dip");
    }
    require(rms(1000, 0) != rms(1000, 1), "Missing stereo pan");
}
} // namespace
int main(int argc, char **argv) try {
    require(argc == 3, "Expected mode and path");
    if (std::string_view(argv[1]) == "film")
        film(argv[2]);
    else
        sound(argv[2]);
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
