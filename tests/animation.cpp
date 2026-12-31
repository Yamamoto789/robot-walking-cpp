#include "Walk.hpp"
#include <algorithm>
#include <chrono>
#include <iostream>
#include <string>

int main(int argc, char** argv) {
    if (!initialize_walk()) return 1;
    if (argc == 2 && std::string(argv[1]) == "--benchmark") {
        // Match the fixed pose and warm-up used for the original CPU baseline.
        for (int i = 0; i < 60; ++i) update_model(1, 1, 1.f / 60);
        for (int i = 0; i < 5; ++i) rasterize_model();
        const auto start = std::chrono::steady_clock::now();
        for (int i = 0; i < 30; ++i) rasterize_model();
        const auto elapsed = std::chrono::steady_clock::now() - start;
        std::cout << std::chrono::duration<double, std::milli>(elapsed).count() / 30
                  << " ms/frame\n";
        return 0;
    }

    // Exercise idle, diagonal movement, sprinting, reversal and stopping.
    for (int i = 0; i < 1200; ++i) {
        float d = (i < 30 || i >= 1000) ? 0.f : (i < 330 ? 1.f : -1.f);
        update_model(d, d, 1.f / 60, i >= 185);
        if (i % 60 && i != 1199) continue;
        const auto& frame = rasterize_model();
        if (frame.size() != 700 * 700) return 2;
        if (std::any_of(frame.begin(), frame.end(), [](const auto& p) { return !p.allFinite(); }))
            return 3;
        if (std::all_of(frame.begin(), frame.end(), [&](const auto& p) { return p.maxCoeff() < 150; }))
            return 4;
    }
}
