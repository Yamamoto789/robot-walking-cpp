#include "Scenarios.hpp"
#include "robert.hpp"
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
#include <algorithm>
#include <fstream>
#include <iostream>

namespace {
// Convert the live framebuffer once per exposure and stream it to the encoder.
// No intermediate movie frames or graphics context are required.
bool write_frame(std::ostream& out, int repeats = 1) {
    const auto& pixels = rasterize_model();
    std::vector<unsigned char> bytes;
    bytes.reserve(pixels.size() * 3);
    for (const auto& c : pixels)
        for (int j = 0; j < 3; ++j)
            bytes.push_back(static_cast<unsigned char>(std::clamp(c[j], 0.f, 255.f)));
    for (int i = 0; i < repeats; ++i)
        if (!out.write(reinterpret_cast<const char*>(bytes.data()), bytes.size())) return false;
    return true;
}

// Record two separate physical failure scenarios for the README.
int failure(scenarios::Case which) {
#ifdef _WIN32
    if (_setmode(_fileno(stdout), _O_BINARY) == -1) return 1;
#endif
    configure_showcase(480,true);
    if (!initialize_walk()) return 1;
    set_equipment(false);
    for (int t=0;t<scenarios::ticks;++t) {
        scenarios::step(which,t);
        if (t>=2*motion::hz && (t+1)%12==0 && !write_frame(std::cout)) return 1;
    }
    return std::cout.flush() ? 0 : 1;
}

int demo() {
#ifdef _WIN32
    if (_setmode(_fileno(stdout), _O_BINARY) == -1) return 1;
#endif
    constexpr int fps = 30;
    static_assert(motion::hz % fps == 0);
    if (!initialize_walk()) return 1;
    for (int view : {2, 5, 6}) {
        set_camera(view);
        if (!write_frame(std::cout, fps)) return 1;
    }
    // Replay the GLB controller inputs at the solver's native 120 Hz.
    // Keep the camera in world space for the pivot so the turn is visible.
    for (bool pivot : {false, true}) {
        if (!initialize_walk()) return 1;
        set_equipment(!pivot);
        const int ticks = pivot ? 7 * motion::hz : motion::ticks;
        for (int t = 0; t < ticks; ++t) {
            const auto m = motion::input(t, pivot);
            update_model(m.dx, m.dz, 1.f / motion::hz, m.sprint);
            if ((t + 1) % (motion::hz / fps)) continue;
            set_camera(pivot ? 0 : t < 3 * motion::hz ? 2 : t < 7 * motion::hz ? 3 : 6);
            if (!write_frame(std::cout)) return 1;
        }
    }
    return std::cout.flush() ? 0 : 1;
}
} // namespace

// Export the same top-first CPU frame as the window without a graphics context.
int main(int argc, char** argv) {
    if (argc==2 && std::string(argv[1])=="--section-loss") return failure(scenarios::SectionLoss);
    if (argc==2 && std::string(argv[1])=="--washout") return failure(scenarios::Washout);
    if (argc == 2 && std::string(argv[1]) == "--demo") {
        configure_showcase(1440,true);
        return demo();
    }
    configure_showcase(2048);
    if (argc>1 && std::string(argv[argc-1])=="--unarmed") {
        set_equipment(false);
        --argc;
    }
    if ((argc != 3 && argc != 4) || std::string(argv[1]).size()!=1 || argv[1][0]<'0' || argv[1][0]>'6') {
        std::cerr << "Usage: showcase <0..6> <output.ppm> [walk|sprint] [--unarmed] or showcase --demo > video.rgb\n";
        return 2;
    }
    if (!initialize_walk()) return 1;
    if(argc==4) {
        const std::string mode=argv[3];
        if(mode!="walk" && mode!="sprint") return 2;
        const bool sprint=mode=="sprint";
        for(int i=0;i<(sprint?208:198);++i) update_model(0,1,1.f/60,sprint);
    }
    set_camera(argv[1][0]-'0');
    std::ofstream out(argv[2],std::ios::binary);
    out << "P6\n2048 2048\n255\n";
    write_frame(out);
    out.close();
    if (!out) { std::cerr << "Cannot write " << argv[2] << '\n'; return 1; }
}
