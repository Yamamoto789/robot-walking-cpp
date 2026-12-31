#include "Walk.hpp"
#include <algorithm>
#include <fstream>
#include <iostream>

// Export the same top-first CPU frame as the window without a graphics context.
int main(int argc, char** argv) {
    if ((argc != 3 && argc != 4) || std::string(argv[1]).size()!=1 || argv[1][0]<'0' || argv[1][0]>'6') {
        std::cerr << "Usage: showcase <0..6> <output.ppm> [walk|sprint]\n";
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
    out << "P6\n700 700\n255\n";
    for (const auto& c : rasterize_model()) {
        for(int j=0;j<3;++j) out.put(static_cast<char>(std::clamp(c[j],0.f,255.f)));
    }
    out.close();
    if (!out) { std::cerr << "Cannot write " << argv[2] << '\n'; return 1; }
}
