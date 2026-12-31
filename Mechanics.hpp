#pragma once
#include <array>
#include <vector>

// Units: metres, kN and seconds. Bending in one principal plane is
// sufficient for a circular section with a resultant end couple.
struct BeamResult {
    double deflection, stressMPa;
};
BeamResult bendBeam(double radius,double remaining,double span,double couple);

// Local 3D volume under a fallen machine. Each voxel remembers vertical
// plastic strain. Loads spread laterally with depth and leave a rut.
class SoilVolume {
    static constexpr int width=80, layers=8;
    static constexpr float cell=.5f;
    struct Column {
        std::array<float,layers> strain{};
        float depth=0;
    };
    std::vector<Column> columns;
    float left=0,back=0;
public:
    float volume=0, deepest=0;
    void reset(float x,float z);
    void compress(float x,float z,float forceKN,float dt);
    float depth(float x,float z) const;
};
