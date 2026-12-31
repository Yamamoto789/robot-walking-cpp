#include "Mechanics.hpp"
#include <cmath>
#include <stdexcept>

namespace {
void check(bool ok,const char* reason) {
    if(!ok) throw std::runtime_error(reason);
}
}

int main() {
    // Independent closed-form solution for end moment on a cantilever.
    for(double fraction:{1.,.055}) for(double moment:{-1500.,0.,3200.}) {
        const double I=.25*std::acos(-1.)*(std::pow(.42,4)-std::pow(.42*.78,4))*fraction;
        const auto result=bendBeam(.42,fraction,.9,moment);
        check(std::abs(result.deflection-moment*.9*.9/(4.e8*I))<1.e-10,"beam tip");
        check(std::abs(result.stressMPa-moment*.42/I*.001)<1.e-7,"root stress");
    }
    SoilVolume soil;
    soil.reset(0,0);
    soil.compress(0,0,10,.02f);
    check(soil.volume==0,"sub-yield plasticity");
    soil.compress(0,0,4500,.02f);
    const float center=soil.depth(.25f,.25f);
    const float side=soil.depth(1.25f,.25f);
    check(center>side && side>0 && soil.depth(5,5)==0,"lateral spread at depth");
    float volume=0;
    for(int x=-40;x<40;++x) for(int z=-40;z<40;++z)
        volume+=.25f*soil.depth(.5f*x+.25f,.5f*z+.25f);
    check(std::abs(volume-soil.volume)<1.e-5f,"volume accounting");
    soil.compress(0,0,0,1);
    check(soil.depth(.25f,.25f)==center,"permanent settlement");
    soil.reset(25,20);
    check(soil.volume==0 && soil.depth(.25f,.25f)==0 && soil.deepest==0,"soil reset");
}
