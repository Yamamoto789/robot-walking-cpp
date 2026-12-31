#pragma once
#include "Fall.hpp"
#include "Motion.hpp"

namespace scenarios {
enum Case { Trip, SectionLoss, LineBreak, Washout };
inline constexpr const char* names[]={"Trip","SectionLoss","LineBreak","Washout"};
inline constexpr int ticks=14*motion::hz;
inline constexpr int trigger=3*motion::hz;
inline void inject(Case which) {
    auto c=plant_config();
    switch(which) {
        case Trip: trip_robot(); return;
        case SectionLoss: c.weakened=true; break;
        case LineBreak: c.rupture=true; break;
        case Washout: c.terrain=Terrain::Saturated; break;
    }
    configure_plant(c);
}
inline void step(Case which,int tick) {
    if(tick==trigger) inject(which);
    const auto m=motion::input(tick,false);
    update_model(m.dx,m.dz,1.f/motion::hz,m.sprint);
}
}
