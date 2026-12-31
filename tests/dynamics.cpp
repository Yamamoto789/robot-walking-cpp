#include "Dynamics.hpp"
#include "Walk.hpp"
#include "robert.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
void require(bool ok,const char* text) {
    if(!ok) throw std::runtime_error(text);
}

void loads(int fps) {
    require(initialize_walk(),"init");
    const auto& d=current_dynamics();
    const float dt=1.f/fps;
    for(const auto& leg:d.legs)
        require(leg.planted && std::abs(leg.normalKN-294.3f)<.01f,"neutral weight");
    float peak=0,impulse=0,peakKnee=0,shift=0;
    int flights=0,landings=0;
    bool airborne=false;
    for(int i=0;i<17*fps;++i) {
        const bool walk=i<4*fps;
        update_model(0,i<14*fps ? 1.f : 0.f,dt,!walk);
        require(d.center.allFinite() && d.pressure.allFinite(),"invalid balance");
        require(std::abs(d.legs[0].normalKN+d.legs[1].normalKN-d.normalKN)<.001f,"force split");
        for(const auto& leg:d.legs) {
            require(leg.normalKN>=0 && leg.hipKNm>=0 && leg.kneeKNm>=0 && leg.ankleKNm>=0,"invalid load");
            if(!leg.planted)
                require(leg.normalKN==0 && leg.hipKNm==0 && leg.kneeKNm==0 && leg.ankleKNm==0,
                        "external ground moment on a raised leg");
            peakKnee=std::max(peakKnee,leg.kneeKNm);
        }
        if(d.normalKN==0) {
            require(!walk && !d.legs[0].planted && !d.legs[1].planted,"invalid flight");
            if(!airborne) ++flights;
        } else {
            if(airborne) ++landings;
            require(std::abs(d.pressure.y()-groundPlane)<.0002f,"pressure off floor");
        }
        airborne=d.normalKN==0;
        if(walk && d.legs[0].planted!=d.legs[1].planted)
            shift=std::max(shift,d.center.x()*(d.legs[0].planted ? 1.f : -1.f));
        // Across many steady strides the upward impulse should support
        // the machine's weight, even though airborne frames have zero load.
        if(i>=6*fps && i<14*fps) impulse+=d.normalKN*dt;
        peak=std::max(peak,d.normalKN);
    }
    const float ratio=impulse/(8*Dynamics::weightKN);
    std::cout<<fps<<" Hz, peak "<<peak<<" kN, peak knee "<<peakKnee
             <<" kNm, mean support "<<ratio<<" BW, lateral "<<shift<<" units, "
             <<landings<<" landings"<<std::endl;
    require(peak>2*Dynamics::weightKN && peak<3.5f*Dynamics::weightKN && peakKnee>1000,"missing load transfer");
    require(std::abs(ratio-1)<.065f,"unbalanced vertical impulse");
    require(flights==landings && flights>=15 && shift>.18f && shift<.35f,"support transfer");
    require(std::abs(d.center.x())<.005f && std::abs(d.normalKN-Dynamics::weightKN)<.01f,"failed to settle");
    for(auto& p:d.prints) require(p.age>=.65f,"dust persisted after stopping");
}

// Count actual contacts independently and verify that the emitted dust
// stays at the touchdown point as the robot travels away from it.
void footprints() {
    require(initialize_walk(),"init");
    const auto& d=current_dynamics();
    int hits=0;
    bool inspected=false;
    for(int i=0;i<960;++i) {
        const bool wasDown[]={d.legs[0].planted,d.legs[1].planted};
        const auto saved=d.prints;
        update_model(0,1,1.f/120,true);
        int emitted=0,contacts=0;
        for(int j=0;j<2;++j) contacts+=!wasDown[j] && d.legs[j].planted;
        for(size_t k=0;k<saved.size();++k) {
            const auto& p=d.prints[k];
            if(p.age==0) {
                require((p.origin-d.legs[0].contact).norm()<.001f ||
                        (p.origin-d.legs[1].contact).norm()<.001f,"wrong impact origin");
                ++emitted;
            } else require(p.origin==saved[k].origin,"dust followed foot");
            if(!inspected && p.strength>.8f && p.age>.09f && p.age<.11f) {
                const auto clean=rasterize_model();
                const auto age=p.age;
                set_load_view(true);
                const auto overlay=rasterize_model();
                require(clean!=overlay,"missing inspection markers");
                set_load_view(false);
                require(clean==rasterize_model() && age==p.age,"render advanced simulation");
                inspected=true;
            }
        }
        require(emitted==contacts,"missed or repeated touchdown");
        hits+=emitted;
    }
    std::cout<<hits<<" unique footfalls"<<std::endl;
    require(inspected && hits>10,"missing effects");
}
}

int main() {
    for(int fps:{20,60,120}) loads(fps);
    footprints();
}
