#include "Walk.hpp"
#include "Plant.hpp"
#include "Motion.hpp"
#include <iostream>
#include <stdexcept>
#include <algorithm>
#include <cmath>

namespace {
void check(bool ok,const char* msg) { if(!ok) throw std::runtime_error(msg); }

struct Result {
    float travel=0,sink=0,pressure=34,speed=0,peak=0,error=0;
};

Result run(PlantConfig config,int fps) {
    check(initialize_walk(),"init");
    configure_plant(config);
    const auto& p=current_plant();
    Result r;
    float prev=p.pressure;
    bool saturated=false;
    for(int i=0;i<10*fps;++i) {
        auto cmd=motion::input(i*(120/fps),false);
        update_model(cmd.dx,cmd.dz,1.f/fps,cmd.sprint);
        check(p.dofs==37 && p.residual<.00001f && p.baseCorrection.allFinite(),"multibody solve");
        check(p.kineticKJ>=0 && std::isfinite(p.kineticKJ),"kinetic energy");
        check(p.pressure>=0 && p.pressure<=34 && p.pumpFlow<=.15401f*config.pump,"rail limit");
        if(config.pump==0) check(p.pressure<=prev+.00001f,"unpowered pressure gain");
        if(fps==120) {
            const float volume=(p.pumpFlow-p.discharge-.00006f*prev-p.relief)/120;
            check(std::abs(.008f*(p.pressure-prev)-volume)<1e-6f,"rail volume balance");
            check(p.hydraulicKW<=prev*p.discharge*1000+.05f,"hydraulic power created");
        }
        prev=p.pressure;
        for(int j=1;j<14;++j) {
            const auto& a=p.drive[j];
            check(a.motor<=a.limit+.001f && a.motor>=0 && a.hydraulic>=0,"motor/assist envelope");
            check(std::abs(a.demand-a.motor-a.hydraulic-a.deficit)<.01f,"unaccounted torque");
            if(a.deficit>.1f) saturated=true;
        }
        for(int j=0;j<2;++j) {
            check(p.sink[j]>=0 && p.sink[j]<=.32f,"settlement bounds");
            if(!current_dynamics().legs[j].planted) check(p.stress[j]==0,"pressure in air");
            r.sink=std::max(r.sink,p.sink[j]);
        }
        r.error=std::max(r.error,p.residual);
        r.peak=std::max(r.peak,p.kineticKJ);
        r.pressure=std::min(r.pressure,p.pressure);
        r.speed=std::max(r.speed,p.speed);
    }
    r.travel=p.travel;
    check(p.speed==0 && p.kineticKJ<.2f,"unsettled");
    if(config.motor<1) check(saturated,"no drive saturation");
    std::cout<<fps<<" Hz, surface "<<int(config.terrain)<<", motor "<<config.motor
             <<", peak km/h "<<3.6f*r.speed<<", m "<<r.travel<<", sink mm "<<1000*r.sink
             <<", minimum MPa "<<r.pressure<<", residual "<<r.error<<std::endl;
    return r;
}

void soilHistory() {
    Plant plant{};
    plant.config.terrain=Terrain::Clay;
    plant.links[8].axes.setIdentity();
    plant.links[13].axes.setIdentity();
    Dynamics loads;
    auto& left=loads.legs[0];
    left.normalKN=590;
    loads.legs[1].planted=false;
    for(int i=0;i<120;++i) plant.ground(loads,1.f/120);
    const float depth=plant.state.sink[0];
    left.planted=false;
    left.normalKN=0;
    for(int i=0;i<120;++i) plant.ground(loads,1.f/120);
    check(plant.state.sink[0]<.001f,"soil follows swing");
    left.planted=true;
    plant.ground(loads,1.f/120);
    check(depth>.1f && plant.state.sink[0]==depth,"lost soil memory");
}
}

int main() {
    for(int fps:{20,60,120}) {
        auto hard=run({},fps);
        auto gravel=run({Terrain::Gravel},fps);
        auto clay=run({Terrain::Clay},fps);
        auto limited=run({Terrain::Deck,.25f,0},fps);
        check(hard.sink==0 && clay.sink>.08f && gravel.sink>0,"soil response");
        check(hard.travel>gravel.travel && gravel.travel>clay.travel,"terrain governor");
        check(limited.travel<hard.travel*.7f && limited.pressure<hard.pressure,"power governor");
        check(hard.peak>500 && hard.peak>clay.peak,"inertial response");
    }
    soilHistory();
    check(initialize_walk(),"init");
    configure_plant({Terrain::Deck,0,0});
    for(int i=0;i<240;++i) update_model(0,1,1.f/120,true);
    const auto& p=current_plant();
    check(p.travel==0 && p.motorKW==0,"unpowered propulsion");
    configure_plant({Terrain::Deck,1,0});
    for(int i=0;i<1800;++i) update_model(0,1,1.f/120,true);
    check(p.pressure<.01f && p.hydraulicKW<.01f,"accumulator never drained");
    configure_plant({});
    for(int i=0;i<960;++i) update_model(0,0,1.f/120);
    check(p.pressure>31 && p.kineticKJ<.01f,"failed recovery");
}
