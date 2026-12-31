#include "Scenarios.hpp"
#include "Studio.hpp"
#include "robert.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
void require(bool ok,const char* why) {
    if(!ok) throw std::runtime_error(why);
}

// Independently inspect the rendered mesh, including the head and pack.
float lowest(const ModelNode& node,const Matrix4f& parent) {
    Matrix4f pose=parent*translationMatrix(node.position)*rotationMatrix(node.rotation);
    float y=1e6f;
    for(const auto& face:node.mesh)
        for(const auto& v:face.v) y=std::min(y,pose.row(1).dot(v));
    for(auto& child:node.children) y=std::min(y,lowest(*child,pose));
    return y;
}

void replay(scenarios::Case id,int fps) {
    require(initialize_walk(),"init");
    const auto& p=current_plant();
    const auto& root=current_robot();
    constexpr Failure expected[]={Failure::Trip,Failure::Member,Failure::None,Failure::Ground};
    float low=32,peak=0,previous=p.pressure,lost=0;
    bool isolated=false;
    for(int i=0;i<16*fps;++i) {
        const int tick=i*(120/fps);
        if(tick==scenarios::trigger) scenarios::inject(id);
        auto m=motion::input(tick,false);
        update_model(m.dx,m.dz,1.f/fps,m.sprint);
        if(tick<scenarios::trigger)
            require(!p.isolated && p.failure==Failure::None && p.lostLitres==0,"early fault");
        require(root.position.allFinite() && root.rotation.allFinite() &&
                std::isfinite(p.kineticKJ) && p.kineticKJ<30000,"unstable pose");
        if(p.fallTime>0) {
            require(p.clearance>-.0001f && p.motorKW==0,"contact or drive while falling");
            if((p.detached || i%10==0) && id!=scenarios::Washout)
                require(lowest(root,Matrix4f::Identity())>=groundPlane-.0001f,"mesh below deck");
        }
        if(id==scenarios::LineBreak && tick>=scenarios::trigger) {
            low=std::min(low,p.pressure);
            if(fps==120) {
                const float net=p.pumpFlow-p.discharge-p.leakFlow-.00006f*previous-p.relief;
                require(std::abs(.008f*(p.pressure-previous)-net/fps)<1e-6f,"fault flow balance");
            }
            for(int leg=6;leg<=8;++leg) require(p.drive[leg].hydraulic==0,"broken feed supplied torque");
            if(p.isolated) {
                if(!isolated) require(p.leakTime>=.75f && p.leakTime<.82f,"isolation delay");
                require(p.leakFlow==0 && lost==p.lostLitres,"leak after isolation");
                isolated=true;
            }
        }
        peak=std::max(peak,p.tilt);
        previous=p.pressure;
        lost=p.lostLitres;
    }
    std::cout<<fps<<" Hz "<<scenarios::names[id]<<" tilt "<<p.tilt<<" peak "<<peak
             <<" resting "<<p.resting<<" rail "<<low<<" loss "<<lost<<std::endl;
    require(p.failure==expected[id],"wrong failure");
    if(id==scenarios::LineBreak)
        require(isolated && lost>0 && low<25 && p.pressure>31 && p.speed==0,"isolation/recharge");
    else {
        require(peak>65 && p.resting && p.kineticKJ==0 && p.impactKNs>10,"did not come to rest");
        const auto end=root.position;
        update_model(1,0,.1f,true);
        require(root.position==end,"walking reactivated after collapse");
    }
    require(p.detached==(id==scenarios::SectionLoss),"unexpected panel release");
    if(p.detached) require(p.sections[1].damage==1 && p.fragmentTravel>2,"panel still attached");
    if(id!=scenarios::LineBreak) require(p.selfImpulse>0,"no self contact");
    if(id==scenarios::Washout) require(p.soil.volume>0 && p.soil.deepest>0,"no armour rut");
    else require(p.soil.volume==0,"deformed deck");
    if(id==scenarios::Washout) require(p.groundDamage==1 && std::max(p.sink[0],p.sink[1])>.25f,"rut");
}

void boundaries() {
    Plant a{};
    Dynamics d;
    a.links[8].axes.setIdentity();
    a.links[13].axes.setIdentity();
    a.config.terrain=Terrain::Saturated;
    d.legs[1].planted=false;
    d.legs[0].normalKN=290;
    for(int i=0;i<240;++i) a.ground(d,1.f/120);
    require(a.state.groundDamage==0,"static load destroyed soil");
    d.legs[0].reaction={0,290,140};
    for(int i=0;i<120;++i) a.ground(d,1.f/120);
    require(a.state.failure==Failure::Ground && a.state.shearRatio>1,"shear failure not detected");
    require(initialize_walk(),"reset");
    require(current_plant().failure==Failure::None && current_plant().lostLitres==0 &&
            current_plant().groundDamage==0 && !plant_config().rupture &&
            !current_plant().detached && current_plant().soil.volume==0,"stale fault");
}
}
int main() {
    for(int fps:{120,60,20}) for(int i=0;i<4;++i) replay(scenarios::Case(i),fps);
    boundaries();
}
