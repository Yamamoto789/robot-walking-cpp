#include "LastStand.hpp"
#include "robert.hpp"
#include "Studio.hpp"
#include "Plant.hpp"
#include <iostream>
#include <stdexcept>
#include <cmath>

namespace {
void check(bool ok,const char* why) { if(!ok) throw std::runtime_error(why); }

void interactive(int hz) {
    check(initialize_walk(),"init");
    for(int i=0;i<hz;++i) update_model(0,1,1.f/hz);
    auto& root=current_robot();
    auto old=root.position;
    check(eject_head() && !eject_head(),"single release");
    for(int i=0;i<3*hz;++i) update_model(0,1,1.f/hz,true);
    check(root.position.z()-old.z()>3 && current_plant().speed>3,"drive lost");
    for(int i=0;i<7*hz;++i) update_model(1,0,1.f/hz);
    check(root.position.x()>1 && root.rotation.y()>80,"no steering");
    for(int i=0;i<3*hz;++i) update_model(0,0,1.f/hz);
    check(current_plant().speed==0 && current_plant().failure==Failure::None,"braking");
    check(initialize_walk() && eject_head(),"reset did not restore head");
}
}

int main() {
    for(int fps:{20,60,120}) interactive(fps);
    LastStand s;
    float z=0,travel=0,lowest=10;
    int steps=0;
    Vector3f anchors[2];
    bool airborne[2]{};
    for(int i=1;i<=LastStand::ticks;i++) {
        s.advance();
        if(i==s.hit) z=s.rig->position.z();
        if(i>=s.hit) {
            travel=s.rig->position.z()-z;
            const auto pose=jointPose(s.part("Head"));
            check((pose.block<3,1>(0,3)-s.flight.headCenter).norm()<.0001f,"helmet frame");
            for(const auto& p:s.flight.helmet)
                lowest=std::min(lowest,pose.row(1).head<3>().dot(p)+pose(1,3));
            if(s.time()<5) for(int side=0;side<2;side++) {
                bool up=!current_dynamics().legs[side].planted;
                if(!up && airborne[side]) {
                    ++steps;
                    std::cout<<"touch "<<s.time()<<std::endl;
                }
                airborne[side]=up;
            }
        }
        if(s.time()>=7) for(int side=0;side<2;side++) {
            const auto foot=s.origin(side?"Left Ankle Joint":"Right Ankle Joint");
            if(i==7*s.hz) anchors[side]=foot;
            check((foot-anchors[side]).norm()<.001f && std::abs(foot.y()-ankleHeight-groundPlane)<.001f,"sliding foot");
        }
        if(s.beam()>.001f) {
            const auto bore=jointPose(s.part("Muzzle"));
            check(-bore(1,1)>.9999f && bore(1,3)>5,"bore alignment");
        }
    }
    std::cout<<"after hit: "<<steps<<" contacts, "<<travel*Dynamics::metres<<" m, lowest "<<lowest<<std::endl;
    check(steps>=2 && travel>1.5f,"insufficient travel");
    check(lowest>=groundPlane-.0001f && lowest<groundPlane+.001f,"helmet impact");
    check((s.origin("Head")-s.origin("Neck Joint")).norm()>4.f,"head reattached");
    check(s.beam()==0,"beam never shut off");
}
