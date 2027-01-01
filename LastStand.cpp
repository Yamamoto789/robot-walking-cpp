#include "LastStand.hpp"
#include "Studio.hpp"
#include "Primitives.hpp"
#include "robert.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace {
using V=Vector3f;
constexpr float rad=.01745329252f,dt=1.f/LastStand::hz;
float ramp(float a,float b,float x) {
    float u=std::clamp((x-a)/(b-a),0.f,1.f);
    return u*u*u*(10+u*(6*u-15));
}
void copyPose(const ModelNode& from,ModelNode& to) {
    to.position=from.position;
    to.rotation=from.rotation;
    for(size_t i=0;i<from.children.size();++i) copyPose(*from.children[i],*to.children[i]);
}
void orientation(ModelNode* part,const Matrix3f& rotation) {
#if EIGEN_VERSION_AT_LEAST(5,0,0)
    part->rotation=rotation.canonicalEulerAngles(2,1,0).reverse()/rad;
#else
    part->rotation=rotation.eulerAngles(2,1,0).reverse()/rad;
#endif
}
ModelNode* solid(ModelNode* parent,const std::string& name,V p,V rgb,
                 std::vector<Triangle> mesh,Finish finish=Finish::Metal) {
    auto n=parent->addChild(name,p,V::Ones(),V::Zero(),true,rgb);
    n->mesh=std::move(mesh);
    n->finish=finish;
    return n;
}
}

ModelNode* LastStand::part(const std::string& name) const {
    auto p=findNodeByName(rig.get(),"Robert "+name);
    if(!p) throw std::runtime_error(name);
    return p;
}

V LastStand::origin(const std::string& name) const {
    return jointPose(part(name)).block<3,1>(0,3);
}

LastStand::LastStand():rig(buildRobertModel()) {
    if(!initialize_walk()) throw std::runtime_error("Missing gait rig");
    fit_model07(*rig,false);
    // The optical head releases above the collar. Leave the bearing,
    // recessed socket and torn copper contacts on the moving chassis.
    auto neck=part("Neck Joint");
    const V dark(34,39,53),steel(99,111,128),gold(223,143,43);
    solid(neck,"Coupler",{0,.125f,0},dark,turbineBell(.173f,.095f,.055f));
    for(int i=0;i<9;++i) {
        float a=i*2.39996f;
        auto p=solid(neck,"Contact "+std::to_string(i),{.105f*std::cos(a),.17f,.105f*std::sin(a)},
                     i%3?steel:gold,radialPart(.018f,.014f,.075f+.03f*(i%3),6));
        p->rotation={12*std::sin(a),0,21*std::cos(a)};
    }
    // Negative local Y extends beyond the gripping hand. The wrist
    // compensates for chest pitch before firing.
    auto gun=part("Right Wrist Joint")->addChild("Robert Projector",{0,-.22f,.11f},V::Ones(),V::Zero(),false);
    solid(gun,"Grip",{0,0,.035f},dark,armorBox({.126f,.13f,.425f},.02f));
    solid(gun,"Breech",{0,-.17f,.266f},dark,armorBox({.267f,.845f,.291f},.044f));
    solid(gun,"Receiver",{0,-.55f,.266f},steel,armorBox({.226f,.37f,.244f},.027f));
    for(int i=0;i<4;++i)
        solid(gun,"Cooling rib "+std::to_string(i),{0,-.4f-.063f*i,.266f},dark,
              armorBox({.253f,.038f,.269f},.012f));
    solid(gun,"Barrel",{0,-1.16f,.266f},dark,radialPart(.072f,.096f,1.03f,16));
    solid(gun,"Muzzle band",{0,-1.55f,.266f},steel,radialPart(.093f,.093f,.16f));
    solid(gun,"Emitter",{0,-1.716f,.266f},dark,turbineBell(.116f,.222f,.12f))->rotation.x()=180;
    gun->addChild("Robert Muzzle",{0,-1.827f,.266f},V::Ones(),V::Zero(),false);
    auto optic=solid(gun,"Sight",{-.187f,-.258f,.306f},dark,radialPart(.111f,.088f,.338f));
    solid(optic,"Rangefinder",{0,-.171f,0},gold,radialPart(.082f,.083f,.018f));
    solid(gun,"Sight bracket",{-.124f,-.25f,.306f},steel,armorBox({.17f,.093f,.111f},.012f));
    pose();
}

// Preserve the head's world transform at release. Integrate a separate
// ballistic body, resolving the lowest mesh vertex including the antennae.
void HelmetFlight::launch(ModelNode* head) {
    std::vector<Triangle> shell;
    collectRobertMeshes(head,Matrix4f::Identity(),shell);
    const Matrix4f inverse=(translationMatrix(head->position)*rotationMatrix(head->rotation)).inverse();
    for(const auto& tri:shell) for(const auto& v:tri.v) helmet.push_back((inverse*v).head<3>());
    const Matrix4f world=jointPose(head);
    ejection=headCenter=world.block<3,1>(0,3);
    attitude=world.topLeftCorner<3,3>();
    velocity={2.32f,2.53f,1.37f};
    spin={2.4f,1.35f,-3.6f};
}

void HelmetFlight::step(ModelNode* head,float seconds) {
    if(seconds>0) {
        velocity.y()-=9.81f/Dynamics::metres*seconds;
        headCenter+=seconds*velocity;
        if(spin.norm()>1.e-6f)
            attitude=(AngleAxisf(spin.norm()*seconds,spin.normalized())*attitude).eval();
        float bottom=100;
        for(const V& p:helmet) bottom=std::min(bottom,attitude.row(1).dot(p)+headCenter.y());
        if(bottom<groundPlane) {
            headCenter.y()+=groundPlane-bottom;
            velocity.y()=std::max(0.f,-.24f*velocity.y());
            velocity*=std::exp(-seconds*8.f);
            spin*=std::exp(-seconds*11.f);
        }
    }
    const Matrix4f parent=jointPose(head->parent);
    const Matrix3f inv=parent.topLeftCorner<3,3>().transpose();
    head->position=inv*(headCenter-parent.block<3,1>(0,3));
    orientation(head,inv*attitude);
}

// Step out one foot at a time. Solve the knee from the two link
// lengths so the planted foot remains fixed during recoil.
void LastStand::brace(float recoil) {
    const float t=time(),w=ramp(5.1f,5.29f,t);
    // Load the support side before lifting the other foot. Subtract the
    // pelvis translation in each leg solve so neither contact skates.
    const float shift=-.16f*ramp(5.29f,5.63f,t)+.32f*ramp(5.87f,6.39f,t)
                      -.16f*ramp(6.58f,7.09f,t);
    rig->position.x()+=shift;
    auto settle=[&](float start) {
        return ramp(start-.045f,start+.07f,t)-ramp(start+.07f,start+.33f,t);
    };
    const float down=3.60865f-.247f*ramp(5.12f,6.2f,t)-.119f*recoil
                     -.066f*(settle(6.17f)+settle(6.9f));
    rig->position.y()+=w*(groundPlane+ankleHeight+down-part("Left Hip Joint")->position.y()-rig->position.y());
    for(int side:{1,-1}) {
        std::string id=side>0?"Left ":"Right ";
        const float start=side>0?5.46f:6.19f,u=ramp(start,start+.71f,t);
        float x=.412f+.92f*u-side*shift,h=down-.21f*4*u*(1-u);
        float roll=side*std::atan2(x,h)/rad;
        const float a=1.362f,b=2.29f;
        float knee=std::acos(std::clamp((h*h+x*x-a*a-b*b)/(2*a*b),-1.f,1.f));
        float hip=-std::atan2(b*std::sin(knee),a+b*std::cos(knee));
        auto blend=[&](const char* name,const V& target) {
            auto& r=part(id+name)->rotation;
            r+=w*(target-r);
        };
        blend("Hip Joint",{hip/rad,0,roll});
        blend("Knee Joint",{knee/rad,0,0});
        blend("Knee linkage",{-.5f*knee/rad,0,0});
        blend("Ankle Joint",{-(hip+knee)/rad,0,0});
        blend("Sole bearing",{0,0,-roll});
    }
}

float LastStand::beam() const {
    return ramp(8.4f,8.47f,time())*(1-ramp(9.55f,9.93f,time()));
}

void LastStand::pose() {
    copyPose(current_robot(),*rig);
    const float t=time(),age=std::max(0.f,t-1.8f),kick=std::max(0.f,t-8.4f);
    // The hit drives the torso back first. The free hand follows later,
    // then the chest lists forward as the drive recovers under load.
    auto pulse=[](float u,float rise,float release,float end) {
        return ramp(0,rise,u)-ramp(release,end,u);
    };
    const float hitRoll=pulse(age,.115f,.22f,.66f);
    const float trail=pulse(age-.09f,.19f,.24f,.77f);
    const float slump=pulse(age-.32f,.46f,.97f,2.83f);
    const float recoil=pulse(kick,.092f,.12f,.49f)
                      -.13f*pulse(kick-.36f,.18f,.21f,.53f);

    // Two distinct lifts. Check the weapon at chest height, then drive
    // the shoulder through and straighten the elbow into the latch.
    const float preload=pulse(t-5.18f,.37f,.43f,1.f);
    const float raise=ramp(5.62f,6.56f,t),thrust=ramp(6.92f,7.85f,t);
    const float aim=.405f*raise+.595f*thrust;
    const float extend=ramp(7.21f,8.07f,t);
    const float lean=.36f*ramp(5.48f,6.47f,t)+.64f*ramp(6.8f,7.79f,t);
    auto waist=part("Waist Joint");
    waist->rotation+=V(-16*hitRoll+9*slump+6*preload-12*lean-4*recoil,
                       8*hitRoll-5*slump+6*preload-12*lean,
                       -12*hitRoll+6*slump-4*preload+5*lean+2*recoil);
    auto arm=part("Right Shoulder Joint");
    arm->rotation.x()=(arm->rotation.x()-10)*(1-aim)-155*aim
                      +13*trail+9*preload+3*recoil;
    arm->rotation.z()=-15-13*std::sin(aim*3.14159f)+13*aim-9*trail;
    auto elbow=part("Right Elbow Joint");
    elbow->rotation.x()=-21-13*(raise-extend)+8*extend-2.5f*recoil;
    auto pad=part("Right Pauldron pivot");
    pad->rotation.z()+=aim*66;
    pad->position.x()-=.15f*aim;
    part("Left Elbow Joint")->rotation.x()-=14*lean+16*trail+10*preload;
    auto freeArm=part("Left Shoulder Joint");
    freeArm->rotation.x()+=32*lean-21*trail+8*slump-4*recoil;
    freeArm->rotation.z()+=14*trail+7*preload;
    part("Neck Joint")->rotation*=1-ramp(1.8f,2.1f,t);
    if(t>5.1f) brace(recoil);
    // Use a short quaternion blend to lock the bore to world up.
    auto gun=part("Projector");
    const Matrix3f inv=jointPose(gun->parent).topLeftCorner<3,3>().transpose();
    const Matrix3f target=inv*rotationX(180).topLeftCorner<3,3>();
    orientation(gun,Quaternionf::Identity().slerp(ramp(7.28f,8.07f,t),Quaternionf(target)).toRotationMatrix());
    if(tick==hit) flight.launch(part("Head"));
    if(tick>hit) flight.step(part("Head"),dt);
}

void LastStand::advance() {
    if(tick>=ticks) return;
    update_model(0,tick>=18 && tick<466 ? 1.f:0.f,dt);
    ++tick;
    pose();
}
