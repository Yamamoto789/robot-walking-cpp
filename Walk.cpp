#include "Walk.hpp"
#include "LastStand.hpp"
#include "Dynamics.hpp"
#include "Plant.hpp"
#include "Fall.hpp"
#include "Studio.hpp"
#include <algorithm>
#include <cctype>
#include <cstdio>
#include <iostream>
#include <string>
#include <vector>
#include <limits>
#include <chrono>
#include <cmath>

#include "Eigen/Dense"
#include "Shader.hpp"
#include "Triangle.hpp"
#include "global.hpp"
#include "rasterizer.hpp"
#include "Model.hpp"
#include "robert.hpp"

#include <GLFW/glfw3.h>

// Rodrigues rotation uses a nonzero axis. The bottom row keeps the result affine.
Eigen::Matrix4f get_rotation(float rotation_angle, const Eigen::Vector3f &axis) {
    // Calculate a rotation matrix from rotation axis and angle.
    // Note: rotation_angle is in degree.
    Eigen::Matrix4f rotation_matrix = Eigen::Matrix4f::Identity();

    float rotation_angle_rad = rotation_angle * MY_PI / 180.0;
    float cos_theta = cos(rotation_angle_rad);
    float sin_theta = sin(rotation_angle_rad);

    Eigen::Vector3f axis_ = axis.normalized();
    Eigen::Matrix3f identity = Eigen::Matrix3f::Identity();
    Eigen::Matrix3f ux;
    ux << 0, -axis_.z(), axis_.y(), axis_.z(), 0, -axis_.x(), -axis_.y(), axis_.x(), 0;

    Eigen::Matrix3f rotation_matrix_3x3 =
        cos_theta * identity + (1 - cos_theta) * (axis_ * axis_.transpose()) + sin_theta * ux;
    rotation_matrix.block<3, 3>(0, 0) = rotation_matrix_3x3;

    return rotation_matrix;
}

// The offset occupies the final column because points multiply on the right of the matrix.
Eigen::Matrix4f get_translation(const Eigen::Vector3f &translation) {
    // Calculate a transformation matrix of given translation vector.
    Eigen::Matrix4f trans = Eigen::Matrix4f::Identity();
    trans(0, 3) = translation.x();
    trans(1, 3) = translation.y();
    trans(2, 3) = translation.z();
    return trans;
}

// The camera looks down local -Z. A distinct target and a nonparallel up vector define the
// other two axes.
Eigen::Matrix4f look_at(Eigen::Vector3f eye_pos, Eigen::Vector3f target,
                        Eigen::Vector3f up = Eigen::Vector3f(0, 1, 0)) {
    Eigen::Matrix4f view = Eigen::Matrix4f::Identity();

    Eigen::Vector3f z = (eye_pos - target).normalized();
    Eigen::Vector3f x = up.cross(z).normalized();
    Eigen::Vector3f y = z.cross(x).normalized();

    Eigen::Matrix4f rotate;
    rotate << x.x(), x.y(), x.z(), 0, y.x(), y.y(), y.z(), 0, z.x(), z.y(), z.z(), 0, 0, 0, 0, 1;

    Eigen::Matrix4f translate;
    translate << 1, 0, 0, -eye_pos[0], 0, 1, 0, -eye_pos[1], 0, 0, 1, -eye_pos[2], 0, 0, 0, 1;

    view = rotate * translate * view;
    return view;
}

// This helper targets the origin. The animation pass instead aims above ground level.
Eigen::Matrix4f get_view_matrix(Eigen::Vector3f eye_pos) {
    Eigen::Matrix4f view = Eigen::Matrix4f::Identity();

    view = look_at(eye_pos, Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(0, 1, 0));

    return view;
}

// Rotate around the local pivot before translating it into world space.
Eigen::Matrix4f get_model_matrix(float rotation_angle, const Eigen::Vector3f &axis,
                                 const Eigen::Vector3f &translation) {
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();

    Eigen::Matrix4f rotation = get_rotation(rotation_angle, axis);

    Eigen::Matrix4f trans = get_translation(translation);

    model = trans * rotation * model;
    return model;
}

// Vertical field of view is in degrees. The last row saves minus view z in clip w.
Eigen::Matrix4f get_projection_matrix(float eye_fovy, float aspect_ratio, float zNear, float zFar) {
    // Create the projection matrix for the given parameters.
    // Then return it.
    Eigen::Matrix4f projection = Eigen::Matrix4f::Identity();

    float eye_fovy_rad = eye_fovy * MY_PI / 180.0;
    float top = zNear * tan(eye_fovy_rad / 2.0);
    float bottom = -top;
    float right = top * aspect_ratio;
    float left = -right;

    projection << zNear / right, 0, 0, 0, 0, zNear / top, 0, 0, 0, 0, (zNear + zFar) / (zNear - zFar),
        2 * zNear * zFar / (zNear - zFar), 0, 0, -1, 0;

    return projection;
}

// Identity callback for the shader interface. The current triangle path applies its own MVP.
Eigen::Vector3f vertex_shader(const vertex_shader_payload &payload) {
    return payload.position;
}

// Application details
// The CPU rasterizer uses a fixed resolution even on high-density displays.
const int renderWidth = 700;
const int renderHeight = 700;
// Mesh
std::vector<Triangle> TriangleList;

// Robert model and core body parts
std::unique_ptr<ModelNode> robert;
ModelNode* waistJoint;
ModelNode* lShoulder;
ModelNode* rShoulder;
ModelNode* lHip;
ModelNode* lKnee;
ModelNode* lAnkle;
ModelNode* rHip;
ModelNode* rKnee;
ModelNode* rAnkle;

// Environment and rasterizer details
rst::rasterizer r(renderWidth, renderHeight);
static int camera = 0;
static bool antialias = true, recording = false;
void set_camera(int index) { camera = std::clamp(index,0,6); }
void set_antialias(bool enabled) { antialias=enabled; }
const ModelNode& current_robot() { return *robert; }

// Foot coordinates are relative to a hip, with lift measured above the
// floor. A stride records its endpoints once so Shift cannot move a landing.
struct Foot {
    float z=0, lift=0;
};

// Semi-implicit damped spring. All callers integrate at 120 Hz or faster.
// Keep travel bounded so secondary motion cannot swing a plate through
// its mounting point, even after a sudden direction change.
struct Spring {
    float value=0, velocity=0;
    float follow(float target,float frequency,float damping,float dt,float limit) {
        velocity+=dt*(frequency*frequency*(target-value)-2*damping*frequency*velocity);
        value=std::clamp(value+velocity*dt,-limit,limit);
        if(std::abs(value)==limit && velocity*value>0) velocity=0;
        return value;
    }
};

// Both legs share one vertical trajectory. Launch near the end of a
// running stride. After takeoff, releasing Shift cannot suspend the body
// in midair or skip landing. The impulse is absorbed by both knees.
struct Flight {
    // The neutral mesh measures 7.037 units from tread to antenna.
    static constexpr float gravity=9.81f/Dynamics::metres;
    static constexpr float duration=Dynamics::flightTime;
    float time=duration;
    Spring impact;
    bool airborne() const { return time<duration; }
    float update(float dt) {
        if(airborne()) {
            time+=dt;
            if(!airborne()) impact.velocity+=2.65f;
        }
        impact.follow(0,12.f,.95f,dt,.10f);
        return airborne() ? .5f*gravity*time*(duration-time) : 0.f;
    }
};

// Each pivot consists of two short steps about the same world center.
// Interpolate the pelvis between the two shoe headings. The planted
// shoe's angle relative to the pelvis cancels root yaw exactly.
struct PivotTurn {
    float angle=0, origin=0, progress=1;
    float leftYaw=0, rightYaw=0;
    bool active() const { return progress<1; }
    void begin(float heading,float delta) {
        origin=heading;
        angle=std::clamp(delta,-34.f,34.f);
        progress=0;
    }
    void step(float dt,Foot& left,Foot& right,float& heading) {
        const float amount=std::abs(angle)/34.f;
        progress=std::min(1.f,progress+dt/(.28f+.39f*amount));
        auto foot=[&](Foot& f,bool first) {
            const float u=std::clamp(progress*2.f-(first?0.f:1.f),0.f,1.f);
            const float arc=4.f*u*(1.f-u);
            f.lift=(.04f+.102f*amount)*arc*arc;
            // Lift before turning, and finish rotation before contact.
            const float t=std::clamp((u-.09f)/.82f,0.f,1.f);
            return angle*t*t*(3.f-2.f*t);
        };
        const float l=foot(left,angle>0), r=foot(right,angle<0);
        const float body=.5f*(l+r);
        heading=origin+body;
        leftYaw=l-body;
        rightYaw=r-body;
    }
};

struct Links {
    ModelNode *skirt, *pauldron, *knee, *elbow, *bearing, *toe;
    Spring flap, pad;
    bool bind(const std::string& side) {
        const std::string prefix="Robert "+side+" ";
        skirt=findNodeByName(robert.get(),prefix+"Skirt Hinge");
        pauldron=findNodeByName(robert.get(),prefix+"Pauldron pivot");
        knee=findNodeByName(robert.get(),prefix+"Knee linkage");
        elbow=findNodeByName(robert.get(),prefix+"Elbow Joint");
        bearing=findNodeByName(robert.get(),prefix+"Sole bearing");
        toe=findNodeByName(robert.get(),prefix+"Toe axis");
        flap={};
        pad={};
        return skirt && pauldron && knee && elbow && bearing && toe;
    }
    void pose(float hipPitch,float kneePitch,float swing,float side,float impact,float dt) {
        // Follow the advancing thigh and bisect the knee bend. A separate
        // shoulder bearing keeps the outer shell clear of the moving arm.
        // The thigh drives the skirt open immediately. On the return
        // stroke it can coast past the thigh but never close through it.
        const float opening=.77f*std::max(0.f,-hipPitch);
        flap.follow(opening+16.f*impact,22.f,.96f,dt,43.f);
        skirt->rotation.x()=-10.f-std::max(opening,flap.value);
        knee->rotation.x()=-.5f*kneePitch;
        pauldron->rotation.x()=swing*.24f;
        pauldron->rotation.z()=side*pad.follow(.08f*std::abs(swing)+20.f*impact,16.f,.98f,dt,2.5f);
    }
};
static Links leftLinks, rightLinks;

// Distances in rig units, time in seconds. Integrate the same speed for
// the body and stance feet, including the interval after releasing a key.
constexpr float walkSpeed=1.25f, runSpeed=3.32f, deceleration=1.85f;
constexpr float preloadTime=.24f, launchPhase=.73f;
struct Gait {
    Flight flight;
    PivotTurn turn;
    Spring packPitch,packRoll,brake,sway,trim,stroke;
    Foot left, right, start, recovery;
    bool swingLeft=false, nextLeft=false, moving=false;
    float distance=0, span=0, landing=0, clearance=0, hold=0;
    float speed=0, idle=0, stopTime=0;
    int remaining=0;
    float swing=0, weight=0, lean=0, preload=0, shift=0, aim=0, chest=0, leadTime=0;
    Vector3f waistBase=Vector3f::Zero(), pelvisBase=Vector3f::Zero();
    float hipX=0;

    Foot& swingFoot() { return swingLeft ? left : right; }
    Foot& support() { return swingLeft ? right : left; }

    void begin(bool useLeft,float run) {
        swingLeft=useLeft;
        start=swingFoot();
        distance=0;
        landing=.58f+.28f*run;
        hold=.085f*(1.f-run);
        span=support().z+landing;
        clearance=.19f+.12f*run;
    }

    // Consume the entire displacement, including the fraction after a
    // touchdown. Interpolate in the travel frame, then subtract root travel.
    // Both feet stay planted briefly during the handover.
    void advance(float travel,float run) {
        while(travel>0) {
            const float delta=std::min(travel,span-distance);
            distance+=delta;
            travel-=delta;
            support().z-=delta;
            const float u=std::clamp((distance/span-hold)/(1.f-2.f*hold),0.f,1.f);
            const float ease=u*u*(3.f-2.f*u);
            const float arc=4.f*u*(1.f-u);
            auto& foot=swingFoot();
            foot.z=start.z+(landing+span-start.z)*ease-distance;
            foot.lift=start.lift*(1.f-ease)+(clearance-start.lift*.6f)*arc*arc;
            if(distance>=span) {
                foot={landing,0};
                begin(!swingLeft,run);
            }
        }
    }

    // Plan both steps relative to the forecast stop point. The swing can
    // land before braking ends without dragging either foot along the floor.
    void settle(float dt,float travel=0,float ahead=0) {
        if(!remaining) {
            if(!moving) return;
            remaining=2;
            stopTime=0;
            recovery=swingFoot();
            recovery.z-=travel+ahead;
        }
        support().z-=travel;
        const float duration=.22f+.18f*std::abs(recovery.z)+.22f*recovery.lift;
        stopTime+=dt;
        const float u=std::min(1.f,stopTime/duration);
        const float ease=u*u*(3.f-2.f*u);
        const float arc=4.f*u*(1.f-u);
        const float lift=std::max(0.f,.19f*std::abs(recovery.z)-.4f*recovery.lift);
        swingFoot()={ahead+recovery.z*(1.f-ease),recovery.lift*(1.f-ease)+lift*arc*arc};
        if(u>=1.f) {
            --remaining;
            swingLeft=!swingLeft;
            recovery=swingFoot();
            recovery.z-=ahead;
            stopTime-=duration;
        }
    }
};
static Gait gait;
static Balance balance;
static Plant plant;
static Fall fall;
void trip_robot() {
    if(plant.state.failure==Failure::None) plant.state.failure=Failure::Trip;
}
const PlantState& current_plant() { return plant.state; }
PlantConfig plant_config() { return plant.config; }
void configure_plant(PlantConfig config) {
    config.motor=std::clamp(config.motor,0.f,1.f);
    config.pump=std::clamp(config.pump,0.f,1.f);
    if(config.terrain!=plant.config.terrain) {
        plant.state.tracks={};
        plant.state.soil=SoilVolume{};
        plant.trackIndex={-1,-1};
    }
    if(config.rupture!=plant.config.rupture) {
        plant.state.leakTime=0;
        plant.state.isolated=false;
    }
    plant.config=config;
    plant.ground(balance.state,0);
}
static bool loadView=false;
const Dynamics& current_dynamics() { return balance.state; }
void set_load_view(bool enabled) { loadView=enabled; }
static ModelNode *pelvis,*neck,*pack;
static std::unique_ptr<ModelNode> helmetDebris;
static HelmetFlight helmetMotion;

bool eject_head() {
    if(!neck || helmetDebris || plant.state.failure!=Failure::None) return false;
    for(auto it=neck->children.begin();it!=neck->children.end();++it) {
        if((*it)->name!="Robert Head") continue;
        helmetMotion.launch(it->get());
        helmetDebris=std::move(*it);
        neck->children.erase(it);
        helmetDebris->parent=nullptr;
        helmetMotion.step(helmetDebris.get(),0);
        return true;
    }
    return false;
}

float wrap_angle(float angle) {
    while (angle > 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

float stopping_distance() {
    return gait.speed*gait.speed/(2.f*deceleration);
}

// Use short integration intervals for steering and joint damping, even
// when the CPU renderer only supplies one new input every 50 ms.
static void advancePose(float dx,float dz,float dt,bool speedBoost) {
    if(plant.state.failure!=Failure::None) {
        if(plant.state.fallTime==0) fall.begin(plant,*robert);
        fall.step(plant,*robert,balance.state,dt);
        return;
    }
    const bool requested=dx!=0 || dz!=0;
    const float targetYaw=requested ? std::atan2(dx,dz)*180.f/float(MY_PI) : robert->rotation.y();
    const float turn=wrap_angle(targetYaw-robert->rotation.y());
    auto& pivot=gait.turn;
    const bool steering=pivot.active() || (requested && std::abs(turn)>.05f);
    // Settle an interrupted stride before pivoting. Finish a committed
    // turn segment even if input changes while one foot is raised.
    gait.leadTime=steering ? std::min(.15f,gait.leadTime+dt) : 0.f;
    if(gait.leadTime>=.15f && !pivot.active() && !gait.moving && !gait.remaining && !gait.flight.airborne())
        pivot.begin(robert->rotation.y(),turn);

    auto follow=[dt](float& value,float target,float rate) {
        value+=(target-value)*(1.f-std::exp(-rate*dt));
    };
    // Lead with the optics, then the chest. Limit both relative to the
    // current pelvis so a reversal never winds the neck through 180 degrees.
    const float aim=pivot.active() && !requested ? pivot.angle*(1.f-pivot.progress) : turn;
    const float scan=requested ? 0.f : std::min(1.f,gait.idle*.5f)*2.f*std::sin(.78f*gait.idle);
    follow(gait.aim,std::clamp(aim+scan,-28.f,28.f),10.f);
    follow(gait.chest,std::clamp(aim*.38f,-12.f,12.f),4.f);
    const bool forward=requested && !steering && !gait.remaining;
    gait.preload=forward ? std::min(preloadTime,gait.preload+dt) : 0.f;
    const float target=forward && (gait.moving || gait.preload>=preloadTime)
                       ? (speedBoost ? runSpeed : walkSpeed)*plant.state.strideScale : 0.f;
    const float oldSpeed=gait.speed;
    const float acceleration=(speedBoost ? 1.78f : .68f)*plant.state.accelerationScale;
    gait.speed+=std::clamp(target-oldSpeed,-deceleration*dt,acceleration*dt);
    const float travel=.5f*(oldSpeed+gait.speed)*dt;
    const bool moving=travel>0;
    const float run=std::clamp((gait.speed-walkSpeed)/(runSpeed-walkSpeed),0.f,1.f);
    const float drive=std::min(1.f,gait.speed/walkSpeed);
    const float brake=gait.brake.follow(oldSpeed>target ? .45f+.55f*drive : 0.f,10.f,1.f,dt,1.f);
    const float loadUp=forward && plant.state.accelerationScale>0 ? (1.f-drive)*gait.preload/preloadTime : 0.f;
    const bool supportingLeft=gait.moving ? !gait.swingLeft : !gait.nextLeft;
    follow(gait.shift,(supportingLeft ? 1.f : -1.f)*loadUp,9.f);
    float launchIn=-1;
    if(pivot.active()) {
        pivot.step(dt*plant.state.strideScale,gait.left,gait.right,robert->rotation.y());
        robert->rotation.y()=wrap_angle(robert->rotation.y());
    } else if(moving) {
        // Braking continues along the old heading even on a reverse input.
        const float yaw=robert->rotation.y()*float(MY_PI)/180.f;
        robert->position+=Vector3f(std::sin(yaw),0,std::cos(yaw))*travel;
        if(!gait.moving) {
            gait.begin(gait.nextLeft,run);
            gait.nextLeft=!gait.nextLeft;
        }
        const float takeoff=launchPhase*gait.span;
        if(run>.72f && gait.distance<takeoff && gait.distance+travel>=takeoff)
            gait.flight.time=-dt*(takeoff-gait.distance)/travel;
        // Commit only the last fraction of a braking step. An earlier
        // throttle change can still resume the unbroken walking cycle.
        const float ahead=stopping_distance();
        if(gait.remaining || (target==0 && gait.speed<.75f && brake>.2f &&
                               ahead+travel<gait.span-gait.distance))
            gait.settle(dt,travel,ahead);
        else
            gait.advance(travel,run);
        if(run>.72f) launchIn=(launchPhase*gait.span-gait.distance)/gait.speed;
    } else {
        gait.settle(dt);
    }
    gait.idle=(requested || moving || gait.remaining || steering) ? 0.f : gait.idle+dt;
    gait.moving=moving;
    const float rise=gait.flight.update(dt);
    const float impact=gait.flight.impact.value;

    const float upperLegLength=(lKnee->parent->position+lKnee->position).norm();
    const float lowerLegLength=(lAnkle->parent->position+lAnkle->position).norm();
    const float reach=upperLegLength+lowerLegLength;
    // Absorb the stride in the pelvis rather than clamping the IK endpoint.
    // Counteract the tilted hip plane so bent knees cannot pull the planted
    // ankle sideways. Apply the same drop to the belt and torso.
    const float radius=std::max(std::abs(gait.left.z),std::abs(gait.right.z));
    // At speed, carry a bent knee through mid-stance. This avoids a
    // second upward pulse competing with the ballistic flight arc.
    const float walkBend=.02f+.04f*drive+.21f*radius*radius;
    const float sway=gait.sway.follow(balance.lateral,12.f,1.f,dt,.24f);
    const float trim=gait.trim.follow(balance.fore,9.f,1.f,dt,.09f);
    const float stroke=gait.stroke.follow(balance.compliance,17.f,.95f,dt,.057f);
    // The previous plant step determines the floor below each shoe.
    // Carry the supporting surface down through the leg solver only once.
    for(int i=0;i<2;++i) {
        const float lift=i ? gait.right.lift : gait.left.lift;
        balance.groundOffset[i]=plant.state.sink[i]/Dynamics::metres*
            std::max(0.f,1.f-(lift+rise)/.12f);
    }
    const float settleDepth=std::max(balance.groundOffset[0],balance.groundOffset[1]);
    const float kneeYield=.0006f*(std::abs(plant.pitch(7))+std::abs(plant.pitch(12)));
    const float bend=kneeYield+stroke+plant.state.response+settleDepth+walkBend+run*(.225f-walkBend)+impact
                            +.055f*std::abs(gait.shift)+.045f*brake;
    // A forward brace can outlast the braking lean. Keep enough knee
    // flexion to level that sole within the ankle's +3 degree stop.
    const float brace=std::max({0.f,gait.left.z,gait.right.z});
    const float compression=std::max(bend,std::min(.225f,.02f+.265f*brace*brace));
    const double spread=hipSpread*MY_PI/180.0;
    const double neutral=(reach-.02f)*std::cos(spread);
    const float stance=gait.hipX+(reach-.02f)*std::sin(spread);
    lHip->position.x()=gait.hipX+sway;
    rHip->position.x()=-gait.hipX+sway;

    // Intersect the two support chains' height limits. At a chosen
    // ankle pitch the shin fixes the knee, leaving the thigh to cover
    // the remaining reach. Project out lateral travel before solving IK.
    float low=0, high=reach;
    auto constrain=[&](Foot f,float side,float yaw,const ModelNode* hip) {
        const float theta=yaw*float(MY_PI)/180.f;
        const float x=side*stance*std::cos(theta)-hip->position.x();
        const float z=f.z-side*stance*std::sin(theta);
        auto height=[&](float pitch) {
            const float dz=z-lowerLegLength*std::sin(pitch);
            const float h=lowerLegLength*std::cos(pitch)
                         +std::sqrt(std::max(0.f,upperLegLength*upperLegLength-dz*dz));
            return std::sqrt(std::max(0.f,h*h-x*x));
        };
        const float straight=std::asin(std::clamp(z/reach,-1.f,1.f));
        const float surface=balance.groundOffset[side>0 ? 0 : 1];
        high=std::min(high,height(std::min(.051f,straight))-.0015f+f.lift-surface);
        // A raised foot may pitch freely. Ease out the lower bound with
        // clearance so the leg can fold during swing.
        low=std::max(low,height(-.52f-.6f*f.lift)+f.lift-surface);
    };
    constrain(gait.left,1,pivot.leftYaw,lHip);
    constrain(gait.right,-1,pivot.rightYaw,rHip);
    // At an incompatible pair of limits prioritise reach over the
    // preferred compression, so the support leg does not leave the floor.
    const double preferred=(reach-compression)*std::cos(spread);
    const double height=std::min<double>(high,std::max<double>(low,preferred));
    const float drop=neutral-height-rise;
    lHip->position.y()=rHip->position.y()=groundPlane+ankleHeight+rise+height;
    pelvis->position.x()=gait.pelvisBase.x()+sway;
    pelvis->position.y()=gait.pelvisBase.y()-drop;

    // Standard 2-bone IK
    // Solve the leg in the local yz-plane using the law of cosines.
    auto solve_ik_leg = [&](float targetZ, float targetY, float& hipAngle, float& kneeAngle) {
        float down = -targetY;
        float back = -targetZ;
        // Clamp reach before acos. A fully straight or folded limb makes the knee direction
        // ambiguous.
        float dist = std::sqrt(down * down + back * back);
        float minReach = std::fabs(upperLegLength - lowerLegLength) + 0.001f;
        float maxReach = upperLegLength + lowerLegLength - 0.001f;
        dist = std::clamp(dist, minReach, maxReach);

        float cosKnee =
            (dist * dist - upperLegLength * upperLegLength - lowerLegLength * lowerLegLength) /
            (2.0f * upperLegLength * lowerLegLength);
        cosKnee = std::clamp(cosKnee, -1.0f, 1.0f);

        float kneeRadians = std::acos(cosKnee);
        float hipRadians = std::atan2(back, down) -
            std::atan2(lowerLegLength * std::sin(kneeRadians),
                       upperLegLength + lowerLegLength * std::cos(kneeRadians));

        hipAngle = hipRadians * 180.0f / MY_PI;
        kneeAngle = kneeRadians * 180.0f / MY_PI;
    };

    // Solve the lateral plane on every step so pelvic sway cannot move a planted ankle.
    // Rotating a point at the stance radius by the shoe's local yaw keeps
    // the supporting ankle at a fixed world position. Cancel the hip roll
    // at the sole bearing before applying the independent foot heading.
    auto poseLeg=[&](Foot f,float side,float yaw,Links& links,
                     ModelNode* hip,ModelNode* knee,ModelNode* ankle) {
        const float theta=yaw*float(MY_PI)/180.f;
        const float x=side*stance*std::cos(theta)-hip->position.x();
        const float down=height-f.lift+balance.groundOffset[side>0 ? 0 : 1];
        // Preserve the original neutral rig exactly, without a round trip
        // through trigonometry at the static export pose.
        const bool neutralLeg=settleDepth==0 && height==neutral && sway==0 && yaw==0 && f.lift==0;
        const float roll=neutralLeg ? side*hipSpread : std::atan2(x,down)*180.f/float(MY_PI);
        const float y=neutralLeg ? -reach+.02f : -std::hypot(x,down);
        f.z-=side*stance*std::sin(theta);
        hip->rotation.z()=roll;
        links.bearing->rotation.z()=-roll;
        links.toe->rotation.y()=24.f*side+yaw;
        float a,b;
        solve_ik_leg(f.z,y,a,b);
        hip->rotation.x()=a;
        knee->rotation.x()=b;
        const float pitch=-44.f*f.lift*std::clamp(f.z/.48f,-1.f,1.f);
        ankle->rotation.x()=std::clamp(-a-b+pitch,-30.f,3.f);
    };
    poseLeg(gait.left,1,pivot.leftYaw,leftLinks,lHip,lKnee,lAnkle);
    poseLeg(gait.right,-1,pivot.rightYaw,rightLinks,rHip,rKnee,rAnkle);

    // Weight shifts toward the planted foot at mid-stride. The arms
    // follow the opposite leg with a small lag and flex on the forward pass.
    const float phase=std::clamp((gait.right.z-gait.left.z)/(1.16f+.56f*run),-1.f,1.f);
    const float load=(gait.right.lift-gait.left.lift)/(.19f+.12f*run);
    follow(gait.swing,phase,12.f);
    follow(gait.weight,std::clamp(load+gait.shift,-1.f,1.f),12.f);
    follow(gait.lean,3.f*loadUp+drive*(2.f+5.f*run),6.f);
    const float swing=gait.swing*(9.f+9.f*run);
    lShoulder->rotation.x()=-swing+plant.pitch(4);
    rShoulder->rotation.x()= swing+plant.pitch(9);
    leftLinks.pose(lHip->rotation.x(),lKnee->rotation.x(),lShoulder->rotation.x(),1,impact,dt);
    rightLinks.pose(rHip->rotation.x(),rKnee->rotation.x(),rShoulder->rotation.x(),-1,impact,dt);
    const float flex=13.f+drive*4.f+run*15.f;
    leftLinks.elbow->rotation.x()=-flex-.46f*swing+plant.pitch(5);
    rightLinks.elbow->rotation.x()=-flex+.46f*swing+plant.pitch(10);

    // Braking transfers momentum forward. The rigid backpack trails
    // the torso on its own damped mount and rebounds after touchdown.
    pack->rotation.x()=gait.packPitch.follow(-.22f*gait.lean-.8f*brake+22.f*impact,14.f,.98f,dt,2.5f);
    pack->rotation.z()=gait.packRoll.follow(1.4f*gait.weight,13.f,1.f,dt,1.5f);
    waistJoint->position=gait.waistBase+Vector3f(sway+.095f*gait.weight,-drop,trim);
    waistJoint->rotation={gait.lean+3.4f*brake+plant.pitch(0)+plant.pitch(1),gait.chest-4.f*gait.swing,-2.f*gait.weight};
    // Only the optics scan at rest. Fade out the scan on a new command.
    neck->rotation={plant.pitch(3)-.8f*waistJoint->rotation.x(),gait.aim-waistJoint->rotation.y(),
                    -.85f*waistJoint->rotation.z()};
    balance.sample(*robert,dt,dt>0 ? (gait.speed-oldSpeed)/dt : 0.f,gait.shift,run,launchIn);
    plant.step(balance.state,dt,gait.speed,travel);
}

void update_model(float dx,float dz,float dt,bool speedBoost) {
    if(dt<=0) return;
    const int steps=std::max(1,int(std::ceil(dt*120.f)));
    for(int i=0;i<steps;++i) {
        advancePose(dx,dz,dt/steps,speedBoost);
        if(helmetDebris) helmetMotion.step(helmetDebris.get(),dt/steps);
    }
}

// Rebuild world-space geometry after posing. TriangleList owns the allocations, while draw
// only borrows them.
const std::vector<Eigen::Vector3f>& rasterize_model() {
    TriangleList.clear();
    collectRobertMeshes(robert.get(), Eigen::Matrix4f::Identity(), TriangleList);

    // The rasterizer expects vertices in front of its near plane.
    if(helmetDebris && (helmetDebris->position-robert->position).norm()<(camera==5?3.f:12.f))
        collectRobertMeshes(helmetDebris.get(),Matrix4f::Identity(),TriangleList);
    drawStudio(r, TriangleList, *robert, *lAnkle, *rAnkle, camera, antialias,balance.state,loadView,recording);
    return r.frame_buffer();
}

// GLFW handles input and presentation. Projection, visibility and shading all run on the CPU.
int run_glfw(const Controller& controller) {
    // 1. Initialise GLFW library
    if (!glfwInit()) {
        std::cerr << "Failed to initialize GLFW\n";
        return -1;
    }

    // 2. Create GLFW window
    GLFWwindow* window = glfwCreateWindow(renderWidth, renderHeight, "Walk", NULL, NULL);
    if (!window) {
        glfwTerminate();
        return -1;
    }
    glfwMakeContextCurrent(window);

    std::vector<unsigned char> color_buffer(renderWidth * renderHeight * 3);
    int frame_count = 0;
    bool lastKit = false, lastAA = false, lastLoad = false, lastSoil=false, lastPower=false, lastPump=false;
    bool lastHead=false, lastReset=false, lastTrip=false, lastLine=false, lastFrame=false;
    int renderedCamera = -1;
    float lastFrameTime = glfwGetTime();

    while (!glfwWindowShouldClose(window)) {
        // 3. Poll for any user inputs
        glfwPollEvents();

        if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS) break;
        // Freeze input and route progress while inspecting a pose.
        for (int key=0;key<=6;++key)
            if (glfwGetKey(window,GLFW_KEY_0+key)==GLFW_PRESS) set_camera(key);
        const bool toggle = glfwGetKey(window, GLFW_KEY_M)==GLFW_PRESS;
        if (toggle && !lastKit && current_plant().fallTime==0) { set_equipment(!equipment()); renderedCamera=-1; }
        lastKit=toggle;
        const bool aa = glfwGetKey(window,GLFW_KEY_F)==GLFW_PRESS;
        if (aa && !lastAA) { set_antialias(!antialias); renderedCamera=-1; }
        lastAA=aa;
        const bool loadKey=glfwGetKey(window,GLFW_KEY_L)==GLFW_PRESS;
        if(loadKey && !lastLoad) {
            set_load_view(!loadView);
            renderedCamera=-1;
            if(!loadView) glfwSetWindowTitle(window,"Walk");
        }
        lastLoad=loadKey;
        // Rising-edge controls also work in the paused inspection views.
        const bool release=glfwGetKey(window,GLFW_KEY_N)==GLFW_PRESS;
        if(release && !lastHead && eject_head()) renderedCamera=-1;
        lastHead=release;
        const bool reset=glfwGetKey(window,GLFW_KEY_R)==GLFW_PRESS;
        const bool trip=glfwGetKey(window,GLFW_KEY_B)==GLFW_PRESS;
        const bool line=glfwGetKey(window,GLFW_KEY_V)==GLFW_PRESS;
        const bool frame=glfwGetKey(window,GLFW_KEY_J)==GLFW_PRESS;
        if(reset && !lastReset) {
            if(!initialize_walk()) return -1;
            renderedCamera=-1;
        }
        if(trip && !lastTrip) trip_robot();
        if((line && !lastLine) || (frame && !lastFrame)) {
            auto config=plant_config();
            if(line && !lastLine) config.rupture=true;
            if(frame && !lastFrame) config.weakened=true;
            configure_plant(config);
            renderedCamera=-1;
        }
        lastReset=reset; lastTrip=trip; lastLine=line; lastFrame=frame;
        const bool soil=glfwGetKey(window,GLFW_KEY_G)==GLFW_PRESS;
        const bool power=glfwGetKey(window,GLFW_KEY_P)==GLFW_PRESS;
        const bool pump=glfwGetKey(window,GLFW_KEY_H)==GLFW_PRESS;
        if((soil && !lastSoil) || (power && !lastPower) || (pump && !lastPump)) {
            auto config=plant_config();
            if(soil && !lastSoil) config.terrain=Terrain((int(config.terrain)+1)%4);
            if(power && !lastPower) config.motor=config.motor==1 ? .25f : 1.f;
            if(pump && !lastPump) config.pump=config.pump==1 ? 0.f : 1.f;
            configure_plant(config);
            renderedCamera=-1;
        }
        lastSoil=soil; lastPower=power; lastPump=pump;

        // Get time since last frame
        // Limit one simulation step to 50 ms to bound travel after a long frame or pause.
        float now = glfwGetTime();
        float dt = std::min(0.05f, now - lastFrameTime);
        lastFrameTime = now;

        if (!camera) {
            const Movement input=controller(window,{robert->position.x(),robert->position.z()});
            update_model(input.dx,input.dz,dt,input.sprint);
        }
        if (!camera || camera!=renderedCamera) {
            rasterize_model();
            renderedCamera=camera;
            const auto config=plant_config();
            const char* soilName=config.terrain==Terrain::Deck?"Deck":config.terrain==Terrain::Clay?"Clay":config.terrain==Terrain::Saturated?"Saturated":"Gravel";
            const auto& ps=current_plant();
            char title[256];
            if(ps.failure!=Failure::None) {
                const char* reason=ps.failure==Failure::Trip ? "Trip" :
                    ps.failure==Failure::Member ? "Section failure" : "Ground failure";
                std::snprintf(title,sizeof(title),"%s | %s | Tilt %.1f deg | Peak impact %.1f kNs | R reset",
                              reason,ps.resting?"Rest":"Falling",ps.tilt,ps.impactKNs);
            } else if(loadView) {
                const auto& legs=current_dynamics().legs;
                std::snprintf(title,sizeof(title),
                    "Est. L/R  |  Ground %.0f / %.0f kN  |  Hip %.0f / %.0f   Knee %.0f / %.0f   Ankle %.0f / %.0f kNm",
                    legs[0].normalKN,legs[1].normalKN,legs[0].hipKNm,legs[1].hipKNm,
                    legs[0].kneeKNm,legs[1].kneeKNm,legs[0].ankleKNm,legs[1].ankleKNm);
            } else {
                std::snprintf(title,sizeof(title),
                    "%s | %.1f km/h | Motor %.0f%% | Pump %s %.1f MPa | Sink %.0f / %.0f mm",
                    soilName,ps.speed*3.6f,config.motor*100,config.pump?"on":"off",ps.pressure,
                    1000*ps.sink[0],1000*ps.sink[1]);
            }
            if(!loadView && ps.failure==Failure::None &&
               (config.rupture || config.weakened || config.terrain==Terrain::Saturated)) {
                std::snprintf(title,sizeof(title),"%s %.0f%% | Section %.2fx | %s %.1f MPa | Lost %.1f L | R reset",
                    soilName,100*ps.groundDamage,ps.sections[ps.critical].utilization,
                    ps.isolated?"Isolated":config.rupture?"Leak":"Rail",ps.pressure,ps.lostLitres);
            }
            glfwSetWindowTitle(window,title);
        }

        // 5. Collect all pixels from the rasterizer and place them into the OpenGL frame
        // Pack rows as RGB bytes. The negative pixel zoom below flips the top-first CPU
        // buffer for OpenGL.
        const auto& fb = r.frame_buffer();
        for (int i = 0; i < fb.size(); i++) {
            color_buffer[i*3] = std::clamp(static_cast<int>(fb[i].x()), 0, 255); // R
            color_buffer[i*3+1] = std::clamp(static_cast<int>(fb[i].y()), 0, 255); // G
            color_buffer[i*3+2] = std::clamp(static_cast<int>(fb[i].z()), 0, 255); // B
        }

        // 6. Clear the window and set up for the next frame
        glClear(GL_COLOR_BUFFER_BIT); // Clear the window
        // On high-density displays the framebuffer size differs from the window size.
        // https://stackoverflow.com/questions/70907459/glfw-window-on-macbook-16-displaying-content-only-in-upper-left-of-window
        int fbWidth, fbHeight;
        glfwGetFramebufferSize(window, &fbWidth, &fbHeight);
        glViewport(0, 0, fbWidth, fbHeight);
        glPixelZoom(float(fbWidth) / renderWidth, -float(fbHeight) / renderHeight);
        glRasterPos2i(-1, 1); // Rasterizer origin set to top-left corner

        // 7. Push the matrix to the OpenGL frame using glDrawPixels
        // (This is initially stored in a hidden buffer)
        glDrawPixels(renderWidth, renderHeight, GL_RGB, GL_UNSIGNED_BYTE, color_buffer.data());

        // 8. Swap the current buffer with the hidden buffer to display what we just drew
        glfwSwapBuffers(window);
        if (camera) glfwWaitEventsTimeout(.05);

        if (frame_count % 60 == 0) {
            std::cout << "frame count: " << frame_count << '\n';
        }
        frame_count++;
    }
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}

// Bind pointers once after building the tree. Joint names must match the model definition
// exactly.
bool initialize_walk() {
    helmetDebris.reset();
    helmetMotion=HelmetFlight{};
    gait = {};
    robert = buildRobertModel();
    fit_model07(*robert);
    r.set_vertex_shader(vertex_shader);
    r.set_fragment_shader(shadeSurface);
    set_camera(0);
    set_antialias(true);

    pack = findNodeByName(robert.get(), "Robert Pack mount");
    pelvis = findNodeByName(robert.get(), "Robert Pelvis");
    neck = findNodeByName(robert.get(), "Robert Neck Joint");
    waistJoint = findNodeByName(robert.get(), "Robert Waist Joint");
    lShoulder = findNodeByName(robert.get(), "Robert Left Shoulder Joint");
    rShoulder = findNodeByName(robert.get(), "Robert Right Shoulder Joint");
    lHip = findNodeByName(robert.get(), "Robert Left Hip Joint");
    lKnee = findNodeByName(robert.get(), "Robert Left Knee Joint");
    lAnkle = findNodeByName(robert.get(), "Robert Left Ankle Joint");
    rHip = findNodeByName(robert.get(), "Robert Right Hip Joint");
    rKnee = findNodeByName(robert.get(), "Robert Right Knee Joint");
    rAnkle = findNodeByName(robert.get(), "Robert Right Ankle Joint");

    if (!pack || !pelvis || !neck || !leftLinks.bind("Left") || !rightLinks.bind("Right") || !waistJoint || !lShoulder || !rShoulder || !lHip || !rHip ||
        !lKnee || !rKnee || !lAnkle || !rAnkle) {
        std::cerr << "Could not bind the walking rig to its named joints.\n";
        return false;
    }
    gait.waistBase=waistJoint->position;
    gait.pelvisBase=pelvis->position;
    gait.hipX=lHip->position.x();
    balance={};
    balance.chains[0]={lHip,lKnee,lAnkle,lShoulder,leftLinks.elbow};
    balance.chains[1]={rHip,rKnee,rAnkle,rShoulder,rightLinks.elbow};
    balance.pelvis=pelvis;
    balance.chest=neck->parent;
    balance.pack=pack;
    balance.head=neck;
    fall=Fall{};
    plant=Plant{};
    plant.bind(balance);
    set_load_view(false);
    advancePose(0,0,0,false);
    return true;
}

void configure_showcase(int size, bool video) {
    recording=video;
    use_model07(true);
    r = rst::rasterizer(size,size);
}

int run_walk(const Controller& controller) {
    use_model07(true);
    if (!initialize_walk()) return 1;
    return run_glfw(controller);
}
