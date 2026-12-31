#include "Dynamics.hpp"
#include "Studio.hpp"
#include "robert.hpp"
#include <algorithm>
#include <cmath>

namespace {
Vector3f point(const ModelNode* joint,float y=0,float z=0) {
    return (jointPose(joint)*Vector4f(0,y,z,1)).head<3>();
}
}

// A lumped-mass approximation. The heavy chest and pack move independently
// of the lower frame. The two arms and legs each use separate link centres.
void Balance::sample(const ModelNode& root,float dt,float acceleration,float shift,float run,float launchIn) {
    const Matrix3f axes=rotationMatrix(root.rotation).topLeftCorner<3,3>();
    const Vector3f forward=axes.col(2);
    Vector3f sum=19*point(chest)+6*point(pack,0,-.76f)+7*point(pelvis)+2*point(head);
    Vector3f hips[2],knees[2],ankles[2];
    for(auto& p:state.prints) p.age=std::min(1.f,p.age+dt);
    int supports=0;
    float extra=0;
    for(int i=0;i<2;++i) {
        auto& c=chains[i];
        auto& foot=state.legs[i];
        hips[i]=point(c.hip);
        knees[i]=point(c.knee);
        ankles[i]=point(c.ankle);
        sum+=1.5f*(point(c.shoulder,-.37f)+point(c.elbow,-.54f))
            +4.f*(hips[i]+knees[i])*.5f+4.f*(knees[i]+ankles[i])*.5f
            +2.f*point(c.ankle,-.48f,.13f);

        // Arm a single touchdown only after measurable clearance. Track
        // the descent before the eased swing flattens at floor level.
        const float lift=std::max(0.f,ankles[i].y()-groundPlane-ankleHeight+groundOffset[i]);
        const float last=c.previousLift;
        c.previousLift=lift;
        foot.contact=ankles[i]-Vector3f(0,ankleHeight,0);
        foot.planted=lift<.0001f;
        c.elapsed+=dt;
        if(!foot.planted) {
            c.peakLift=std::max(c.peakLift,lift);
            if(dt>0) c.closing=std::max(c.closing,(last-lift)/dt);
            c.pulse=0;
            continue;
        }
        ++supports;
        if(c.peakLift>.012f) {
            // Recognize a ballistic landing by the absence of prior support.
            // Spread the downward impulse over the knee's compression stroke.
            const bool landing=state.normalKN==0;
            const float velocity=landing ? 9.81f*Dynamics::flightTime*.5f :
                std::min(2.4f,c.closing*Dynamics::metres);
            const float strength=std::clamp(velocity*(landing?.68f:.25f),0.f,1.f);
            state.prints[nextPrint]={foot.contact,0,strength};
            nextPrint=(nextPrint+1)%int(state.prints.size());
            c.elapsed=0;
            c.pulse=velocity*(landing?1.f:.14f);
        }
        c.peakLift=c.closing=0;
        // A half-sine integrates to m * delta-v over the absorption time.
        constexpr float stroke=.20f, pi=3.14159265f;
        if(c.elapsed<stroke)
            extra+=Dynamics::tonnes*c.pulse*pi/(2*stroke)*std::sin(pi*c.elapsed/stroke);
    }
    state.center=sum/Dynamics::tonnes;
    const auto& left=state.legs[0];
    const auto& right=state.legs[1];
    const Vector3f span=left.contact-right.contact;
    // With both feet planted, share the load along their support segment.
    // Preload biases the transfer before the swing foot lifts.
    float share=left.planted ? 1.f : 0.f;
    if(supports==2)
        share=std::clamp((state.center-right.contact).dot(span)/std::max(.01f,span.squaredNorm())
                         +.38f*shift,.04f,.96f);
    // A sustained run must also supply the upward half of the flight
    // impulse before lift-off. Only a planted leg can deliver that push.
    constexpr float push=.16f;
    if(launchIn>=0 && launchIn<push) {
        constexpr float pi=3.14159265f;
        extra+=Dynamics::weightKN*Dynamics::flightTime*pi/(4*push)*std::sin(pi*launchIn/push);
    }
    state.normalKN=supports ? Dynamics::weightKN+extra : 0;
    state.pressure.setZero();
    float demand=0;
    for(int i=0;i<2;++i) {
        auto& foot=state.legs[i];
        const float fraction=i==0 ? share : 1-share;
        foot.normalKN=state.normalKN*fraction;
        // Approximate the centre of pressure along the sole, bounded by
        // the heel and toe. Include the longitudinal braking reaction.
        const float offset=std::clamp(forward.dot(state.center-foot.contact),-.24f,.42f);
        const Vector3f cop=foot.contact+offset*forward;
        const Vector3f force=Vector3f::UnitY()*foot.normalKN+
            forward*(fraction*Dynamics::tonnes*acceleration*Dynamics::metres);
        foot.cop=cop;
        foot.reaction=force;
        auto moment=[&](const Vector3f& joint) {
            return foot.planted ? Dynamics::metres*(cop-joint).cross(force).norm() : 0.f;
        };
        foot.hipKNm=moment(hips[i]);
        foot.kneeKNm=moment(knees[i]);
        foot.ankleKNm=moment(ankles[i]);
        demand=std::max(demand,foot.kneeKNm+.22f*foot.hipKNm+.15f*foot.ankleKNm);
        if(foot.planted) state.pressure+=fraction*cop;
    }
    // Bias the body towards the support foot. Limit travel on fast steps,
    // where momentum carries the centre past the sole. No steering in air.
    if(supports) {
        const Vector3f error=axes.transpose()*(state.pressure-state.center);
        lateral=std::clamp(.32f*error.x(),-.235f,.235f)*(1-.55f*run);
        fore=std::clamp(.22f*error.z(),-.085f,.085f);
    }
    // The unloaded half-weight stance is the neutral pose. High joint
    // demand adds a small damped stroke on top of the ballistic landing.
    compliance=std::clamp((demand-380.f)*.000041f,0.f,.057f);
}
