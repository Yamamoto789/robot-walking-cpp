#include "Plant.hpp"
#include "Studio.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>

namespace {
using V=Vector3f;
using M=Matrix3f;
M skew(V a) {
    M m;
    m<<0,-a.z(),a.y(), a.z(),0,-a.x(), -a.y(),a.x(),0;
    return m;
}
constexpr float metre=Dynamics::metres;
constexpr float padArea=4.6f; // effective tread area per foot, square metres
constexpr float maxPressure=34, displacement=.055f, storage=.008f;
}

// The fourteen bodies follow the existing rig. Dimensions (metres) specify
// equivalent inertia boxes. Offsets are relative to the pivot in rig units.
void Plant::bind(const Balance& b) {
    auto link=[&](int n,int parent,const ModelNode* joint,float mass,V offset,V size,bool hinge=false) {
        auto& body=links[n];
        rate[n].setZero();
        deflection[n].setZero();
        body.axes.setIdentity();
        body.parent=parent; body.joint=joint; body.mass=mass;
        body.offset=offset; body.dimensions=size; body.hinge=hinge;
    };
    link(0,-1,b.pelvis,7,V::Zero(),{4,2.6f,2.7f});
    link(1,0,b.chest->parent,19,{0,.605f,0},{5,3.2f,3});
    link(2,1,b.pack,6,{0,0,-.76f},{3.5f,4,1.6f});
    link(3,1,b.head,2,{0,.38f,0},{1.9f,2,1.8f});
    for(int i=0;i<2;++i) {
        const auto& c=b.chains[i];
        int k=4+5*i;
        link(k,1,c.shoulder,1.5f,{0,-.37f,0},{1.4f,1.9f,1.4f});
        link(k+1,k,c.elbow,1.5f,{0,-.54f,0},{1.3f,2.8f,1.4f},true);
        link(k+2,0,c.hip,4,{0,-.681f,0},{1.7f,3.48f,1.7f});
        link(k+3,k+2,c.knee,4,{0,-1.145f,0},{2,5.86f,2},true);
        link(k+4,k+3,c.ankle,2,{0,-.48f,.13f},{2.1f,1.4f,3.2f});
    }
}

// Project the joint response back onto the visible pitch axis. Grounded
// legs are corrected through pelvis height to preserve the foot constraint.
float Plant::pitch(int i) const {
    return deflection[i].dot(links[i].axes.col(0))*57.29578f;
}

// Electric motor torque falls above base speed at constant power.
// Six double-acting hydraulic assists share a pressure rail. Allocate
// actual cylinder flow proportionally when the accumulator runs low.
void Plant::actuate(float dt) {
    float requested=0,total=0,missing=0;
    state.motorKW=state.hydraulicKW=0;
    for(int i=1;i<14;++i) {
        auto& a=state.drive[i];
        const int idx=i>=4 ? (i-4)%5 : -1;
        const bool leg=idx>=2 && !(config.rupture && i<9);
        const float stall=i==1 ? 4400.f : i<4 ? 1350.f : !leg ? 680.f : idx==4 ? 950.f : 2750.f;
        const float ratedKW=stall*(idx>=2?2.3f:3.f);
        a.limit=config.motor*std::min(stall,ratedKW/std::max(.001f,a.speed));
        a.motor=std::min(a.demand,a.limit);
        a.power=a.motor*a.speed;
        state.motorKW+=a.power;
        const float piston=idx==4 ? .4f*displacement : displacement;
        const float capacity=piston*state.pressure*1000.f*.91f;
        const float opening=leg ? std::min(1.f,(a.demand-a.motor)/std::max(.001f,capacity)) : 0.f;
        a.hydraulic=capacity*opening;
        a.flow=piston*a.speed*opening;
        requested+=a.flow;
    }
    // Pump, leakage, accumulator compliance and relief. A disabled pump
    // still leaves the finite charge already stored on the rail.
    state.pumpFlow=.154f*config.pump*std::clamp((maxPressure-state.pressure)/3.f,0.f,1.f);
    // A broken left supply line loses flow until the shutoff valve
    // trips. The right circuit can then recharge from the common pump.
    if(config.rupture) state.leakTime+=dt;
    state.isolated=config.rupture && state.leakTime>=.75f;
    const float bleed=.00006f*state.pressure;
    const float orifice=config.rupture && !state.isolated ?
        .37f*std::sqrt(state.pressure/32.f) : 0.f;
    state.leakFlow=std::min(orifice,std::max(0.f,state.pumpFlow+
        storage*state.pressure/std::max(dt,.00001f)-bleed));
    state.lostLitres+=state.leakFlow*dt*1000;
    const float leak=bleed+state.leakFlow;
    const float available=state.pumpFlow+storage*state.pressure/std::max(dt,.00001f)-leak;
    const float ratio=requested>0 ? std::clamp(available/requested,0.f,1.f) : 1.f;
    state.discharge=requested*ratio;
    for(auto& a:state.drive) {
        a.flow*=ratio;
        a.hydraulic*=ratio;
        a.deficit=std::max(0.f,a.demand-a.motor-a.hydraulic);
        total+=a.demand;
        missing+=a.deficit;
        state.hydraulicKW+=a.hydraulic*a.speed;
    }
    const float p=state.pressure+dt*(state.pumpFlow-state.discharge-leak)/storage;
    state.relief=dt>0 ? std::max(0.f,p-maxPressure)*storage/dt : 0.f;
    state.pressure=std::clamp(p,0.f,maxPressure);
    state.shortage+=(missing/std::max(total,1.f)-state.shortage)*(1-std::exp(-5*dt));
}

// Yield pressure plus hardening. Plastic settlement stays in the patch
// after lift-off. Retain a bounded set of world-space tracks for revisits.
void Plant::ground(const Dynamics& d,float dt) {
    const bool saturated=config.terrain==Terrain::Saturated;
    const bool soft=config.terrain==Terrain::Clay || saturated;
    state.shearRatio=0;
    state.groundDamage=0;
    state.bearing=soft ? 55.f : config.terrain==Terrain::Gravel ? 115.f : 900.f;
    const float modulus=soft ? 590.f : 1550.f; // kPa per metre
    for(int i=0;i<2;++i) {
        const auto& foot=d.legs[i];
        auto& index=trackIndex[i];
        state.stress[i]=foot.normalKN/padArea;
        if(foot.planted && index<0) {
            for(int j=0;j<int(state.tracks.size());++j) {
                const auto& t=state.tracks[j];
                if(t.depth>0 && (t.center-foot.contact).squaredNorm()<.09f) index=j;
            }
            if(index<0) {
                do {index=cursor; cursor=(cursor+1)%int(state.tracks.size());}
                while(index==trackIndex[1-i]);
                const V front=links[8+5*i].axes.col(2);
                state.tracks[index]={foot.contact,0,std::atan2(front.x(),front.z())};
            }
        }
        if(foot.planted) {
            auto& t=state.tracks[index];
            // Ultimate bearing and frictional shear are separate from
            // ordinary compaction. Plastic damage remains on this patch.
            const float q=state.stress[i];
            const float shear=std::hypot(foot.reaction.x(),foot.reaction.z())/padArea;
            const float strength=saturated ? 4.f+.09f*q : soft ? 28.f+.48f*q :
                                 config.terrain==Terrain::Gravel ? 65.f+.75f*q : 500.f+q;
            const float ultimate=saturated ? 84.f : soft ? 240.f :
                                 config.terrain==Terrain::Gravel ? 620.f : 1500.f;
            const float ratio=std::max(q/ultimate,shear/strength);
            state.shearRatio=std::max(state.shearRatio,shear/strength);
            t.damage=std::min(1.f,t.damage+dt*2.4f*std::max(0.f,ratio-1.f));
            state.groundDamage=std::max(state.groundDamage,t.damage);
            const float target=std::clamp((q-state.bearing)/modulus,0.f,.32f)+.57f*t.damage;
            if(t.damage>=1 && state.failure==Failure::None) state.failure=Failure::Ground;
            t.depth+=std::max(0.f,target-t.depth)*(1-std::exp(-10*dt));
            state.sink[i]=t.depth;
        } else {
            index=-1;
            state.sink[i]*=std::exp(-22*dt);
        }
    }
    // Reserve enough bearing area for a single loaded foot. The speed
    // governor acts before a large impact and backs off further as soil yields.
    const float margin=std::min(1.f,state.bearing*padArea/Dynamics::weightKN);
    const float terrain=std::max(.28f,margin-.42f*std::max(state.sink[0],state.sink[1]));
    const float drive=std::clamp(.75f*config.motor+.25f*config.pump,0.f,1.f);
    const float available=std::clamp(1.f-1.5f*std::max(0.f,state.shortage-.18f),.22f,1.f);
    const float hose=config.rupture ? .42f+.20f*state.pressure/maxPressure : 1.f;
    state.strideScale=std::min(terrain,available*std::sqrt(drive))*hose;
    state.accelerationScale=std::min(terrain,drive*available)*hose;
}

// Equivalent hollow circular section under axial force, bending and
// torsion. Dimensions and yield strength are artistic design parameters.
// A sustained overload progressively removes the effective section.
void Plant::strength(const Dynamics& d,float dt) {
    state.critical=0;
    for(int i=0;i<6;++i) {
        const int side=i/3, joint=i%3;
        const auto& foot=d.legs[side];
        const auto& member=links[6+5*side+joint];
        const V axis=member.axes.col(1);
        const V moment=(foot.cop*metre-member.pivot).cross(foot.reaction);
        const float torsion=std::abs(axis.dot(moment));
        const float bending=axis.cross(moment).norm();
        const float axial=std::abs(axis.dot(foot.reaction));
        const float radius=joint==2 ? .29f : .42f, inner=radius*.78f;
        const float area=3.14159265f*(radius*radius-inner*inner);
        const float section=area*(radius*radius+inner*inner)/(4.f*radius);
        auto& s=state.sections[i];
        const float remaining=(config.weakened && i==1 ? .055f : 1.f)*(1-.55f*s.damage);
        // Effective elbow-to-support spans for these local joint inserts.
        const auto beam=bendBeam(radius,remaining,joint==2 ? .55 : .9,bending);
        s.deflectionMM=float(beam.deflection*1000);
        const float normal=axial/(area*remaining)+float(beam.stressMPa*1000);
        const float shear=torsion/(2*section*remaining);
        s.equivalentMPa=std::hypot(normal,1.73205f*shear)*.001f;
        s.utilization=s.equivalentMPa/460.f;
        if(s.utilization>state.sections[state.critical].utilization) state.critical=i;
        s.damage=std::min(1.f,s.damage+dt*3.f*std::max(0.f,s.utilization-1.f));
        if(s.damage>=1 && state.failure==Failure::None) state.failure=Failure::Member;
    }
}

// Spatial inverse dynamics on a floating base. Six base coordinates,
// four hinges and nine spherical joints. Each Jacobian maps generalized
// velocities to the velocity of a body's mass centre in the world frame.
// Tonnes, metres and seconds give kN and kNm without a conversion factor.
void Plant::step(const Dynamics& d,float dt,float speed,float travel) {
    constexpr int n=37;
    using J=Eigen::Matrix<float,3,n>;
    using Matrix=Eigen::Matrix<double,n,n>;
    using Forces=Eigen::Matrix<float,n,1>;
    Matrix mass=Matrix::Zero();
    Forces required=Forces::Zero(),delta=Forces::Zero();
    int column[14]{},next=6;
    J linear[14],angular[14];
    state.kineticKJ=0;
    state.speed=speed*metre;
    state.travel+=travel*metre;
    for(int i=0;i<14;++i) {
        auto& b=links[i];
        const auto transform=jointPose(b.joint);
        const M axes=transform.topLeftCorner<3,3>();
        b.pivot=transform.block<3,1>(0,3)*metre;
        const V center=b.pivot+axes*b.offset*metre;
        V accel=V::Zero(),alpha=V::Zero();
        if(dt>0) {
            // Differentiate filtered spatial velocities to reject numerical
            // jitter at IK contact transitions and handle yaw wrap.
            const float f=1-std::exp(-30*dt);
            const Eigen::AngleAxisf rotation(axes*b.axes.transpose());
            const V w=rotation.axis()*(rotation.angle()/dt);
            accel=((center-b.center)/dt-b.velocity)*(f/dt);
            alpha=(w-b.omega)*(f/dt);
            b.velocity+=accel*dt;
            b.omega+=alpha*dt;
        }
        b.center=center; b.axes=axes;
        auto& v=linear[i]; auto& w=angular[i];
        if(i==0) {
            w.setZero(); v.setZero();
            w.middleCols<3>(3).setIdentity();
            v.leftCols<3>().setIdentity();
        } else {
            const int p=b.parent;
            w=angular[p];
            v=linear[p]-skew(b.pivot-links[p].center)*w;
            column[i]=next;
            if(b.hinge) w.col(next++)=axes.col(0);
            else { w.middleCols<3>(next).setIdentity(); next+=3; }
            state.drive[i].speed=(b.omega-links[p].omega).norm();
        }
        v-=skew(center-b.pivot)*w;
        const V sq=b.dimensions.cwiseAbs2();
        const V diag=(V::Constant(sq.sum())-sq)*(b.mass/12.f);
        const M inertia=axes*diag.asDiagonal()*axes.transpose();
        const V torque=inertia*alpha+b.omega.cross(inertia*b.omega);
        required.noalias()+=v.transpose()*(b.mass*(accel+9.81f*V::UnitY()));
        required.noalias()+=w.transpose()*torque;
        mass.noalias()+=b.mass*v.transpose().cast<double>()*v.cast<double>();
        mass.noalias()+=w.transpose().cast<double>()*inertia.cast<double>()*w.cast<double>();
        state.kineticKJ+=.5f*(b.mass*b.velocity.squaredNorm()+b.omega.dot(inertia*b.omega));
    }
    state.dofs=next;
    for(int side=0;side<2;++side) {
        const auto& leg=d.legs[side];
        if(!leg.planted) continue;
        const int k=8+5*side;
        const J contact=linear[k]-skew(leg.cop*metre-links[k].center)*angular[k];
        required.noalias()-=contact.transpose()*leg.reaction;
        // Implicit support impedance in the incremental acceleration solve.
        mass.noalias()+=2500.*contact.transpose().cast<double>()*contact.cast<double>();
    }
    for(int i=1;i<14;++i)
        state.drive[i].demand=required.segment(column[i],links[i].hinge?1:3).norm();
    actuate(dt);
    // Forward correction about the commanded gait. The contact planner
    // supplies the reference trajectory. No motor acts on the free base.
    delta.head<6>()=-required.head<6>();
    for(int i=1;i<14;++i) {
        const auto& a=state.drive[i];
        const int count=links[i].hinge?1:3;
        delta.segment(column[i],count)=required.segment(column[i],count)*
            (-a.deficit/std::max(a.demand,.0001f));
    }
    const Eigen::Matrix<double,n,1> correction=mass.ldlt().solve(delta.cast<double>());
    state.residual=(mass*correction-delta.cast<double>()).norm()/std::max(1.f,delta.norm());
    state.baseCorrection=correction.head<3>().cast<float>();
    // Integrate joint errors in the same world axes as the Jacobians.
    // A finite servo travel stop arrests outward motion at the limit.
    for(int i=0;i<14;++i) {
        const V drive=links[i].hinge ?
            V(links[i].axes.col(0)*float(correction[column[i]])) :
            V(correction.segment<3>(i ? column[i] : 3).cast<float>());
        const float gain=i ? .025f : .012f;
        rate[i]+=dt*(gain*drive-36.f*rate[i]-324.f*deflection[i]);
        deflection[i]+=dt*rate[i];
        if(deflection[i].norm()>.055f) {
            deflection[i]=deflection[i].normalized()*.055f;
            if(rate[i].dot(deflection[i])>0) rate[i].setZero();
        }
    }
    // Integrate vertical tracking error with a damped recovery drive.
    // IK keeps planted soles fixed when the pelvis gives under load.
    const float target=std::clamp(-.25f*state.baseCorrection.y()/metre,-2.f,8.f);
    responseRate+=dt*(target-28*responseRate-196*state.response);
    state.response=std::clamp(state.response+dt*responseRate,-.012f,.065f);
    strength(d,dt);
    ground(d,dt);
}
