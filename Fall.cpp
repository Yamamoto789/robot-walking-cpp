#include "Fall.hpp"
#include "Studio.hpp"
#include "robert.hpp"
#include <algorithm>
#include <cmath>

namespace {
using V=Eigen::Vector3d;
using M=Eigen::Matrix3d;
using J=Eigen::Matrix<double,3,37>;
using MassMatrix=Eigen::Matrix<double,37,37>;
constexpr double metre=Dynamics::metres, floorM=groundPlane*metre, degree=.017453292519943295;
M skew(V a) {
    M m;
    m<<0,-a.z(),a.y(), a.z(),0,-a.x(), -a.y(),a.x(),0;
    return m;
}
M axes(const ModelNode* p) {
    return rotationMatrix(p->rotation).topLeftCorner<3,3>().cast<double>();
}
M turn(V a) {
    if(a.squaredNorm()<1e-20) return M::Identity();
    return Eigen::AngleAxisd(a.norm(),a.normalized()).toRotationMatrix();
}
void orient(ModelNode* p,const M& r) {
#if EIGEN_VERSION_AT_LEAST(5,0,0)
    p->rotation=(r.canonicalEulerAngles(2,1,0).reverse()/degree).cast<float>();
#else
    p->rotation=(r.eulerAngles(2,1,0).reverse()/degree).cast<float>();
#endif
}
struct Contact {
    J velocity;
    Eigen::Matrix<double,37,3> response;
    M effective;
    V impulse=V::Zero(),point;
    int link;
};
}

void Fall::begin(Plant& plant,ModelNode& root) {
    auto& s=plant.state;
    s.initialYaw=root.rotation.y();
    speed.setZero();
    // Transfer the mass-weighted linear momentum of the moving machine.
    V com=V::Zero(),momentum=V::Zero();
    M inertia=M::Zero();
    for(const auto& b:plant.links) {
        speed.head<3>()+=b.velocity.cast<double>()*(b.mass/Dynamics::tonnes);
        com+=b.center.cast<double>()*(b.mass/Dynamics::tonnes);
    }
    // Match angular momentum about the mass centre at the handover.
    for(const auto& b:plant.links) {
        const V r=b.center.cast<double>()-com, sq=b.dimensions.cast<double>().cwiseAbs2();
        const M axes=b.axes.cast<double>();
        const V diagonal=(V::Constant(sq.sum())-sq)*(b.mass/12.);
        const M local=axes*diagonal.asDiagonal()*axes.transpose();
        inertia+=local-b.mass*skew(r)*skew(r);
        momentum+=local*b.omega.cast<double>()+b.mass*r.cross(b.velocity.cast<double>());
    }
    speed.segment<3>(3)=inertia.ldlt().solve(momentum);
    speed.head<3>()-=speed.segment<3>(3).cross(com-root.position.cast<double>()*metre);
    // A trip is an external disturbance. Other failures enter using only
    // existing momentum plus the asymmetric loss of support.
    if(s.failure==Failure::Trip) {
        speed.segment<3>(3)+=axes(&root)*V(.87,0,.11);
        speed.head<3>()+=axes(&root)*V(0,0,1.4);
    }
    if(plant.config.terrain==Terrain::Saturated || plant.config.terrain==Terrain::Clay)
        s.soil.reset(root.position.x()*metre,root.position.z()*metre);
    // Release the actual knee fairing and tines. Keep the original pivot
    // as an animation channel so the GLB hierarchy never has to change.
    if(s.sections[1].damage>=1) {
        panel.node=findNodeByName(&root,"Robert Left Knee linkage");
        if(panel.node) {
            const auto pose=jointPose(panel.node);
            start=position=pose.block<3,1>(0,3).cast<double>()*metre;
            panel.reference=pose.topLeftCorner<3,3>().cast<double>();
            const auto& leg=plant.links[7];
            velocity=leg.velocity.cast<double>()+leg.omega.cast<double>().cross(
                position-leg.center.cast<double>())+panel.reference*V(2.5,.3,2.2);
            spin=panel.reference*V(2,1,-1);
            s.detached=true;
        }
    }
    for(int i=0;i<14;++i) body[i].node=nullptr;
    // Cache mesh vertices in each movable joint's own frame. Include
    // helmet tips, the backpack, toes and every decorative child plate.
    auto gather=[&](auto& self,ModelNode* node,int owner,Matrix4f local)->void {
        for(int i=1;i<14;++i) if(plant.links[i].joint==node) owner=i;
        if(node==panel.node) { owner=-1; local.setIdentity(); }
        else if(node==&root || (owner>0 && node==plant.links[owner].joint)) {
            body[owner].node=node;
            body[owner].reference=axes(node);
            local.setIdentity();
        } else local=local*translationMatrix(node->position)*rotationMatrix(node->rotation);
        auto gatherMesh = [&](const std::vector<Triangle>& faces) {
            auto& points=(owner<0 ? panel : body[owner]).points;
            for(const auto& triangle:faces) for(const auto& vertex:triangle.v)
                points.push_back((local*vertex).head<3>()*float(metre));
        };
        gatherMesh(node->mesh);
        if(equipment()) gatherMesh(node->equipmentMesh);
        for(auto& child:node->children) self(self,child.get(),owner,local);
    };
    gather(gather,&root,0,Matrix4f::Identity());
    for(auto& b:body) {
        auto& pts=b.points;
        std::sort(pts.begin(),pts.end(),[](const auto& a,const auto& b) {
            return std::lexicographical_compare(a.data(),a.data()+3,b.data(),b.data()+3);
        });
        pts.erase(std::unique(pts.begin(),pts.end()),pts.end());
    }
    s.drive={};
    s.motorKW=s.hydraulicKW=s.shortage=0;
    s.stress={};
}

// Independent, low-mass debris with a dissipative ground bounce. Convert
// the world transform back to the moving knee frame after every substep.
void Fall::movePanel(PlantState& s,double dt) {
    if(!panel.node) return;
    velocity.y()-=9.81*dt;
    position+=velocity*dt;
    panel.reference=turn(spin*dt)*panel.reference;
    double bottom=1e9;
    for(const auto& p:panel.points)
        bottom=std::min(bottom,position.y()+panel.reference.row(1).dot(p.cast<double>()));
    if(bottom<floorM) {
        position.y()+=floorM-bottom;
        velocity.y()=std::max(0.,-.16*velocity.y());
        velocity*=std::exp(-dt*7.);
        spin*=std::exp(-dt*9.);
    }
    const auto parent=jointPose(panel.node->parent);
    const M inv=parent.topLeftCorner<3,3>().cast<double>().transpose();
    panel.node->position=(inv*(position/metre-parent.block<3,1>(0,3).cast<double>())).cast<float>();
    orient(panel.node,inv*panel.reference);
    s.fragmentTravel=float((position-start).norm());
}

void Fall::step(Plant& plant,ModelNode& root,Dynamics& d,float dt) {
    auto& s=plant.state;
    s.fallTime+=dt;
    plant.actuate(dt);
    for(auto& p:d.prints) p.age=std::min(1.f,p.age+dt);
    if(s.resting) return;
    MassMatrix mass=MassMatrix::Zero();
    Velocity tau=Velocity::Zero();
    J linear[14],angular[14];
    V pivot[14],alpha[14],acc[14];
    M frames[14];
    int column[14]{},next=6;
    std::vector<Contact> contacts;
    const V up=V::UnitY();
    // The stance foot begins inside its own depression. Keep this
    // support surface until the shoe travels past the edge of the rut.
    auto floorUnder=[&](int i,const V& origin) {
        if(i!=8 && i!=13) return floorM-s.soil.depth(origin.x(),origin.z());
        const int k=plant.trackIndex[i==8?0:1];
        if(k<0) return floorM;
        const auto& track=s.tracks[k];
        const V dx=origin-track.center.cast<double>()*metre;
        return floorM-track.depth*std::clamp(1.6-std::hypot(dx.x(),dx.z()),0.,1.);
    };
    // Rebuild the floating-base equations about the *current* geometry.
    // The walking controller and its stance constraints no longer run.
    for(int i=0;i<14;++i) {
        const auto& b=plant.links[i];
        const auto& part=body[i];
        const auto pose=jointPose(part.node);
        frames[i]=pose.topLeftCorner<3,3>().cast<double>();
        pivot[i]=pose.block<3,1>(0,3).cast<double>()*metre;
        J& v=linear[i]; J& w=angular[i];
        if(i==0) {
            v.setZero(); w.setZero();
            v.leftCols<3>().setIdentity(); w.middleCols<3>(3).setIdentity();
            alpha[i].setZero(); acc[i].setZero();
        } else {
            const int parent=b.parent;
            const V r=pivot[i]-pivot[parent],omega=angular[parent]*speed;
            v=linear[parent]-skew(r)*angular[parent];
            w=angular[parent];
            column[i]=next;
            const int count=b.hinge ? 1 : 3;
            if(b.hinge) w.col(next)=frames[i].col(0);
            else w.middleCols<3>(next)=frames[parent];
            acc[i]=acc[parent]+alpha[parent].cross(r)+omega.cross(omega.cross(r));
            alpha[i]=alpha[parent]+omega.cross(w*speed-omega);
            // Passive joint stops and dissipative bearings. A yielded
            // member loses most of its restoring torque.
            const Eigen::AngleAxisd error(axes(part.node)*part.reference.transpose());
            const V displacement=error.axis()*error.angle();
            const int member=i>=11 ? i-8 : i>=6 && i<=8 ? i-6 : -1;
            const bool broken=member>=0 && s.sections[member].damage>=1;
            const double k=broken ? 30 : i<=3 ? 2600 : b.hinge ? 480 : 880;
            const double damping=broken ? 24 : i<=3 ? 360 : 110;
            for(int a=0;a<count;++a) {
                const int j=next+a;
                const double q=b.hinge ? displacement.dot(part.reference.col(0)) : displacement[a];
                const double limit=broken ? 1.4 : i<=3 ? .17 : b.hinge ? .72 : .46;
                const double limitK=std::abs(q)>limit ? 18000 : 0;
                tau[j]-=k*q+limitK*(q-std::clamp(q,-limit,limit))+damping*speed[j];
                mass(j,j)+=dt*(damping+dt*(k+limitK));
            }
            next+=count;
        }
        const V offset=i ? b.offset.cast<double>()*metre :
            plant.links[0].joint->position.cast<double>()*metre;
        const V r=frames[i]*offset,omega=w*speed;
        const J center=v-skew(r)*w;
        const V inertiaBias=acc[i]+alpha[i].cross(r)+omega.cross(omega.cross(r));
        const V sq=b.dimensions.cast<double>().cwiseAbs2();
        const V diag=(V::Constant(sq.sum())-sq)*(b.mass/12.);
        const M inertia=frames[i]*diag.asDiagonal()*frames[i].transpose();
        mass.noalias()+=b.mass*center.transpose()*center;
        mass.noalias()+=w.transpose()*inertia*w;
        tau.noalias()-=center.transpose()*(b.mass*(9.81*up+inertiaBias));
        tau.noalias()-=w.transpose()*(inertia*alpha[i]+omega.cross(inertia*omega));
        if(part.points.empty()) continue;
        // Deepest vertex per quadrant provides a small contact manifold.
        const Vector3f vertical=frames[i].row(1).transpose().cast<float>();
        const double surface=floorUnder(i,pivot[i]);
        double height[4]={.025,.025,.025,.025};
        Vector3f hit[4];
        for(const auto& p:part.points) {
            const double gap=pivot[i].y()+p.dot(vertical)-surface;
            const int quadrant=(p.x()>0)+2*(p.z()>0);
            if(gap<height[quadrant]) {height[quadrant]=gap; hit[quadrant]=p;}
        }
        for(int j=0;j<4;++j) if(height[j]<.025) {
            auto& c=contacts.emplace_back();
            const V arm=frames[i]*hit[j].cast<double>();
            c.velocity=v-skew(arm)*w;
            c.point=pivot[i]+arm;
            c.link=i;
        }
    }
    // Swept rows of spheres approximate the main armour volumes. Skip
    // adjacent joints. The relative Jacobian applies equal and opposite
    // impulses, so internal contacts do not push the machine off the floor.
    struct Ball { V point; double radius; int link; };
    std::vector<Ball> balls;
    for(int i=0;i<14;++i) {
        const auto& b=plant.links[i];
        const V dims=b.dimensions.cast<double>();
        const V center=pivot[i]+frames[i]*(i ? b.offset : b.joint->position).cast<double>()*metre;
        const double radius=.48*dims.minCoeff();
        Eigen::Index axis;
        const double span=dims.maxCoeff(&axis)-2*radius;
        const int count=std::max(1,int(std::ceil(span/radius)));
        for(int a=0;a<=count;++a)
            balls.push_back({center+frames[i].col(axis)*span*(double(a)/count-.5),radius,i});
    }
    struct Pair { Eigen::Matrix<double,1,37> row; Velocity response; double target,impulse=0; };
    std::vector<Pair> pairs;
    const Eigen::LDLT<MassMatrix> factor(mass);
    for(const auto& a:balls) for(const auto& b:balls) {
        const int i=a.link,j=b.link;
        if(i<=j || plant.links[i].parent==j) continue;
        const V diff=a.point-b.point;
        const double r=a.radius+b.radius;
        if(diff.squaredNorm()>=r*r || diff.squaredNorm()<1.e-12) continue;
        const V n=diff.normalized();
        auto& pair=pairs.emplace_back();
        pair.row=n.transpose()*(linear[i]-skew(a.point-pivot[i])*angular[i]
                               -linear[j]+skew(b.point-pivot[j])*angular[j]);
        pair.response=factor.solve(pair.row.transpose());
        pair.target=std::clamp(.12*(r-diff.norm()-.01)/dt,0.,.65);
    }
    speed+=dt*factor.solve(tau);
    for(auto& c:contacts) {
        c.response=factor.solve(c.velocity.transpose());
        c.effective=c.velocity*c.response;
    }
    // Project the normal impulse onto the unilateral contact constraint
    // and the tangential impulse onto a Coulomb friction disk.
    const double mu=plant.config.terrain==Terrain::Saturated ? .31 : .68;
    for(int pass=0;pass<12;++pass) {
      for(auto& p:pairs) {
        const double k=p.row.dot(p.response);
        if(k<1.e-8) continue;
        const double next=std::max(0.,p.impulse+(p.target-p.row.dot(speed))/k);
        speed+=p.response*(next-p.impulse);
        p.impulse=next;
      }
      for(auto& c:contacts) {
        V u=c.velocity*speed;
        const double normal=std::max(0.,c.impulse.y()-u.y()/c.effective(1,1));
        speed+=c.response.col(1)*(normal-c.impulse.y());
        c.impulse.y()=normal;
        u=c.velocity*speed;
        V next=c.impulse-V(u.x()/c.effective(0,0),0,u.z()/c.effective(2,2))*.8;
        next.y()=0;
        if(next.norm()>mu*normal) next*=mu*normal/next.norm();
        next.y()=normal;
        speed+=c.response*(next-c.impulse);
        c.impulse=next;
      }
    }
    for(const auto& p:pairs) s.selfImpulse+=float(p.impulse);
    d.normalKN=0; d.pressure.setZero(); d.legs={};
    for(auto& leg:d.legs) leg.planted=false;
    for(const auto& c:contacts) if(c.impulse.y()>0) {
        const float load=float(c.impulse.y()/dt);
        const Vector3f point=(c.point/metre).cast<float>();
        if(c.link!=8 && c.link!=13)
            s.soil.compress(c.point.x(),c.point.z(),load,dt);
        d.normalKN+=load; d.pressure+=point*load;
        if(c.link==8 || c.link==13) {
            auto& foot=d.legs[c.link==8?0:1];
            foot.planted=true; foot.normalKN+=load; foot.contact=point;
            foot.reaction+=(c.impulse/dt).cast<float>();
        }
    }
    if(d.normalKN>0) {
        d.pressure/=d.normalKN;
        if(d.normalKN*dt>std::max(20.f,s.impactKNs)) {
            s.impactKNs=d.normalKN*dt;
            d.prints[0]={d.pressure,0,1};
        }
    }
    // Damping from broad armour contact once the torso reaches the deck.
    if(s.tilt>65 && d.normalKN>0) speed*=std::exp(-dt*1.35);
    const V translation=speed.head<3>()*dt;
    root.position+=(translation/metre).cast<float>();
    for(int i=0;i<14;++i) {
        auto* node=body[i].node;
        if(plant.links[i].hinge) {
            const bool knee=i==7 || i==12;
            const float desired=node->rotation.x()+float(speed[column[i]]*dt/degree);
            node->rotation.x()=std::clamp(desired,knee?0.f:-125.f,knee?135.f:0.f);
            if(node->rotation.x()!=desired) speed[column[i]]=0;
        }
        else orient(node,turn(speed.segment<3>(i?column[i]:3)*dt)*axes(node));
    }
    // Correct residual penetration, including vertices which first made
    // contact during this substep. This also bounds drift at rest.
    double minY=1e6;
    d.center.setZero();
    for(int i=0;i<14;++i) {
        const auto& b=plant.links[i];
        const auto pose=jointPose(body[i].node);
        const Vector3f vertical=pose.block<1,3>(1,0).transpose();
        const double surface=floorUnder(i,pose.block<3,1>(0,3).cast<double>()*metre);
        for(const auto& p:body[i].points)
            minY=std::min(minY,pose(1,3)*metre+p.dot(vertical)-surface);
        const auto offset=i ? b.offset : b.joint->position;
        d.center+=(pose.block<3,1>(0,3)+pose.topLeftCorner<3,3>()*offset)*(b.mass/Dynamics::tonnes);
    }
    const float lift=float(std::max(0.,-minY)/metre);
    root.position.y()+=lift; d.center.y()+=lift;
    movePanel(s,dt);
    s.clearance=float(minY+lift*metre);
    s.tilt=float(std::acos(std::clamp(axes(&root)(1,1),-1.,1.))/degree);
    s.speed=float(std::hypot(speed[0],speed[2]));
    s.travel+=s.speed*dt;
    s.kineticKJ=float(.5*speed.dot(mass*speed));
    quiet=d.normalKN>0 && s.kineticKJ<.35 ? quiet+dt : 0;
    if(quiet>.42) {
        s.resting=true;
        s.speed=s.kineticKJ=0;
        speed.setZero();
    }
}
