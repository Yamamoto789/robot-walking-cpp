#include "Route.hpp"
#include "Studio.hpp"
#include "robert.hpp"
#include <iostream>
#include <random>
#include <stdexcept>

namespace {
void check(bool ok,const std::string& what) {
    if(!ok) throw std::runtime_error(what);
}
const ModelNode& part(const ModelNode& root,const std::string& name) {
    const std::string target="Robert "+name;
    auto search=[&](auto& self,const ModelNode& node)->const ModelNode* {
        if(node.name==target) return &node;
        for (const auto& child:node.children)
            if(auto* found=self(self,*child)) return found;
        return nullptr;
    };
    const auto* result=search(search,root);
    check(result!=nullptr,"Missing "+name);
    return *result;
}

// Profile changes must preserve the cap winding and keep the smooth
// outward normals aligned with the triangles at every corner.
void helmetShape() {
    auto root=buildRobertModel();
    for(const char* name:{"Left Ear","Right Ear","Left Cheek","Right Cheek","Nape"}) {
        int curved=0;
        for(const auto& t:part(*root,name).mesh) {
            const Vector3f a=(t.v[1]-t.v[0]).head<3>();
            const Vector3f b=(t.v[2]-t.v[0]).head<3>();
            const Vector3f n=a.cross(b);
            check(n.norm()>1e-9f,std::string(name)+" collapsed face");
            for(const auto& v:t.normal) {
                check(std::abs(v.norm()-1)<1e-4f && v.dot(n)>0,
                      std::string(name)+" inverted or non-unit normal");
            }
            if((t.normal[1]-t.normal[0]).norm()>.05f) ++curved;
        }
        check(curved>0,std::string(name)+" lost curved shading");
    }
    float bridge=0, jaw=0, lowerWidth=0, upperWidth=0;
    for(const auto& t:part(*root,"Mask").mesh) for(const auto& v:t.v) {
        if(v.y()>-.09f) {
            bridge=std::max(bridge,v.z());
            upperWidth=std::max(upperWidth,std::abs(v.x()));
        } else if(v.y()<-.23f) {
            jaw=std::max(jaw,v.z());
            lowerWidth=std::max(lowerWidth,std::abs(v.x()));
        }
    }
    check(bridge>jaw+.05f && lowerWidth<upperWidth*.75f,"mask profile lost taper");
}

// Issue #3: render unique flat IDs through the real depth and culling path.
// A corner outside its parent alone would not prove exterior visibility.
void paintIds(ModelNode* node, std::vector<std::string>& names) {
    if (node->hasGeometry) {
        names.push_back(node->name);
        node->color=Vector3f(float(names.size()-1),0,0);
    }
    for (auto& child:node->children) paintIds(child.get(),names);
}
void visibility() {
    auto robot=buildRobertModel();
    std::vector<std::string> names{"background"};
    paintIds(robot.get(),names);
    std::vector<int> best(names.size());
    rst::rasterizer renderer(700,700);
    renderer.set_fragment_shader([](const fragment_shader_payload& p)->Vector3f {return p.color*255.f;});
    std::vector<Triangle> triangles;
    for (int angle=0;angle<360;angle+=30) {
        robot->rotation.y()=float(angle);
        triangles.clear();
        collectRobertMeshes(robot.get(),Matrix4f::Identity(),triangles);
        renderer.clear(rst::Buffers::Color|rst::Buffers::Depth);
        renderer.set_model(Matrix4f::Identity());
        Matrix4f view=Matrix4f::Identity();
        view(2,3)=-16;
        renderer.set_view(view);
        Matrix4f proj=Matrix4f::Zero();
        proj(0,0)=proj(1,1)=3.7f;
        proj(2,2)=-1.004f; proj(2,3)=-.2004f; proj(3,2)=-1;
        renderer.set_projection(proj);
        renderer.draw(triangles,true,rst::Shading::Phong);
        std::vector<int> visible(names.size());
        for(const auto& pixel:renderer.frame_buffer()) ++visible.at(std::lround(pixel.x()));
        // The brow and the cheeks must leave both lenses and the two
        // tiny mask openings visible together in a straight-on view.
        if(angle==0) {
            for(const char* id:{"Left Optic","Right Optic","Mask vent 1","Mask vent 2"}) {
                const auto index=std::lround(part(*robot,id).color.x());
                check(visible.at(index)>0,std::string(id)+" occluded in front view");
            }
        }
        for(size_t i=1;i<names.size();++i) best[i]=std::max(best[i],visible[i]);
    }
    std::cout<<names.size()-1<<" parts, "<<triangles.size()<<" triangles\n";
    for(size_t i=1;i<names.size();++i)
        check(best[i]>0, names[i]+" hidden at all twelve inspection angles");
    for (const char* id:{"Face Frame","Left Optic","Right Optic","Dorsal crest",
                         "Left Antenna","Right Antenna","Forehead clasp","Chin","Mask",
                         "Left Cheek vent 2","Right Cheek vent 2","Hatch",
                         "Left Exhaust 0","Right Exhaust 1","Codpiece Frame","Codpiece Core",
                         "Left Waist Armor","Right Waist Armor","Left Waist Cap","Right Waist Cap",
                         "Left Waist Vernier Housing","Right Waist Vernier Housing"}) {
        const auto it=std::find(names.begin(),names.end(),std::string("Robert ")+id);
        check(it!=names.end(),id);
        const int pixels=best.at(it-names.begin());
        std::cout<<id<<" "<<pixels<<std::endl;
        check(pixels>=8,std::string(id)+" not visible");
    }
}

// Project the thigh into the skirt's frame. Clip its edges to the height
// of the plate, then bound the closest Z over the entire clipped convex hull.
float clearance(const ModelNode& thigh,const ModelNode& skirt) {
    const Matrix4f local=jointPose(&skirt).inverse()*jointPose(&thigh);
    const float h=skirt.scale.y()*.5f;
    float front=-100;
    for(const auto& face:thigh.mesh) for(int j=0;j<3;++j){
        const Vector4f a=local*face.v[j], b=local*face.v[(j+1)%3];
        if(std::abs(a.y())<=h) front=std::max(front,a.z());
        for(float y:{-h,h}) {
            if ((a.y()<y)==(b.y()<y)) continue;
            const float t=(y-a.y())/(b.y()-a.y());
            front=std::max(front,a.z()+(b.z()-a.z())*t);
        }
    }
    return -skirt.scale.z()*.5f-front;
}

// Check all presentation modes with actual shaded pixels. A gradient
// background alone must never count as a successful render.
void views() {
    check(initialize_walk(),"init");
    std::vector<Vector3f> previous;
    for (int camera=0; camera<=6; ++camera) {
        set_camera(camera);
        set_antialias(true);
        const auto lit=rasterize_model();
        size_t bright=0, changed=0;
        for (size_t i=0;i<lit.size();++i) {
            check(lit[i].allFinite() && lit[i].minCoeff()>=0 && lit[i].maxCoeff()<=255,"range");
            bright+=lit[i].maxCoeff()>150;
            changed+=previous.empty() || (previous[i]-lit[i]).norm()>20;
        }
        check(bright>5000 && changed>10000,"missing model or unchanged camera");
        previous=lit;
        set_antialias(false);
        const auto& hard=rasterize_model();
        size_t edges=0;
        for(size_t i=0;i<hard.size();++i) edges+=(hard[i]-lit[i]).norm()>4;
        check(edges>500,"AA had no effect");
    }
    // Check emission separately from reflected light.
    const std::vector<light> dark;
    fragment_shader_payload p({.2f,.92f,.75f},Vector3f::UnitZ(),Vector2f::Zero(),dark,nullptr);
    p.view_pos={0,0,-4};
    const auto paint=shadeSurface(p);
    p.finish=Finish::Sensor;
    check(shadeSurface(p).y()>paint.y()+120,"unlit sensor");
}

// Search in the shin frame, using the complete foot transform so a
// pivot's change of yaw and roll is included in the separation test.
void checkInstep(const ModelNode& robot,const std::string& side,const ModelNode& pivot) {
    const Matrix4f local=jointPose(pivot.parent).inverse();
    const auto& shoe=part(robot,side+"Instep");
    for(const char* id:{"Ankle Guard","Ankle seal","Ankle crest"}) {
        const auto& shroud=part(robot,side+id);
        const Matrix4f a=local*jointPose(&shoe), b=local*jointPose(&shroud);
        bool clear=false;
        for(int tilt=-60;tilt<=60 && !clear;tilt+=2) {
            const Vector4f axis=rotationX(float(tilt)).col(1);
            const Vector4f lower=a.transpose()*axis, upper=b.transpose()*axis;
            float high=-100, low=100;
            for(const auto& t:shoe.mesh) for(const auto& v:t.v) high=std::max(high,lower.dot(v));
            for(const auto& t:shroud.mesh) for(const auto& v:t.v) low=std::min(low,upper.dot(v));
            clear=low>high+.0001f;
        }
        check(clear,side+id+" too close to instep at "+std::to_string(pivot.rotation.x()));
    }
}

// A plane separating two projected outlines proves the meshes stay apart.
// Sweep a slightly wider ankle pitch range than the current controller uses.
void ankleClearance() {
    auto robot=buildRobertModel();
    for (std::string side:{"Left ","Right "}) {
        auto* pivot=findNodeByName(robot.get(),"Robert "+side+"Ankle Joint");
        check(pivot!=nullptr,"ankle pivot");
        for(int degree=-30; degree<=3; ++degree) {
            pivot->rotation.x()=float(degree);
            checkInstep(*robot,side,*pivot);
        }
    }
}

// Check contacts in world space. A foot can be flat at floor height
// throughout a step and still slide when the support leg changes.
void gaitContacts() {
    for(int fps:{20,60,120}) for(bool sprint:{false,true}) {
        check(initialize_walk(),"init");
        const auto& root=current_robot();
        const ModelNode* ankles[]={&part(root,"Left Ankle Joint"),&part(root,"Right Ankle Joint")};
        Vector3f last[2]={Vector3f::Zero(),Vector3f::Zero()};
        bool grounded[2]={false,false};
        int steps=0, flights=0, offGround=0;
        float slip=0,stopSlip=0;
        const float dt=1.f/fps;
        auto sample=[&](int frame,float input,bool boost) {
            update_model(0,input,dt,boost);
            bool support=false;
            for(int j=0;j<2;++j) {
                const Vector3f pos=jointPose(ankles[j]).block<3,1>(0,3);
                const float height=pos.y()-groundPlane-ankleHeight;
                const bool down=height<.0001f;
                check(pos.allFinite() && height>=-.0001f,"invalid ankle height");
                check(std::abs(pos.z()-root.position.z())<1.0f,"overextended stance");
                if(down) {
                    support=true;
                    if(grounded[j]) {
                        auto& maxSlip=input ? slip : stopSlip;
                        maxSlip=std::max(maxSlip,std::abs(pos.z()-last[j].z()));
                        check(std::abs(pos.x()-last[j].x())<.001f,"sideways skate");
                    } else if(frame>=3*fps && frame<7*fps) ++steps;
                }
                grounded[j]=down;
                last[j]=pos;
            }
            if(!support) {
                if(frame>=0) check(sprint,"flight during walking");
                if(!offGround && frame>=3*fps && frame<7*fps) ++flights;
                check(++offGround<=std::ceil(.28f*fps),"suspended above ground");
            } else offGround=0;
        };
        for(int i=0;i<10*fps;++i) sample(i,i<7*fps ? 1.f : 0.f,sprint);
        std::cout<<fps<<" Hz "<<(sprint?"sprint":"walk")<<" contacts/4s "<<steps
                 <<" slip "<<slip<<" stop "<<stopSlip<<std::endl;
        check(slip<.001f && stopSlip<.001f,"planted ankle moved");
        if(sprint) check(flights>=7 && flights<=8,"missing sprint flights");
        check(sprint ? steps>=7 && steps<=8 : steps>=4 && steps<=5,"cadence");
        check(grounded[0] && grounded[1],"failed to settle");
        for(auto p:last) check(std::abs(p.z()-root.position.z())<.001f,"feet did not return");

        // Interrupt each swing and recovery repeatedly, including a brief
        // waypoint pause. Same seed for each integration frequency.
        std::mt19937 sequence(40);
        bool held=true, fast=sprint;
        for(int i=0;i<120*fps;++i) {
            if(sequence()%7==0) held=!held;
            if(sequence()%8==0) fast=!fast;
            sample(-1,held ? 1.f : 0.f,fast);
        }
        check(slip<.001f && stopSlip<.001f,"skate on interrupted stride");
    }
}

// Sample heel and toe positions in world space, so spinning a flat
// shoe about its ankle cannot pass as a locked stance.
void pivotContacts() {
    for(int fps:{20,60,120}) {
        check(initialize_walk(),"init");
        const auto& root=current_robot();
        const auto* left=&part(root,"Left Sole");
        const auto* right=&part(root,"Right Sole");
        Matrix4f previous[2];
        bool grounded[2]={false,false};
        int held=0;
        float drift=0, peakLift=0;
        const Vector2f route[]={{0,1},{1,0},{-1,0},{0,1},{.02f,-1},{-.02f,-1}};
        for(const auto& dir:route) {
            const float heading=std::atan2(dir.x(),dir.y());
            for(int i=0;i<7*fps;++i) {
                const float yaw=root.rotation.y();
                update_model(dir.x(),dir.y(),1.f/fps);
                const bool turning=std::abs(yaw-root.rotation.y())>.001f;
                int j=0;
                if(turning) for(std::string side:{"Left ","Right "})
                    checkInstep(root,side,part(root,side+"Ankle Joint"));
                for(auto* sole:{left,right}) {
                    const auto pose=jointPose(sole);
                    const float lift=pose(1,3)-.196f-groundPlane;
                    check(lift>-.001f,"turn floor penetration");
                    if(turning) peakLift=std::max(peakLift,lift);
                    const bool down=lift<.0001f;
                    if(grounded[j] && down && turning) {
                        ++held;
                        for(float z:{-.44f,.83f}) {
                            const Vector4f p(0,-.196f,z,1);
                            drift=std::max(drift,((pose-previous[j])*p).norm());
                        }
                    }
                    previous[j]=pose;
                    grounded[j++]=down;
                }
                check(grounded[0] || grounded[1],"turn lost support");
            }
            const float error=root.rotation.y()*float(MY_PI)/180.f-heading;
            check(std::cos(error)>.99999f,"heading not reached");
        }
        std::cout<<fps<<" Hz, "<<held<<" planted samples, max turn drift "<<drift<<std::endl;
        check(held>fps && peakLift>.1f,"turn sequence not exercised");
        check(drift<.001f,"planted shoe slipped during turn");
    }
}

// Distinguish a real flight interval from feet flickering on and off the
// floor. Check the landing stroke and secondary motion independently.
void suspension() {
    check(initialize_walk(),"init");
    const auto& root=current_robot();
    const auto& left=part(root,"Left Ankle Joint");
    const auto& right=part(root,"Right Ankle Joint");
    const auto& hip=part(root,"Pelvis");
    const auto& torso=part(root,"Waist Joint");
    const auto& mount=part(root,"Pack mount");
    const auto& pad=part(root,"Left Pauldron pivot");
    const auto& flap=part(root,"Left Skirt Hinge");
    const auto& thigh=part(root,"Left Hip Joint");
    const auto& pod=part(root,"Left Pack pod");
    const auto& nozzle=part(root,"Left Exhaust 0");
    check(pod.parent==&mount && nozzle.parent==&mount,"pack not rigid");
    float apex=0, spring=0, shoulder=0, lag=0, waist=0, seat=0, compression=0;
    int air=0, flights=0, landed=0;
    for(int i=0;i<1200;++i) {
        update_model(0,i<840?1.f:0.f,1.f/120,true);
        const float lift=std::min(jointPose(&left)(1,3),jointPose(&right)(1,3))-groundPlane-ankleHeight;
        if(lift>.0001f) {
            ++air;
            apex=std::max(apex,lift);
        } else if(air) {
            check(air>=33 && air<=34,"incorrect flight time");
            ++flights;
            air=0;
            seat=hip.position.y();
            landed=13;
        }
        if(landed>0) {
            --landed;
            compression=std::max(compression,seat-hip.position.y());
        }
        spring=std::max(spring,std::abs(mount.rotation.x()));
        shoulder=std::max(shoulder,std::abs(pad.rotation.z()));
        const float extra=-flap.rotation.x()-10.f-.77f*std::max(0.f,-thigh.rotation.x());
        check(extra>-.001f,"skirt lagged opening");
        lag=std::max(lag,extra);
        if(i>=840 && i<900) waist=std::max(waist,torso.rotation.x());
    }
    std::cout<<flights<<" flights, apex "<<apex<<", compression "<<compression
             <<", pack "<<spring<<", shoulder "<<shoulder<<", skirt "<<lag
             <<", brake lean "<<waist<<std::endl;
    check(flights>=8 && apex>.036f && apex<.039f && compression>.045f,"flight or landing missing");
    check(spring>1 && spring<=2.5f && shoulder>1 && shoulder<=2.5f && lag>1,"missing suspension");
    check(waist>8.f && waist<11.f,"braking recoil missing");
    check(mount.rotation.norm()<.01f && std::abs(pad.rotation.z())<.01f,"mounts did not settle");
}

// Check actual displacement, not the commanded speed or the lean animation.
void inertia() {
    for(int fps:{20,60,120}) {
        const float dt=1.f/fps;
        for(bool sprint:{false,true}) {
            check(initialize_walk(),"init");
            const auto& root=current_robot();
            const float speed=sprint ? 3.32f : 1.25f;
            float t90=0, velocity=0;
            for(int i=0;i<4*fps;++i) {
                const float z=root.position.z();
                update_model(0,1,dt,sprint);
                velocity=(root.position.z()-z)/dt;
                if(velocity>=.9f*speed && !t90) t90=(i+1)*dt;
                if((i+1)*dt<=.2f) check(velocity==0,"no preload");
            }
            check(t90>=1.5f && t90<=2.5f && std::abs(velocity-speed)<.002f,"acceleration");
            const float z=root.position.z(), forecast=stopping_distance();
            float stop=0;
            for(int i=0;i<3*fps;++i) {
                const float last=root.position.z();
                update_model(0,0,dt);
                const float now=(root.position.z()-last)/dt;
                check(now>=0 && now<=velocity+.001f && velocity-now<=1.86f*dt+.001f,"braking discontinuity");
                if(now>0) stop=(i+1)*dt;
                velocity=now;
            }
            const float travel=root.position.z()-z;
            std::cout<<fps<<" Hz "<<(sprint?"run":"walk")<<" t90 "<<t90
                     <<" stop "<<stop<<" distance "<<travel<<std::endl;
            check(stop>=(sprint?1.5f:.6f) && stop<=(sprint?2.5f:.8f),"stop duration");
            check(std::abs(forecast-travel)<.001f && travel>(sprint?2.9f:.4f),"stopping distance");
        }
        for(int angle:{90,180}) {
            check(initialize_walk(),"init");
            const auto& root=current_robot();
            float elapsed=0;
            while(std::abs(std::abs(root.rotation.y())-angle)>.05f && elapsed<5.f) {
                update_model(angle==90,angle==180 ? -1.f : 0.f,dt);
                elapsed+=dt;
            }
            std::cout<<angle<<" degrees in "<<elapsed<<" s"<<std::endl;
            check(elapsed>=(angle==90?1.8f:3.f) && elapsed<=(angle==90?2.5f:4.5f),"turn duration");
            check(root.position.norm()<.001f,"translation during pivot");
        }
        // Run the same waypoint code used by modeling, including both speeds.
        check(initialize_walk(),"init");
        Route route;
        int arrivals=0;
        for(int i=0;i<fps*150 && arrivals<10;++i) {
            const auto& p=current_robot().position;
            const Vector2f pos(p.x(),p.z());
            const auto before=route.next;
            const auto cmd=route(nullptr,pos);
            if(route.next!=before) {
                check((pos-route.points[before]).norm()<.2f && stopping_distance()==0,"missed waypoint");
                ++arrivals;
            }
            update_model(cmd.dx,cmd.dz,dt,cmd.sprint);
        }
        check(arrivals==10 && !route.sprint,"route stalled");
    }
}

// Vary release across the entire stride. A long forward brace may still
// be on the floor as the torso starts to rise, at the ankle pitch limit.
void brakeContacts() {
    float low=0;
    for(int phase=0;phase<240;++phase) {
        check(initialize_walk(),"init");
        const auto& root=current_robot();
        const ModelNode* soles[]={&part(root,"Left Sole"),&part(root,"Right Sole")};
        for(int i=0;i<290+phase;++i) update_model(0,1,1.f/120,true);
        for(int i=0;i<360;++i) {
            update_model(0,0,1.f/120);
            for(const auto* sole:soles) {
                const auto pose=jointPose(sole);
                for(const auto& face:sole->mesh) for(const auto& v:face.v)
                    low=std::min(low,(pose*v).y()-groundPlane);
                if(i==359) check(std::abs(pose(1,3)-.196f-groundPlane)<.0001f,"unfinished stop");
            }
        }
    }
    std::cout<<"240 sprint releases, lowest sole relative to floor "<<low<<std::endl;
    check(low>-.0001f,"bracing foot penetrated floor");
}

void motion() {
    float gap=100, maxRoll=0, maxLift=0, maxOpening=0;
    int samples=0, contacts=0;
    for(int fps:{20,60,120}) for(bool boost:{false,true}){
        check(initialize_walk(),"init");
        const auto& root=current_robot();
        for(int i=0;i<fps*19;++i) {
            const float dir=i<5*fps?1.f:i<16*fps?-1.f:0.f;
            update_model(.3f*dir,dir,1.f/fps,boost);
            float floor=10;
            for(std::string side:{"Left ","Right "}){
                auto get=[&](const char* n)->const ModelNode&{return part(root,side+n);};
                const auto& skirt=get("Front Skirt");
                for (auto name:{"Thigh","Thigh guard","Thigh inset","Thigh cuff"})
                    gap=std::min(gap,clearance(get(name),skirt));
                maxOpening=std::max(maxOpening,-get("Skirt Hinge").rotation.x());
                const auto& sole=get("Sole");
                const auto pose=jointPose(&sole);
                float low=10;
                for(const auto& f:sole.mesh) for(const auto& p:f.v)
                    low=std::min(low,(pose*p).y());
                maxRoll=std::max(maxRoll,std::abs(pose(1,2)));
                maxLift=std::max(maxLift,low+3.77f);
                if (std::abs(low+3.77f)<1e-4f) {
                    ++contacts;
                    check(pose(1,1)>.99999f,"foot not level at contact");
                    const Matrix4f hipToSole=jointPose(&root).inverse()*pose;
                    const float sign=side=="Left " ? 1.f : -1.f;
                    check(sign*hipToSole(0,3)>.80f,"stance too narrow");
                    check(sign*hipToSole(0,2)>.1f,"missing toe-out");
                }
                // The toe projects beyond the short level sole. Include it
                // in the ground test during both lift-off and landing.
                for (auto name:{"Foot","Toe","Toe tread","Instep","Heel"}) {
                    const auto& piece=get(name);
                    const auto transform=jointPose(&piece);
                    for (const auto& face:piece.mesh) for (const auto& v:face.v)
                        low=std::min(low,(transform*v).y());
                }
                floor=std::min(floor,low);
                check(std::abs(get("Knee linkage").rotation.x()+.5f*get("Knee Joint").rotation.x())<1e-4f,"knee");
                check(std::abs(get("Pauldron pivot").rotation.x()-.24f*get("Shoulder Joint").rotation.x())<1e-4f,"shoulder");
                ++samples;
            }
            check(floor>=groundPlane-.003f,"floor penetration");
            check(floor<=groundPlane+(boost ? .039f : .003f),"unexpected flight height");
        }
    }
    std::cout<<samples<<" leg poses, clearance "<<gap<<", lift "<<maxLift<<", roll sine "<<maxRoll<<std::endl;
    check(contacts>samples/3,"insufficient level contacts tested");
    check(gap>.01f && gap<1.f,"thigh in skirt or no overlap tested");
    check(maxOpening>25.f,"skirt never lifts");
    check(maxRoll>.05f && maxLift>.26f,"no roll or lift");
}
}

int main(int argc,char** argv) {
    if(argc!=2) return 2;
    if(std::string(argv[1])=="helmet") helmetShape();
    else if(std::string(argv[1])=="visibility") visibility();
    else if(std::string(argv[1])=="ankle") ankleClearance();
    else if(std::string(argv[1])=="contacts") gaitContacts();
    else if(std::string(argv[1])=="pivot") pivotContacts();
    else if(std::string(argv[1])=="suspension") suspension();
    else if(std::string(argv[1])=="inertia") inertia();
    else if(std::string(argv[1])=="braking") brakeContacts();
    else if(std::string(argv[1])=="motion") motion();
    else if(std::string(argv[1])=="views") views();
    else return 2;
}
