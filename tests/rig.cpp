#include "Walk.hpp"
#include "Studio.hpp"
#include "robert.hpp"
#include <iostream>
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
        for(size_t i=1;i<names.size();++i) best[i]=std::max(best[i],visible[i]);
    }
    std::cout<<names.size()-1<<" parts, "<<triangles.size()<<" triangles\n";
    for(size_t i=1;i<names.size();++i) if(!best[i]) std::cout<<"Not seen: "<<names[i]<<std::endl;
    for (const char* id:{"Face Frame","Codpiece Frame","Codpiece Core",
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
    for (int camera=0; camera<=4; ++camera) {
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

void motion() {
    float gap=100, maxRoll=0, maxLift=0, maxOpening=0;
    int samples=0;
    for(int fps:{20,60,120}) for(bool boost:{false,true}){
        check(initialize_walk(),"init");
        const auto& root=current_robot();
        for(int i=0;i<fps*5;++i) {
            const float dir=i<2*fps?1.f:i<4*fps?-1.f:0.f;
            update_model(.3f*dir,dir,1.f/fps,boost);
            float floor=10;
            for(std::string side:{"Left ","Right "}){
                auto get=[&](const char* n)->const ModelNode&{return part(root,side+n);};
                gap=std::min(gap,clearance(get("Thigh"),get("Front Skirt")));
                maxOpening=std::max(maxOpening,-get("Skirt Hinge").rotation.x());
                const auto& sole=get("Sole");
                const auto pose=jointPose(&sole);
                float low=10;
                for(const auto& f:sole.mesh) for(const auto& p:f.v)
                    low=std::min(low,(pose*p).y());
                maxRoll=std::max(maxRoll,std::abs(pose(1,2)));
                maxLift=std::max(maxLift,low+3.77f);
                floor=std::min(floor,low);
                check(std::abs(get("Knee linkage").rotation.x()+.5f*get("Knee Joint").rotation.x())<1e-4f,"knee");
                check(std::abs(get("Pauldron pivot").rotation.x()-.24f*get("Shoulder Joint").rotation.x())<1e-4f,"shoulder");
                ++samples;
            }
            check(std::abs(floor+3.77f)<.003f,"stance height "+std::to_string(floor));
        }
    }
    std::cout<<samples<<" leg poses, clearance "<<gap<<", lift "<<maxLift<<", roll sine "<<maxRoll<<std::endl;
    check(gap>.01f && gap<1.f,"thigh in skirt or no overlap tested");
    check(maxOpening>25.f,"skirt never lifts");
    check(maxRoll>.05f && maxLift>.26f,"no roll or lift");
}
}

int main(int argc,char** argv) {
    if(argc!=2) return 2;
    if(std::string(argv[1])=="visibility") visibility();
    else if(std::string(argv[1])=="motion") motion();
    else if(std::string(argv[1])=="views") views();
    else return 2;
}
