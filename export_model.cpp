#include "Scenarios.hpp"
#include "LastStand.hpp"
#include "Primitives.hpp"
#include "Plant.hpp"
#include "robert.hpp"
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {
// Send named finishes across the exporter boundary. Enum ordinals are
// internal and must never act as indices into a separate material table.
const char* finishName(Finish value) {
    switch (value) {
        case Finish::Paint: return "paint";
        case Finish::Metal: return "metal";
        case Finish::Frame: return "frame";
        case Finish::Sensor: return "sensor";
        case Finish::Rubber: return "rubber";
    }
    throw std::invalid_argument("Unknown finish");
}

// Depth-first stream: name, transform/material header, then one position
// and one normal per triangle corner. Local transforms preserve all pivots.
void emit(const ModelNode& node, int parent, int& next) {
    const int index=next++;
    const auto q=Quaternionf(rotationMatrix(node.rotation).topLeftCorner<3,3>()).normalized();
    Vector3f pos=node.position;
    if(parent<0) pos.y()-=groundPlane;
    std::cout << node.name << '\n' << parent << ' ' << pos.transpose() << ' '
              << q.coeffs().transpose() << ' ' << node.color.transpose() << ' '
              << finishName(node.finish) << ' ' << node.mesh.size() << '\n';
    for(const auto& t:node.mesh) for(int i=0;i<3;++i)
        std::cout << t.v[i].head<3>().transpose() << ' ' << t.normal[i].transpose() << '\n';
    for(const auto& child:node.children) emit(*child,index,next);
}

// Use the same preorder indices as the geometry stream, sampling only
// pivots. The static mesh vertices stay local to the animated hierarchy.
void pose(const ModelNode& node, int& next,float beam=0) {
    const int id=next++;
    if(!node.hasGeometry) {
        Vector3f p=node.position;
        if(id==0) p.y()-=groundPlane;
        const auto q=Quaternionf(rotationMatrix(node.rotation).topLeftCorner<3,3>()).normalized();
        std::cout<<id<<' '<<p.transpose()<<' '<<q.coeffs().transpose();
        if(node.name=="Robert Muzzle") std::cout<<' '<<beam;
        std::cout<<'\n';
    }
    for(const auto& child:node.children) pose(*child,next,beam);
}

bool clip(const char* name,bool turn,PlantConfig config={},int failure=-1) {
    if(!initialize_walk()) return false;
    configure_plant(config);
    std::cout<<"clip "<<name<<" "<<motion::hz<<"\n";
    const int last=failure<0 ? motion::ticks : scenarios::ticks;
    for(int tick=0;tick<=last;++tick) {
        int next=0;
        pose(current_robot(),next);
        if(tick==last) break;
        if(failure>=0) {
            scenarios::step(scenarios::Case(failure),tick);
            continue;
        }
        const auto m=motion::input(tick,turn);
        update_model(m.dx,m.dz,1.f/motion::hz,m.sprint);
    }
    return bool(std::cout);
}
}

int main(int argc,char** argv) {
    // Re-simulate contacts with the fitted armour. Geometry still comes
    // from the reference rig stream so preorder animation IDs are stable.
    if(argc==3 && std::string(argv[2])=="--kit") {
        use_model07(true);
        --argc;
    }
    std::cout << std::setprecision(9);
    if(argc==2 && std::string(argv[1])=="--last-stand") {
        LastStand scene;
        int next=0;
        // A GLB viewer has no film-space bloom. Add a short emissive
        // cylinder rooted at the muzzle and animate its scale instead.
        auto tip=scene.part("Muzzle");
        tip->mesh=radialPart(.052f,.055f,3.6f,16);
        for(auto& face:tip->mesh) for(auto& v:face.v) v.y()-=1.8f;
        tip->finish=Finish::Sensor;
        tip->color={255,157,118};
        emit(*scene.rig,-1,next);
        return std::cout ? 0:1;
    }
    if(argc==2 && std::string(argv[1])=="--last-stand-clip") {
        LastStand scene;
        std::cout<<"clip LastStand "<<LastStand::hz<<"\n";
        for(int i=0;i<=LastStand::ticks;i++) {
            int next=0;
            pose(*scene.rig,next,scene.beam());
            scene.advance();
        }
        return std::cout ? 0:1;
    }
    if(argc==2 && std::string(argv[1])=="--clips") {
        if(!clip("Sprint",false) || !clip("Pivot",true) ||
           !clip("SoftGround",false,{Terrain::Clay}) ||
           !clip("ReducedPower",false,{Terrain::Deck,.25f,0.f})) return 1;
        for(int i=0;i<4;++i)
            if(!clip(scenarios::names[i],false,{},i)) return 1;
        return 0;
    }
    if(argc!=1) return 2;
    if(!initialize_walk()) return 1;
    int next=0;
    emit(current_robot(),-1,next);
    return std::cout ? 0 : 1;
}
