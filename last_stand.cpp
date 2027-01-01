// Offline 4:3 sequence. Writes packed top-first RGB24 to stdout.
// The dynamics stay at 120 Hz regardless of frame selection or resolution.
#include "LastStand.hpp"
#include "Studio.hpp"
#include "Primitives.hpp"
#include "robert.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <random>
#include <stdexcept>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

Matrix4f look_at(Vector3f,Vector3f,Vector3f);
Matrix4f get_projection_matrix(float,float,float,float);
namespace {
using V=Vector3f;
using P=Vector2f;
float sat(float f) { return std::clamp(f,0.f,1.f); }
float ramp(float a,float b,float x) {
    float u=sat((x-a)/(b-a)); return u*u*(3-2*u);
}
float sq(float x) {return x*x;}
float hash(int x,int y) {
    unsigned n=unsigned(x)*196613u+unsigned(y)*130363u;
    n=(n^(n>>16))*0x7feb352du;
    n=(n^(n>>15))*0x846ca68bu;
    return float(n^(n>>16))/4294967296.f;
}
float noise(float x,float y) {
    int i=int(std::floor(x)),j=int(std::floor(y));
    float a=ramp(0,1,x-i),b=ramp(0,1,y-j);
    return (1-b)*((1-a)*hash(i,j)+a*hash(i+1,j))+b*((1-a)*hash(i,j+1)+a*hash(i+1,j+1));
}
float smoke(float x,float y) {
    float s=0,w=.5f;
    for(int k=0;k<6;++k) {
        s+=w*noise(x,y);
        float u=1.73f*x-1.1f*y+13;
        y=1.1f*x+1.73f*y+5;
        x=u;w*=.53f;
    }
    return s;
}

// Build chipped slabs from three irregular perimeters. A shared shear and
// broken crown give the exposed cliff a grain without repeating a box mesh.
void outcrop(std::vector<Triangle>& tris,V base,float radius,float height,float lean,int seed) {
    constexpr int sides=7;
    V rings[3][sides];
    const V pigment=V(59,84,93)*(.73f+.46f*hash(seed,10));
    auto facet=[&](V a,V b,V c) {
        V normal=(b-a).cross(c-a).normalized();
        auto& tri=tris.emplace_back();
        tri.finish=Finish::Frame;
        int i=0;
        for(const V& p:{a,b,c}) {
            tri.v[i]=p.homogeneous();
            tri.normal[i]=normal;
            tri.color[i++]=pigment/255.f;
        }
    };
    for(int i=0;i<sides;i++) {
        float a=(i+.38f*hash(seed,i)+hash(seed,23))*6.2831853f/sides;
        float r=radius*(.64f+.54f*hash(seed,i+31));
        V axis(std::sin(a),0,.79f*std::cos(a));
        for(int j=0;j<3;j++) {
            float h=j==0?0:j==1?.32f+.23f*hash(seed,i+57):.71f+.27f*hash(seed,i+72);
            float width=j==0?1.12f:j==1?.88f+.2f*hash(seed,i+94):.42f+.31f*hash(seed,i+120);
            rings[j][i]=base+V(lean,height,0)*h+axis*(r*width);
        }
    }
    for(int i=0;i<sides;i++) {
        int next=(i+1)%sides;
        for(int j=0;j<2;j++) {
            facet(rings[j][i],rings[j][next],rings[j+1][next]);
            facet(rings[j][i],rings[j+1][next],rings[j+1][i]);
        }
        facet(rings[2][i],rings[2][next],base+V(lean,height,0));
    }
}

// Paint in world space. Long dry strokes follow stone cleavage, while
// recessed metal panels carry runoff, soot, chipped paint and scuffs.
V weather(const fragment_shader_payload& p,V q,V normal,float heat) {
    bool stone=p.finish==Finish::Frame;
    float u=q.x()+.58f*q.z(),v=q.y()-.35f*q.z();
    float cut=u-.37f*v+.33f*noise(2*u,1.37f*v);
    float wash=noise(1.2f*u,.95f*v)-.5f;
    float brush=noise(14*cut,2.7f*v)-.5f;
    float dry=noise(76*cut,10*v)-.5f;
    float key=normal.dot(V(-.43f,.66f,.61f));
    float shade=.38f+.28f*ramp(-.37f,.18f,key)+.31f*ramp(.33f,.77f,key);
    float pigment=.26f*wash+.14f*brush+.087f*dry;
    if(stone) {
        float fault=std::abs(std::remainder(cut+.12f*noise(6*u,5*v),1.23f));
        float vein=(1-ramp(.008f,.046f,fault))*ramp(.33f,.59f,noise(u,2*v));
        shade+=.13f*normal.y()-.42f*vein+.12f*ramp(.38f,.44f,brush);
    } else {
        float runoff=noise(u*8,v*.43f);
        float chip=noise(6*u,15*v)+.35f*dry+.3f*wash;
        shade+=.11f-.28f*ramp(.54f,.9f,runoff)-.35f*ramp(.86f,.96f,chip);
        shade+=.14f*ramp(.79f,.96f,noise(2*u,68*v)+.25f*brush);
    }
    // Cool reflected light in crevices, an amber key facing the breach.
    float facing=sat(normal.dot((V(4,4,-8)-q).normalized()));
    V body=p.color*255*std::max(.11f,shade+pigment);
    return body*(1-.54f*heat)+V(6,11,17)+V(147,47,9)*heat*facing*facing;
}

// Fractured steel beams, twisted deck ribs, rubble and lit seams.
void ruins(std::vector<Triangle>& tris) {
    ModelNode scene("Scenery",V::Zero(),V::Zero(),V::Ones(),false);
    auto block=[&](V p,V size,V angle,V rgb,bool lit=false) {
        auto n=scene.addChild("Hull",p,size,angle,true,rgb);
        n->mesh=armorBox(size,.12f*size.minCoeff());
        n->finish=lit?Finish::Sensor:Finish::Metal;
    };
    std::mt19937 engine(67);
    auto random=[&](){return float(engine())/float(engine.max());};
    // Broken pressure door. The left lintel stops short of the breach.
    // Keep panel seams and suspension cables in world space across cuts.
    const V green(104,137,119),edge(157,177,127),steel(55,83,87),dark(27,38,48);
    auto plate=[&](float x,float y,float z,float w,float h,float d,V color,float roll=0) {
        block({x,y,z},{w,h,d},{0,0,roll},color);
    };
    for(int i=-6;i<7;i++) {
        float x=3.4f*i;
        if(i>=1 && i<=3) continue;
        float base=4.6f+(i==0?.8f:0);
        // Uneven torn skin and exposed ribs along both lips of the opening.
        if(i==0 || i==4) {
            float edgeX=x+(i==0?1.63f:-1.63f);
            for(int j=0;j<19;j++) {
                float span=.21f+hash(i,j)*1.21f;
                plate(edgeX,base+.57f*j,-7.36f,span,.68f,.84f,
                      j%3?steel:green,37*hash(j,i)-19);
                if(j%4==1) plate(edgeX,base+.57f*j,-7.2f,span*1.7f,.07f,.16f,dark,-33);
            }
        }
        for(int k=0;k<3;k++) {
            float y=base+4.3f+k*2.6f;
            plate(x,y,-7.24f,3.24f,.11f,.21f,steel);
            plate(x+.77f,y+1.19f,-7.27f,.071f,2.36f,.17f,steel);
            plate(x-.84f,y+.21f,-7.2f,.72f,.055f,.22f,edge);
        }
        plate(x,base+9,-8,3.39f,18,1.4f,green*(.82f+.28f*random()));
        plate(x,base+.24f,-7.1f,3.39f,.46f,.54f,steel);
        plate(x,base+.58f,-6.97f,3.39f,.17f,.55f,edge);
        plate(x,base+2.2f,-7.24f,2.93f,2.76f,.24f,steel);
        plate(x,base+2.2f,-7.07f,2.77f,2.61f,.18f,green);
        plate(x-1.45f,base+9,-6.98f,.15f,16.35f,.26f,edge);
        for(int k=-3;k<=3;k++)
            plate(x+k*.44f,base+.23f,-6.79f,.2f,.31f,.1f,dark,-28);
        for(int k=0;k<5;k++)
            plate(x+.63f,base+1.22f+k*.145f,-6.95f,1.06f,.085f,.12f,dark);
        plate(x-.68f,base+2.99f,-6.9f,.7f,.083f,.18f,edge);
        if(i%2==0) {
            plate(x,base-1.15f,-7.3f,.48f,2.76f,.65f,steel);
            plate(x+.4f,base-1.8f,-7.26f,.23f,1.81f,.62f,dark,53);
        }
    }
    for(int side:{-1,1}) {
        // Two rock shelves bracket the sightline to the burning sky.
        for(int j=0;j<24;j++) {
            int id=j+(side>0?51:1);
            float x=side*(2.65f+j*.82f)+(side>0?6.6f:1.2f);
            float h=(j<4?6.8f:8.85f)+3.15f*hash(id,41);
            outcrop(tris,{x,groundPlane-.6f,-8.7f+2.6f*hash(id,65)},
                    1.6f+1.32f*hash(id,34),h,side*(1.2f-3.6f*hash(id,29)),id);
            outcrop(tris,{x,groundPlane-.35f,-4.8f+1.95f*hash(id,86)},
                    1.35f+hash(id,7),2.85f+4.3f*hash(id,87),side*1.32f,id+125);
        }
        // Sagging service lines anchored to the fractured lintel.
        for(int j=0;j<3;j++) {
            float x=side<0?-7.2f+j*.12f:11.3f+j*.15f;
            auto point=[&](float u)->V {
                return {x+5*u,5.3f-4*u*(1-u)*(2.1f+.54f*j)+.8f*u,-6.3f};
            };
            for(int k=0;k<20;k++) {
                V a=point(k*.05f),b=point((k+1)*.05f),d=b-a;
                block(.5f*(a+b),{d.norm()+.02f,.053f,.054f},
                      {0,0,57.29578f*std::atan2(d.y(),d.x())},dark);
            }
        }
    }
    for(int k=0;k<70;k++) {
        float x=34*random()-17,z=-5-random()*8;
        float h=.5f+random()*random()*2.7f;
        V angle={-18+36*random(),random()*180,-53+106*random()};
        block({x,groundPlane+.22f*h,z},{.3f+random(),h,.8f},angle,{47,63,68});
        if(k%4==0) block({x,groundPlane+.28f*h,z+.23f},{.056f,h,.08f},angle,{255,89,23},true);
    }
    for(int side:{-1,1}) {
        const V pos(side*6.9f,-2.6f,-1.1f);
        const V tilt(-5,side*11,-side*26);
        const Matrix3f rot=rotationMatrix(tilt).topLeftCorner<3,3>();
        block(pos,{2.1f,6,1.7f},tilt,{48,67,78});
        for(int i=0;i<11;i++) {
            float y=-2.2f+.46f*i;
            block(pos+rot*V(0,y,.91f),{2.15f,.09f,.18f},tilt,{83,87,92});
        }
        block(pos+rot*V(-.86f,0,.94f),{.05f,5.7f,.07f},tilt,{255,95,19},true);
    }
    for(int k=0;k<280;k++) {
        float x=18*random()-9,z=7*random()-6;
        if(std::abs(x)<3.3f && z>-1) continue;
        float r=.08f+random()*random()*.95f;
        outcrop(tris,{x,groundPlane-.07f,z},r,r*(.56f+random()),r*(random()-.5f),240+k);
    }
    // Buckled outer hulls give the low camera a foreground scale cue.
    for(int side:{-1,1}) {
        V pos(side*6.3f,-3.46f,5.7f);
        V rot(-12,side*19,side*17);
        auto basis=rotationMatrix(rot).topLeftCorner<3,3>().eval();
        auto hull=[&](V offset,V size,V color) {
            block(pos+basis*offset,size,rot,color);
        };
        hull({0,0,0},{4.5f,1.35f,1.68f},steel);
        hull({0,.49f,.84f},{4.4f,.14f,.19f},green);
        for(int k=-4;k<=4;k++)
            hull({.43f*k,-.01f,.85f},{.27f,.49f,.16f},dark);
        hull({0,.68f,0},{3.55f,.22f,1.05f},dark);
        hull({-1.55f,.68f,.34f},{.09f,.83f,.085f},steel);
    }
    collectRobertMeshes(&scene,Matrix4f::Identity(),tris);
}

struct Film {
    const int width,height;
    rst::rasterizer canvas;
    std::vector<V>& pixels;
    std::vector<Triangle> model,debris,visible;
    std::vector<float> background;
    float heat=0;
    bool scenery=false;
    Matrix4f vp;
    Matrix3f toWorld;
    V eyePosition;
    std::vector<unsigned char> rgb;
    explicit Film(int w):width(w),height(w*3/4),canvas(w,height),pixels(canvas.frame_buffer()),rgb(w*height*3) {
        canvas.set_model(Matrix4f::Identity());
        canvas.set_fragment_shader([this](const fragment_shader_payload& p)->V {
            const float rim=sq(1-sat(-p.view_pos.normalized().dot(p.normal)));
            if(p.finish==Finish::Sensor) return shadeSurface(p);
            // Cel key, cool shadow and a narrow rim from the burning breach.
            const float k=p.normal.dot(V(-.43f,.63f,.65f));
            if(scenery) {
                return weather(p,eyePosition+toWorld*p.view_pos,toWorld*p.normal,heat);
            }
            float level=k>.74f?1.08f:k>.28f?.94f:k>-.1f?.66f:.38f;
            V c=p.color.cwiseProduct(V(253,254,248)*level+V(-11,0,17)*(1-level));
            return c+V(4,6,11)+rim*(V(24,31,39)+V(171,59,9)*heat)
                +heat*sat(-p.normal.x())*V(42,4,1);
        });
        ruins(debris);
    }
    P project(V p) const {
        Vector4f q=vp*Vector4f(p.x(),p.y(),p.z(),1);
        if(q.w()<.1f) return {-4.f*width,-4.f*height};
        return {.5f*width*(1+q.x()/q.w()),.5f*height*(1-q.y()/q.w())};
    }
    // Analytic additive streak with a soft edge in film space.
    void streak(P a,P b,float radius,V light) {
        P axis=b-a;
        float length=axis.norm();
        if(length<.001f || length>3*width) return;
        axis/=length;
        P normal(-axis.y(),axis.x());
        const int n=std::max(1,int(length));
        const int pad=int(2*radius+1);
        for(int i=-pad;i<=n+pad;i++) {
            P center=a+axis*i;
            for(int j=-pad;j<=pad;j++) {
                float d2=sq(float(j))+sq(float(i-std::clamp(i,0,n)));
                if(d2>4*radius*radius) continue;
                P p=center+normal*j;
                int x=int(p.x()),y=int(p.y());
                if(x>=0 && x<width && y>=0 && y<height) pixels[y*width+x]+=light*std::exp(-d2/(radius*radius));
            }
        }
    }
    void glow(P center,float size,V light) {
        const int pad=int(size*2.8f+1);
        for(int y=std::max(0,int(center.y())-pad);y<std::min(height,int(center.y())+pad);y++)
            for(int x=std::max(0,int(center.x())-pad);x<std::min(width,int(center.x())+pad);x++) {
                float u=(sq(x-center.x())+sq(y-center.y()))/(size*size);
                pixels[y*width+x]+=light*(std::exp(-u)*.43f+.57f/(1+u*6));
            }
    }

    // Flat, scalloped dust shapes spread from the soles on contact.
    // Keep the center low so the silhouette of the boot remains visible.
    void dust(V ankle,float age) {
        if(age<0 || age>.52f) return;
        float u=age/.52f;
        V contact(ankle.x(),groundPlane+.04f,ankle.z()+.4f);
        float scale=(project(contact+V::UnitY())-project(contact)).norm();
        for(int k=0;k<15;k++) {
            float side=k%2?1.f:-1.f;
            float drift=(.42f+u*(.4f+hash(k,19)))*side;
            P c=project(contact+V(drift,.25f*u*hash(k,20),hash(k,33)-.5f));
            float r=scale*(.11f+.31f*u)*(.65f+.66f*hash(k,27));
            if(r<.5f) continue;
            for(int y=std::max(0,int(c.y()-r));y<std::min(height,int(c.y()+r));y++)
                for(int x=std::max(0,int(c.x()-r));x<std::min(width,int(c.x()+r));x++) {
                    float d=sq((x-c.x())/r)+sq(1.8f*(y-c.y())/r);
                    if(d>=1) continue;
                    V& pixel=pixels[y*width+x];
                    float alpha=.42f*ramp(0,.07f,u)*sq(1-u)*(1-ramp(.63f,1,d));
                    pixel+=alpha*(V(161,176,173)-pixel);
                }
        }
    }

    void effects(const LastStand& s,float flash) {
        const float t=s.time(),age=t-1.8f,scale=height/950.f;
        dust(s.origin("Left Ankle Joint"),t-6.17f);
        dust(s.origin("Right Ankle Joint"),t-6.9f);
        const P nozzle=project(s.origin("Muzzle"));
        if(age>=0) {
            const P hit=project(s.flight.ejection);
            glow(hit,width*.28f,V(590,322,145)*flash);
            if(age<.12f) streak(hit-P(width*.9f,width*.21f),hit,5*scale,V(500,242,146)*flash);
            const P hub=project(s.origin("Neck Joint")+V(0,.16f,0));
            const float weld=.65f+.27f*std::sin(57*t)+.1f*std::cos(32*t);
            glow(hub,width*.029f,V(255,119,24)*weld);
            // Short-lived hot gases drift sideways and cool above the socket.
            for(int i=0;i<28;i++) {
                float q=std::fmod(age+i*.043f,1.12f);
                if(q>age) continue;
                P c=hub+P(34*q+7*std::sin(11*q+t*4),-63*q)*scale;
                glow(c,scale*(4+12*q),V(27,8,2)*sq(1-q/1.12f));
            }
            // Burst at the release point followed by short arcs at the collar.
            for(int i=0;i<245;++i) {
                bool burst=i<176;
                float life=burst ? .15f+hash(i,3)*.82f : .08f+.27f*hash(i,5);
                const float a=burst?age:std::fmod(age+hash(i,12),life);
                if(a>life) continue;
                V v=V(hash(i,6)-.5f,hash(i,8)-.16f,hash(i,9)-.5f)*(burst?10.f:2.1f);
                const V start=burst?s.flight.ejection:s.origin("Neck Joint")+V(0,.16f,0);
                const V p=start+a*v-V(0,1.92f*a*a,0);
                streak(project(p),project(p-(v-V(0,3.84f*a,0))*.024f),scale*1.28f,
                       V(470,217,54)*(1-a/life));
            }
        }
        // Fragments thrown up by the pressure front move independently
        // of the distant smoke and disappear behind the deck.
        for(int k=0;k<65 && t>=8.4f;k++) {
            float u=t-8.4f,side=k%2?1.f:-1.f;
            V a={side*(2.2f+4*hash(k,39)+u*2),groundPlane+(4+9*hash(k,42))*u-4.6f*u*u,-1};
            if(a.y()<groundPlane) continue;
            V d=V(side*2,4+9*hash(k,42)-9.2f*u,0)*.04f;
            streak(project(a),project(a-d),scale*1.7f,V(388,143,19)*sat(2-u));
        }
        float charge=.26f*ramp(7.82f,8.4f,t)*(1-ramp(8.4f,8.55f,t))+s.beam();
        if(charge>0) {
            const float beam=s.beam(),pulse=1+1.7f*std::exp(-sq((t-8.49f)*11));
            const P up=project(s.origin("Muzzle")+V::UnitY());
            const P end=nozzle+(up-nozzle).normalized()*(nozzle.y()+width*.15f);
            if(beam>0) {
                streak(nozzle,end,25*scale,V(188,25,103)*beam);
                streak(nozzle,end,9*scale,V(255,81,169)*beam);
                streak(nozzle,end,3*scale,V(550,507,560)*beam);
            }
            glow(nozzle,width*.16f,V(178,46,12)*(pulse*charge));
            glow(nozzle,width*.024f,V(620,476,315)*charge);
            for(int i=0;i<8;i++) {
                float angle=i*.78539816f;
                P dir(std::cos(angle),std::sin(angle));
                float span=(i%2?.057f:.166f)*width*charge;
                for(int j=1;j<=6;j++)
                    streak(nozzle,nozzle+dir*span*(j/6.f),scale*1.5f,V(68,50,31)*charge);
            }
        }
    }

    void render(const LastStand& s) {
        const float t=s.time(),age=std::max(0.f,t-1.8f),fire=std::max(0.f,t-8.4f);
        float flash=t<1.8f?0:std::exp(-age*11);
        // Cut on impact, the next heavy footfall, and the wrist lock.
        // All eight lenses observe the same uninterrupted simulation.
        int frame=s.tick/4;
        const V root=s.rig->position,neck=s.origin("Neck Joint");
        V target;
        float yaw,dist,dy,fov;
        auto shot=[&](V aim,float degrees,float radius,float rise,float lens) {
            target=aim; yaw=degrees*.0174533f; dist=radius; dy=rise; fov=lens;
        };
        if(frame<35) shot(root+V(0,-.5f,0),-19,14.4f-t*.65f,-1.35f,35);
        else if(frame<59) shot(neck+V(0,.26f,0),-16,4.86f,-.33f,28);
        else if(frame<89) shot(root+V(.86f,2.03f,0),10,8.48f,-.43f,33);
        else if(frame<116) shot(root+V(0,-2.64f,.18f),-48,6.5f,-.65f,26);
        else if(frame<158) shot(root+V(0,1.6f,0),24,7.62f,.86f,34);
        else if(frame<200) shot(root+V(0,-.25f+.25f*ramp(5.93f,6.54f,t),0),4,14.9f,-1.52f,36);
        else if(frame<246) shot(.46f*neck+.54f*s.origin("Muzzle"),-45,8.73f,-1.35f,34);
        else shot(root+V(-.36f,1.09f,0),-25-7*ramp(8.2f,10.1f,t),15.06f,-4.6f,40.f);
        float shake=.066f*flash+.044f*std::exp(-6*fire)*s.beam();
        target+=shake*V(std::sin(170*t),std::cos(120*t),0);
        V eye=target+V(dist*std::sin(yaw),dy,dist*std::cos(yaw));
        const Matrix4f view=look_at(eye,target,V::UnitY());
        const Matrix4f proj=get_projection_matrix(fov,4.f/3,.1f,70);
        heat=.18f*ramp(5.8f,8.2f,t)+.82f*ramp(8.37f,8.63f,t);
        toWorld=view.topLeftCorner<3,3>().transpose();
        eyePosition=eye;
        vp=proj*view;
        canvas.set_view(view); canvas.set_projection(proj);
        canvas.clear(rst::Buffers::Depth);
        const V right=view.block<1,3>(0,0).transpose(),up=view.block<1,3>(1,0).transpose();
        const V forward=(target-eye).normalized();
        const V lf=s.origin("Left Ankle Joint"),rf=s.origin("Right Ankle Joint");
        const V center=s.rig->position;
        // A low, moving cloud deck behind the wreckage. Evaluate at half
        // resolution, then resolve ground detail in world coordinates.
        for(int y=0;y<height;y+=2) for(int x=0;x<width;x+=2) {
            V ray=forward+right*((2.f*x/width-1)/proj(0,0))+up*((1-2.f*y/height)/proj(1,1));
            const float a=std::atan2(ray.x(),-ray.z()),b=ray.y();
            const float n=smoke(4*a+.04f*t+8,4*b-t*.085f);
            // Dense smoke, then a rising wall of fire beyond the opening.
            float f=sat(.94f-1.1f*b+1.93f*(n-.54f));
            float plume=sat(1-3.2f*std::abs(a-.41f+.17f*(n-.5f)));
            float flame=sat(f+.73f*plume-.18f);
            V sky=V(15,30,43)+V(66,90,81)*(.26f+.71f*n+.26f*f);
            V fireSky=V(27,18,30)+V(193,19,5)*flame+V(55,75,12)*sq(sq(flame))
                      +V(65,94,39)*plume*plume*flame;
            // Break the flame silhouette into scalloped cells and hot cores.
            float roll=smoke(a*13+2.6f*n,9*b-t*1.67f);
            float cloud=flame+.65f*(roll-.55f);
            fireSky+=V(24,46,19)*ramp(.85f,.89f,cloud)
                     +V(14,43,39)*ramp(1.03f,1.08f,cloud)
                     -V(68,22,5)*(1-ramp(.53f,.6f,cloud));
            sky+=heat*(fireSky-sky);
            if(b<0 && (groundPlane-eye.y())/b<25) {
                const V q=eye+ray*((groundPlane-eye.y())/b);
                const float mist=ramp(6,22,(q-eye).norm());
                auto shadow=[&](V p){return std::exp(-1.6f*(sq(q.x()-p.x())+sq(q.z()-p.z()-.28f)));};
                const float ao=sat(1-1.15f*(shadow(lf)+shadow(rf))-.26f*shadow(center));
                const float tex=.61f+.32f*noise(q.x()*1.3f,q.z()*3)+.19f*noise(q.x()*4,q.z()*35);
                const float reflection=std::exp(-sq(q.x()*.48f))*ramp(2,-2,q.z()-center.z());
                float seam=std::min(std::abs(std::remainder(q.x()+1.3f,4.3f)),
                                    std::abs(std::remainder(q.z(),3.8f)));
                sky=(V(70,89,103)+V(130,42,6)*reflection*heat)*tex*ao*(1-mist)
                     *(.49f+.51f*ramp(.014f,.032f,seam))+sky*mist;
            }
            for(int j=0;j<2;j++) for(int i=0;i<2;i++) pixels[(y+j)*width+x+i]=sky;
        }
        for(int k=0;k<42+160*heat;k++) {
            V p((hash(k,53)-.5f)*27,groundPlane+std::fmod(hash(k,74)*12+t*(.42f+hash(k,81)),12.f),-2-9*hash(k,37));
            p.x()+=t*.33f;
            streak(project(p),project(p+V(.025f,.059f,0)),width*.0016f,{283,143,35});
        }
        float power=flash+s.beam();
        // Clip the wreckage against the ground in the same projected depth
        // convention used by the triangle pass. This keeps the foot shadows visible.
        for(int y=0;y<height;y++) {
            const float dy=forward.y()+up.y()*((1-2.f*(y+.5f)/height)/proj(1,1));
            if(dy>=0) continue;
            const float distance=(groundPlane-eye.y())/dy;
            float depth=(-proj(2,2)+proj(2,3)/distance)*24.95f+25.05f;
            std::fill_n(canvas.depth_buffer().begin()+y*width,width,depth+.0001f);
        }
        // Discard off-camera rubble before homogeneous division. The close
        // inserts move the camera inside the set, behind some of the props.
        auto behind=[&](const Triangle& tri) {
            for(const auto& p:tri.v) if(vp.row(3).dot(p)<.12f) return true;
            return false;
        };
        visible.clear();
        for(const auto& tri:debris) if(!behind(tri)) visible.push_back(tri);
        scenery=true;
        canvas.draw(visible,true,rst::Shading::Phong);
        scenery=false;
        auto& depth=canvas.depth_buffer();
        background=depth;
        model.clear();
        collectRobertMeshes(s.rig.get(),Matrix4f::Identity(),model);
        model.erase(std::remove_if(model.begin(),model.end(),behind),model.end());
        canvas.draw(model,true,rst::Shading::Phong);
        // Ink only the near side of a silhouette or an overlapping plate.
        int step=std::max(1,width/850);
        for(int y=step;y<height-step;y++) for(int x=step;x<width-step;x++) {
            int i=y*width+x;
            if(depth[i]>=background[i]) continue;
            float jump=std::max({depth[i-step],depth[i+step],depth[i-step*width],depth[i+step*width]})-depth[i];
            float limit=.065f*sq(50.0714f-depth[i]);
            if(jump>limit) pixels[i]=.19f*pixels[i]+V(6,9,15);
        }
        effects(s,flash);
        for(int y=0;y<height;y++) for(int x=0;x<width;x++) {
            int i=y*width+x;
            float vignette=1-.62f*(sq(float(x)/width-.5f)+sq(float(y)/height-.5f));
            V c=pixels[i]*vignette+V(83,45,19)*flash+V(10,1,1)*power+V(92,78,70)*s.beam()*std::exp(-fire*14);
            for(int k=0;k<3;k++) rgb[3*i+k]=static_cast<unsigned char>(std::clamp(c[k],0.f,255.f));
        }
        if(std::fwrite(rgb.data(),1,rgb.size(),stdout)!=rgb.size()) throw std::runtime_error("frame write");
    }
};
}

int main(int argc,char** argv) {
    use_model07(true);
#ifdef _WIN32
    _setmode(_fileno(stdout),_O_BINARY);
#endif
    if(argc>4) return 2;
    int start=argc>1?std::atoi(argv[1]):0,stop=argc>2?std::atoi(argv[2]):330;
    int width=argc>3?std::atoi(argv[3]):800;
    if(width<160 || width>1920 || width%8 || start<0 || stop>330 || stop<=start) return 2;
    LastStand scene;
    Film film(width);
    for(int frame=0;frame<stop;frame++) {
        // Expose the approach, recovery and first lift on twos. Impact,
        // ejection, fast motion and discharge keep individual frames.
        // Derive the exposure from absolute time even for a range render.
        bool paired=frame<34 || (frame>=36 && frame<50) ||
                    (frame>=116 && frame<180) || (frame>=188 && frame<200);
        int exposure=paired ? frame-frame%2 : frame;
        while(scene.tick<exposure*4) scene.advance();
        if(frame>=start) film.render(scene);
    }
    return std::fflush(stdout)==0 ? 0:1;
}
