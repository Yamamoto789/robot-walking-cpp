#include "Studio.hpp"
#include "Plant.hpp"
#include "robert.hpp"
#include <cmath>
#include <array>

Matrix4f look_at(Vector3f, Vector3f, Vector3f);
Matrix4f get_projection_matrix(float, float, float, float);

Matrix4f jointPose(const ModelNode* node) {
    if (!node) return Matrix4f::Identity();
    return jointPose(node->parent) * translationMatrix(node->position) * rotationMatrix(node->rotation);
}

// Lights are in view space. Keep ambient reflectance colored, and allow
// glass-covered sensors to stay luminous even when facing away from the key.
Vector3f shadeSurface(const fragment_shader_payload& p) {
    if (p.finish == Finish::Sensor) return p.color*242.f + Vector3f::Constant(13.f);
    float ks=.085f;
    int exponent=32;
    switch(p.finish) {
        case Finish::Metal: ks=.54f; exponent=64; break;
        case Finish::Frame: ks=.08f; exponent=16; break;
        case Finish::Rubber: ks=.018f; exponent=8; break;
        default: break;
    }
    const Vector3f v = -p.view_pos.normalized();
    // Molded paint has a broad satin reflection under a tighter clear
    // coat. At grazing angles it reflects more of the studio surround.
    const bool painted=p.finish==Finish::Paint;
    if(painted) ks=ks*std::clamp(1.4f-p.roughness,.4f,1.4f)+.24f*p.metallic;
    const float grazing=1.f-std::clamp(p.normal.dot(v),0.f,1.f);
    const float edge=grazing*grazing*grazing*grazing*grazing;
    Vector3f color = p.color * (.243f + .092f*p.normal.y());
    if(painted) color+=Vector3f(.105f,.119f,.135f)*edge;
    for (size_t i=0; i<p.view_lights.size(); ++i) {
        if (i<p.in_light.size() && !p.in_light[i]) continue;
        const auto& light = p.view_lights[i];
        const Vector3f d = light.position - p.view_pos;
        const float inv = 1.f/d.squaredNorm();
        const Vector3f l = d * std::sqrt(inv);
        const float cosine = p.normal.dot(l);
        if (cosine<=0) continue;
        const float highlight = std::max(0.f,p.normal.dot((v+l).normalized()));
        // All four shininess exponents are powers of two.
        float power=highlight;
        for(int e=1;e<exponent;e*=2) power*=power;
        float specular=ks*power;
        if(painted) {
            const float sharp=power*power;
            specular+=(.28f+.36f*edge)*sharp*sharp;
        }
        color += light.intensity.cwiseProduct(p.color*cosine + Vector3f::Constant(specular))*inv;
    }
    // Roll bright paint into white gradually to keep bevels visible.
    const float peak=color.maxCoeff();
    if (peak>.78f) color *= (1.f-.0484f/(peak-.56f))/peak;
    if(painted) {
        // Reflect a tall diffused studio panel across curved shells. The
        // panel stays in camera space and rolls off across both axes.
        const Vector3f r=2.f*p.normal.dot(v)*p.normal-v;
        const float x=(r.x()+.62f)*5.f, y=(r.y()-.41f)*1.7f;
        const float window=std::max(0.f,r.z())/(1.f+x*x*x*x+y*y*y*y);
        color+=(Vector3f::Ones()-color)*((.16f+.62f*p.color.minCoeff())*window);
    }
    return color*255.f;
}

namespace {
thread_local int width=700;
constexpr float floorY=groundPlane; // The outward hip angle is compensated in the gait solver.

// The planar floor is drawn before the opaque robot. Intersect each scanline
// with the floor once and step horizontally in world space. Contact shadows
// follow the two feet and lose contrast as the sole lifts.
void floorPass(std::vector<Vector3f>& pixels, const Matrix4f& view, const Matrix4f& projection,
               const Vector3f& eye, const Vector3f& center, const ModelNode& left, const ModelNode& right) {
    const Vector3f rightAxis=view.row(0).head<3>(), up=view.row(1).head<3>(), back=view.row(2).head<3>();
    const float scale = 2.f/(width*projection(1,1));
    const Vector3f soles[] = {(jointPose(&left)*Vector4f(0,-ankleHeight,.18f,1)).head<3>(),
                              (jointPose(&right)*Vector4f(0,-ankleHeight,.18f,1)).head<3>()};
    const float alpha[] = {
        .68f/std::max(1.f,1.f+5.f*(soles[0].y()-floorY)),
        .68f/std::max(1.f,1.f+5.f*(soles[1].y()-floorY))
    };
    // Tread marks live in world space. Prepare the local sole axes once
    // per draw, then shade a compressed centre and a raised soil rim.
    const Terrain ground=plant_config().terrain;
    const auto& state=current_plant();
    const auto& dynamics=current_dynamics();
    const float grounded=std::clamp((state.tilt-36.f)/45.f,0.f,1.f);
    const float yaw=state.initialYaw*.0174532925f;
    const float sx=std::sin(yaw), sz=std::cos(yaw);
    struct Patch { float x,z,c,s,amount; };
    std::array<Patch,16> tracks;
    int count=0;
    for(const auto& t:current_plant().tracks) if(t.depth>.001f) {
        tracks[count++]={t.center.x(),t.center.z(),std::cos(t.yaw),std::sin(t.yaw),
                         std::min(1.f,t.depth/.105f)};
    }
    for(int y=0; y<width; ++y) {
        Vector3f* row=pixels.data()+y*width;
        const Vector3f sky = Vector3f(20,28,43)+Vector3f(39,49,61)*(float(y)/width);
        const Vector3f mid = up*((width*.5f-y-.5f)*scale)-back;
        if (mid.y()>=-.001f) {std::fill_n(row,width,sky);continue;}
        const float dist=(floorY-eye.y())/mid.y();
        if(dist>32.f) {std::fill_n(row,width,sky);continue;}
        const Vector3f step=rightAxis*(scale*dist);
        const Vector3f start=eye+mid*dist-step*(width*.5f-.5f);
        const float haze=std::clamp((dist-17.f)/15.f,0.f,1.f);
        const Vector3f tint=ground==Terrain::Saturated ? Vector3f(105,82,62) :
                            ground==Terrain::Clay ? Vector3f(143,105,78) :
                            ground==Terrain::Gravel ? Vector3f(103,101,92) : Vector3f(67,79,94);
        const Vector3f floor=sky*haze+tint*(1.f-haze);
        for(int x=0;x<width;++x){
            const Vector3f q=start+step*float(x);
            const float grid=std::min(std::abs(q.x()-std::round(q.x())),std::abs(q.z()-std::round(q.z())));
            const float line=std::max(0.f,1.f-grid/(scale*dist))*(1-haze);
            const float dx=q.x()-center.x(), dz=q.z()-center.z();
            float shade=.18f*std::max(0.f,1.f-.16f*(dx*dx+dz*dz));
            for(int side=0;side<2;++side){
                const auto& foot=soles[side];
                const float r2=(q.x()-foot.x())*(q.x()-foot.x())+(q.z()-foot.z())*(q.z()-foot.z());
                const float weight=std::max(0.f,1.f-r2*.96f);
                shade+=alpha[side]*weight*weight;
            }
            // As the chassis comes down the contact shadow shifts from
            // the feet to the long axis of the fallen machine.
            if(grounded>0) {
                const float a=dx*sx+dz*sz,b=dz*sx-dx*sz;
                const float penumbra=std::max(0.f,1.f-.067f*a*a-.36f*b*b);
                shade+=grounded*.47f*penumbra*penumbra;
                const float px=q.x()-dynamics.pressure.x(),pz=q.z()-dynamics.pressure.z();
                if(dynamics.normalKN>0) shade+=.12f*grounded*std::max(0.f,1.f-px*px-pz*pz);
            }
            float detail=.119f*line;
            if(ground!=Terrain::Deck) {
                if(state.soil.deepest>0) {
                    const float rut=state.soil.depth(q.x()*Dynamics::metres,q.z()*Dynamics::metres);
                    shade+=std::min(.40f,2.5f*rut);
                }
                const auto ix=unsigned(int(std::floor(q.x()*33)));
                const auto iz=unsigned(int(std::floor(q.z()*33)));
                unsigned hash=ix*73856093u ^ iz*19349663u;
                hash=(hash^(hash>>13))*2654435761u;
                detail=.05f*line+(float(hash>>24)/255.f-.5f)*.16f*(1-haze);
                for(int i=0;i<count;++i) {
                    const auto& t=tracks[i];
                    const float xw=q.x()-t.x,zw=q.z()-t.z;
                    if(xw*xw+zw*zw>1.95f) continue;
                    const float u=std::abs(t.c*xw-t.s*zw);
                    const float v=t.s*xw+t.c*zw-.22f;
                    const float edge=std::max({u-.42f,std::abs(v)-.84f,u+std::abs(v)-1.12f});
                    const float rim=std::max(0.f,1-std::abs(edge-.034f)*16.f);
                    const float tread=std::fmod(std::abs(v)+.06f*u,.18f)<.045f?.16f:0.f;
                    detail+=t.amount*(.19f*rim-(.31f+tread)*std::clamp(-edge*25,0.f,1.f));
                }
            }
            row[x]=floor*std::clamp(1.f+detail-std::min(.85f,shade),.08f,1.4f);
        }
    }
}

// Project short-lived dust lobes from the impact point, not the moving
// ankle. Drawing them before the chassis keeps the armour opaque. Each
// footprint has a fixed seed so pausing and rendering again is stable.
Vector2f screenPoint(const Matrix4f& vp,const Vector3f& p) {
    const Vector4f h=vp*Vector4f(p.x(),p.y(),p.z(),1);
    return Vector2f(1+h.x()/h.w(),1-h.y()/h.w())*(width*.5f);
}
void dustPass(std::vector<Vector3f>& pixels,const Matrix4f& vp,const Dynamics& d) {
    for(const auto& mark:d.prints) {
        const float t=mark.age/(.32f+.29f*mark.strength);
        if(t>=1 || mark.strength<=0) continue;
        const float fade=std::min(1.f,t*10)*(1-t)*(1-t);
        const float w=(vp*Vector4f(mark.origin.x(),mark.origin.y(),mark.origin.z(),1)).w();
        if(w<1.f) continue;
        const float scale=width*1.866f/w;
        for(int i=0;i<44;++i) {
            const float a=i*2.39996f;
            const float seed=float(i*37%43)/43.f;
            const float radius=.43f+(.65f+seed)*mark.strength*(t*(2-t));
            const float y=.03f+t*(1.f-t)*(.25f+.48f*seed)*mark.strength;
            const Vector2f p=screenPoint(vp,mark.origin+Vector3f(radius*std::cos(a),y,radius*std::sin(a)));
            const float rx=scale*(.07f+.13f*seed+.26f*t);
            const float ry=rx*(.22f+.28f*seed);
            const Vector3f color=Vector3f(187,181,167)*(1-.28f*seed);
            const float opacity=mark.strength*fade*(.23f+.26f*seed);
            for(int j=std::max(0,int(p.y()-ry));j<=std::min(width-1,int(p.y()+ry));++j) {
                const float dy=(j-p.y())/ry;
                for(int k=std::max(0,int(p.x()-rx));k<=std::min(width-1,int(p.x()+rx));++k) {
                    const float dx=(k-p.x())/rx;
                    const float mask=std::max(0.f,1-dx*dx-dy*dy);
                    auto& pixel=pixels[j*width+k];
                    pixel+=(color-pixel)*(opacity*mask*mask);
                }
            }
        }
    }
}

// Opt-in inspection view. The cyan plumb line projects the mass centre
// onto the floor. Amber tracks the centre of pressure only under load.
void loadPass(std::vector<Vector3f>& pixels,const Matrix4f& vp,const Dynamics& d) {
    auto dot=[&](Vector2f point,int radius,Vector3f color,float alpha) {
        const int x=int(std::round(point.x())),y=int(std::round(point.y()));
        for(int j=std::max(0,y-radius);j<=std::min(width-1,y+radius);++j)
            for(int i=std::max(0,x-radius);i<=std::min(width-1,x+radius);++i)
                if((i-x)*(i-x)+(j-y)*(j-y)<=radius*radius) {
                    auto& px=pixels[j*width+i];
                    px+=(color-px)*alpha;
                }
    };
    const Vector3f cyan(77,239,236),amber(255,183,69),ink(10,23,41);
    auto marker=[&](Vector2f p,int radius,Vector3f color) {
        dot(p,radius+2,ink,.9f);
        dot(p,radius,color,1.f);
        dot(p,2,ink,.9f);
    };
    Vector3f ground=d.center;
    ground.y()=groundPlane;
    const Vector2f top=screenPoint(vp,d.center),base=screenPoint(vp,ground);
    for(float s=0;s<1;s+=.035f) dot(top+(base-top)*s,1,cyan,.9f);
    marker(top,6,cyan);
    marker(base,5,cyan);
    for(const auto& leg:d.legs) if(leg.planted) {
        const auto pos=screenPoint(vp,leg.contact);
        marker(pos,3+int(4*leg.normalKN/Dynamics::weightKN),amber);
    }
    if(d.normalKN>0) marker(screenPoint(vp,d.pressure),5,amber);
}

// Opposite depth samples cancel the slope of a flat plate. Tight gaps
// between panels darken, but the distant floor and sky cannot cast halos.
// Only the paused cameras spend time on this screen-space approximation.
void shadeRecesses(rst::rasterizer& renderer, const Matrix4f& projection) {
    const auto& z=renderer.depth_buffer();
    auto& pixels=renderer.frame_buffer();
    // The CPU viewport maps NDC depth to [0.1, 50]. Recover view-space
    // separation relative to one projected pixel at the center sample.
    constexpr float nearZ=.1f, farZ=50.f;
    const float focal=width*.5f*projection(1,1);
    constexpr int offsets[][2]={{1,0},{0,1},{1,1},{1,-1},{3,1},{1,-3},{3,-1},{1,3},
                                 {5,4},{4,-5},{5,-4},{4,5},{11,0},{0,11},{8,8},{8,-8},
                                 {14,5},{5,-14},{14,-5},{5,14},{13,12},{12,-13}};
    for(int y=0;y<width;++y) for(int x=0;x<width;++x) {
        const int i=y*width+x;
        if(!std::isfinite(z[i])) continue;
        const float center=farZ-z[i];
        const float scale=nearZ*farZ/center;
        float shade=0;
        for(const auto& step:offsets) {
            const int dx=step[0], dy=step[1];
            if(x<dx || x+dx>=width || y<std::abs(dy) || y+std::abs(dy)>=width) continue;
            const int delta=dx+dy*width;
            const float distance=std::sqrt(float(dx*dx+dy*dy));
            auto horizon=[&](float sample) {
                if(!std::isfinite(sample)) return 0.f;
                const float rise=(z[i]-sample)/(farZ-sample);
                const float slope=rise*focal/distance;
                const float fade=std::max(0.f,1.f-std::abs(rise)*scale*2.8f);
                return fade*slope/std::sqrt(1.f+slope*slope);
            };
            // Weight nearby seams more than broad occlusion under the
            // visor and around the jaw. Ignore the sky at silhouettes.
            if(!std::isfinite(z[i+delta]) || !std::isfinite(z[i-delta])) continue;
            const float pair=horizon(z[i+delta])+horizon(z[i-delta]);
            shade+=std::max(0.f,pair-.045f)*(distance>12.f ? .42f : 1.f);
        }
        pixels[i]*=1.f-std::min(.51f,shade*.049f);
    }
}

// Light, contrast-gated post-AA for the Phong pass. Only soften pixels on
// transitions, preserving flat paint, tread shadows and fine sensor cores.
void soften(std::vector<Vector3f>& pixels) {
    // Retain the unfiltered previous row. The next row is still pristine,
    // so there is no need to copy the entire color buffer.
    std::vector<Vector3f> above(width);
    std::copy_n(pixels.begin(),width,above.begin());
    for(int y=1;y<width-1;++y) {
        auto* row=pixels.data()+y*width;
        Vector3f left=row[0];
        for(int x=1;x<width-1;++x){
            const Vector3f center=row[x];
            const auto& right=row[x+1];
            const auto& below=row[x+width];
            const float h=std::abs(left.y()-right.y()), v=std::abs(above[x].y()-below.y());
            if (std::max(h,v)>=32.f)
                row[x]=.68f*center+.16f*(h>v ? left+right : above[x]+below);
            above[x]=center;
            left=center;
        }
    }
}
}

void drawStudio(rst::rasterizer& renderer, const std::vector<Triangle>& triangles,
                const ModelNode& root, const ModelNode& left, const ModelNode& right,
                int camera, bool antialias,const Dynamics& dynamics,bool inspect,bool recording) {
    width=int(std::lround(std::sqrt(renderer.frame_buffer().size())));
    // Inspection cameras are fixed relative to the current heading. Normal
    // walking follows translation only, so turns remain visible.
    const float angles[]={0,0,-28,90,180,-32,-141};
    const auto& plant=current_plant();
    const bool falling=plant.fallTime>0;
    const float tilt=std::clamp(plant.tilt/85.f,0.f,1.f);
    // Do not spin the inspection camera with a tumbling body.
    const float yaw=camera ? (falling ? plant.initialYaw : root.rotation.y())+angles[camera] : 0.f;
    const Matrix3f turn=rotationY(yaw).topLeftCorner<3,3>();
    const Vector3f center=root.position+Vector3f(0,-.22f,0);
    // Keep the key light and ground fixed when moving in to inspect the head.
    const Vector3f target=falling ? center+Vector3f(0,tilt*.42f,0) : camera==5 ? root.position+Vector3f(0,2.46f,0) : center;
    const Vector3f offset=camera==5 ? Vector3f(0,-.44f,4.79f) :
                          camera ? Vector3f(0,(camera==2 || camera==6) ? -1.82f : .16f,15.55f) : Vector3f(0,4.7f,18.3f);
    const Vector3f eye=target+turn*(falling ?
        Vector3f(0,offset.y()*(1-tilt)+7.f*tilt,std::max(16.f,offset.z())+tilt*1.5f) : offset);
    const Matrix4f view=look_at(eye,target,Vector3f::UnitY());
    const Matrix4f projection=get_projection_matrix(30,1,.1f,50);
    renderer.clear(rst::Buffers::Depth);
    floorPass(renderer.frame_buffer(),view,projection,eye,center,left,right);
    const Matrix4f vp=projection*view;
    dustPass(renderer.frame_buffer(),vp,dynamics);
    renderer.set_view(view);
    renderer.set_projection(projection);
    renderer.set_model(Matrix4f::Identity());
    renderer.set_lights({{center+turn*Vector3f(-9,13,14),{329,317,298}},
                         {center+turn*Vector3f(10,4,7),{49,57,65}},
                         {center+turn*Vector3f(5,9,-9),{143,157,177}}});
    auto& pixels=renderer.frame_buffer();
    if (!camera || !antialias || recording) {
        renderer.draw(triangles,true,rst::Shading::Phong);
        if (camera) shadeRecesses(renderer,projection);
        if (antialias) soften(pixels);
        if(inspect) loadPass(pixels,vp,dynamics);
        return;
    }

    // In a paused view sample a 2x2 grid with independent depth tests.
    // Reuse the same rasterizer instead of allocating a 4x depth surface.
    const auto background=pixels;
    std::vector<Vector3f> sum(pixels.size(),Vector3f::Zero());
    for (float dx : {-.5f,.5f}) for (float dy : {-.5f,.5f}) {
        Matrix4f sample=projection;
        sample(0,2)+=dx/width;
        sample(1,2)+=dy/width;
        renderer.set_projection(sample);
        renderer.clear(rst::Buffers::Depth);
        pixels=background;
        renderer.draw(triangles,true,rst::Shading::Phong);
        shadeRecesses(renderer,sample);
        for (size_t i=0;i<pixels.size();++i) sum[i]+=pixels[i];
    }
    for (size_t i=0;i<pixels.size();++i) pixels[i]=sum[i]*.25f;
    if(inspect) loadPass(pixels,vp,dynamics);
}
