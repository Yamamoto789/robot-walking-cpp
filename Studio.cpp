#include "Studio.hpp"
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
    float ks=.15f;
    int exponent=32;
    switch(p.finish) {
        case Finish::Metal: ks=.54f; exponent=64; break;
        case Finish::Frame: ks=.08f; exponent=16; break;
        case Finish::Rubber: ks=.018f; exponent=8; break;
        default: break;
    }
    const Vector3f v = -p.view_pos.normalized();
    Vector3f color = p.color * (.26f + .08f*p.normal.y());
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
        const float specular=ks*power;
        color += light.intensity.cwiseProduct(p.color*cosine + Vector3f::Constant(specular))*inv;
    }
    // Roll bright paint into white gradually to keep bevels visible.
    const float peak=color.maxCoeff();
    if (peak>.8f) color *= (1.f-.04f/(peak-.6f))/peak;
    return color*255.f;
}

namespace {
constexpr int width=700;
constexpr float floorY=-3.77f; // Hip -0.39, stance reach 3.08, tread offset 0.30.

// The planar floor is drawn before the opaque robot. Intersect each scanline
// with the floor once and step horizontally in world space. Contact shadows
// follow the two feet and lose contrast as the sole lifts.
void floorPass(std::vector<Vector3f>& pixels, const Matrix4f& view, const Matrix4f& projection,
               const Vector3f& eye, const Vector3f& center, const ModelNode& left, const ModelNode& right) {
    const Vector3f rightAxis=view.row(0).head<3>(), up=view.row(1).head<3>(), back=view.row(2).head<3>();
    const float scale = 2.f/(width*projection(1,1));
    const Vector3f soles[] = {(jointPose(&left)*Vector4f(0,-.3f,.18f,1)).head<3>(),
                              (jointPose(&right)*Vector4f(0,-.3f,.18f,1)).head<3>()};
    const float alpha[] = {
        .68f/std::max(1.f,1.f+5.f*(soles[0].y()-floorY)),
        .68f/std::max(1.f,1.f+5.f*(soles[1].y()-floorY))
    };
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
        const Vector3f floor=sky*haze+Vector3f(67,79,94)*(1.f-haze);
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
            row[x]=floor*(1.f+.119f*line-std::min(.85f,shade));
        }
    }
}

// Light, contrast-gated post-AA for the Phong pass. Only soften pixels on
// transitions, preserving flat paint, tread shadows and fine sensor cores.
void soften(std::vector<Vector3f>& pixels) {
    // Retain the unfiltered previous row. The next row is still pristine,
    // so there is no need to copy the entire color buffer.
    std::array<Vector3f,width> above;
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
                int camera, bool antialias) {
    // Inspection cameras are fixed relative to the current heading. Normal
    // walking follows translation only, so turns remain visible.
    const float angles[]={0,0,34,90,180};
    const float yaw=camera ? root.rotation.y()+angles[camera] : 0.f;
    const Matrix3f turn=rotationY(yaw).topLeftCorner<3,3>();
    const Vector3f center=root.position+Vector3f(0,-.22f,0);
    const Vector3f eye=center+turn*(camera?Vector3f(0,1.5f,15.25f):Vector3f(0,4.7f,18.3f));
    const Matrix4f view=look_at(eye,center,Vector3f::UnitY());
    const Matrix4f projection=get_projection_matrix(30,1,.1f,50);
    renderer.clear(rst::Buffers::Depth);
    floorPass(renderer.frame_buffer(),view,projection,eye,center,left,right);
    renderer.set_view(view);
    renderer.set_projection(projection);
    renderer.set_model(Matrix4f::Identity());
    renderer.set_lights({{center+turn*Vector3f(-9,13,14),{347,335,322}},
                         {center+turn*Vector3f(10,4,7),{55,69,87}},
                         {center+turn*Vector3f(5,9,-9),{119,157,201}}});
    auto& pixels=renderer.frame_buffer();
    if (!camera || !antialias) {
        renderer.draw(triangles,true,rst::Shading::Phong);
        if (antialias) soften(pixels);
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
        for (size_t i=0;i<pixels.size();++i) sum[i]+=pixels[i];
    }
    for (size_t i=0;i<pixels.size();++i) pixels[i]=sum[i]*.25f;
}
