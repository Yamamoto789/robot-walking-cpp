#include "Mechanics.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>

// Four Euler-Bernoulli beam elements, each with displacement and slope
// at both ends. Clamp the first node. Recover outer-fibre stress from
// the first element's root curvature. E = 200 GPa in kN/m^2.
BeamResult bendBeam(double radius,double remaining,double span,double couple) {
    constexpr double E=2.e8;
    const double inertia=.25*3.141592653589793*std::pow(radius,4)*(1-std::pow(.78,4))*remaining;
    const double h=span/4, h2=h*h;
    Eigen::Matrix4d element;
    element<<12,6*h,-12,6*h, 6*h,4*h2,-6*h,2*h2,
             -12,-6*h,12,-6*h, 6*h,2*h2,-6*h,4*h2;
    element*=E*inertia/(h*h2);
    Eigen::Matrix<double,10,10> stiffness=Eigen::Matrix<double,10,10>::Zero();
    for(int i=0;i<4;++i) stiffness.block<4,4>(2*i,2*i)+=element;
    using Load=Eigen::Matrix<double,8,1>;
    Load rhs=Load::Zero();
    rhs[7]=couple;
    const Load u=stiffness.bottomRightCorner<8,8>().ldlt().solve(rhs);
    const double curvature=6*u[0]/h2-2*u[1]/h;
    return {u[6],E*radius*curvature*.001};
}

void SoilVolume::reset(float x,float z) {
    left=x-width*cell/2;
    back=z-width*cell/2;
    columns.assign(width*width,{});
    volume=deepest=0;
}

void SoilVolume::compress(float x,float z,float forceKN,float dt) {
    if(columns.empty() || forceKN<=0 || dt<=0) return;
    const int cx=int(std::floor((x-left)/cell)),cz=int(std::floor((z-back)/cell));
    for(int k=0;k<layers;++k) {
        // Square load bulb with a 2:1 spread. Distribute the force
        // across a wider cross section in each successive pair of layers.
        const int r=1+k/2;
        const float side=cell*(2*r+1);
        const float pressure=forceKN/(side*side);
        const float yield=32+12*k;
        if(pressure<=yield) continue;
        for(int j=std::max(0,cz-r);j<=std::min(width-1,cz+r);++j)
            for(int i=std::max(0,cx-r);i<=std::min(width-1,cx+r);++i) {
                Column& c=columns[j*width+i];
                float& strain=c.strain[k];
                const float target=std::min(.105f,(pressure-yield)/1500.f);
                const float delta=std::max(0.f,target-strain)*(1-std::exp(-dt*14));
                strain+=delta;
                c.depth+=delta*cell;
                volume+=delta*cell*cell*cell;
                deepest=std::max(deepest,c.depth);
            }
    }
}

float SoilVolume::depth(float x,float z) const {
    if(columns.empty()) return 0;
    const float u=(x-left)/cell-.5f,v=(z-back)/cell-.5f;
    if(u<0 || v<0 || u>=width-1 || v>=width-1) return 0;
    const int i=int(u),j=int(v);
    auto row=[&](int y) {
        const auto* c=&columns[y*width+i];
        return c[0].depth*(1-(u-i))+c[1].depth*(u-i);
    };
    return row(j)*(1-(v-j))+row(j+1)*(v-j);
}
