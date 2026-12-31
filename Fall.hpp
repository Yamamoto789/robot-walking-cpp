#pragma once
#include "Plant.hpp"
#include <vector>

// At loss of support the pose becomes the initial state of a passive
// articulated system. Positions use metres until written back to the rig.
struct Fall {
    using Velocity=Eigen::Matrix<double,37,1>;
    struct Body {
        ModelNode* node=nullptr;
        Eigen::Matrix3d reference;
        std::vector<Eigen::Vector3f> points;
    };
    Body body[14],panel;
    Eigen::Vector3d start{},position{},velocity{},spin{};
    void movePanel(PlantState& state,double dt);
    Velocity speed=Velocity::Zero();
    double quiet=0;
    void begin(Plant& plant,ModelNode& root);
    void step(Plant& plant,ModelNode& root,Dynamics& d,float dt);
};
void trip_robot();
