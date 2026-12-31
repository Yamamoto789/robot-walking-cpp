#pragma once
#include "Dynamics.hpp"
#include "Mechanics.hpp"
#include <Eigen/Geometry>

// Rig presets, never calibrated material properties or hardware ratings.
enum class Terrain { Deck, Gravel, Clay, Saturated };
struct PlantConfig {
    Terrain terrain=Terrain::Deck;
    float motor=1, pump=1; // fractions of rated drive and pump capacity
    bool rupture=false, weakened=false;
};
enum class Failure { None, Trip, Member, Ground };
struct Section {
    float deflectionMM=0, equivalentMPa=0, utilization=0, damage=0;
};
struct Drive {
    float demand=0, speed=0, motor=0, limit=0, hydraulic=0, flow=0;
    float power=0, deficit=0; // kNm, rad/s, m^3/s, kW
};
struct SoilPatch {
    Eigen::Vector3f center=Eigen::Vector3f::Zero();
    float depth=0, yaw=0, damage=0;
};
struct PlantState {
    std::array<Drive,14> drive{};
    std::array<float,2> stress{},sink{};
    std::array<SoilPatch,16> tracks{};
    float bearing=0, pressure=32, pumpFlow=0, discharge=0, relief=0;
    float motorKW=0, hydraulicKW=0, shortage=0, response=0;
    float speed=0, travel=0, strideScale=1, accelerationScale=1;
    float kineticKJ=0, residual=0;
    Eigen::Vector3f baseCorrection=Eigen::Vector3f::Zero();
    int dofs=0;
    std::array<Section,6> sections{}; // hip, knee, ankle for left then right
    int critical=0;
    float leakFlow=0, lostLitres=0, leakTime=0;
    bool isolated=false;
    float groundDamage=0, shearRatio=0;
    Failure failure=Failure::None;
    float fallTime=0, tilt=0, impactKNs=0, clearance=0, initialYaw=0;
    SoilVolume soil;
    float selfImpulse=0, fragmentTravel=0;
    bool detached=false, resting=false;

};
const PlantState& current_plant();
PlantConfig plant_config();
void configure_plant(PlantConfig config);

struct Plant {
    struct Link {
        const ModelNode* joint=nullptr;
        int parent=0;
        bool hinge=false;
        float mass=0;
        Eigen::Vector3f offset,dimensions,center,velocity=Eigen::Vector3f::Zero(),
                        omega=Eigen::Vector3f::Zero(),pivot;
        Eigen::Matrix3f axes;
    };
    PlantState state;
    PlantConfig config;
    std::array<Link,14> links;
    std::array<int,2> trackIndex{{-1,-1}};
    int cursor=0;
    // World-frame rotation errors (radians) and rates about the driven pose.
    std::array<Eigen::Vector3f,14> deflection,rate;
    float responseRate=0;
    float pitch(int link) const;
    void bind(const Balance& balance);
    void step(const Dynamics& loads,float dt,float speed,float travel);
    void ground(const Dynamics& loads,float dt);
    void actuate(float dt);
    void strength(const Dynamics& d,float dt);

};
