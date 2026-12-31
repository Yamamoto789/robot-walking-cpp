#pragma once
#include <Eigen/Core>
#include <array>

struct ModelNode;

// Animation estimates. Positions are in world-space rig units, not metres.
// Loads are the external ground-reaction contributions at the joints.
struct LegLoad {
    bool planted=true;
    float normalKN=0, hipKNm=0, kneeKNm=0, ankleKNm=0;
    Eigen::Vector3f cop=Eigen::Vector3f::Zero(),reaction=Eigen::Vector3f::Zero();
    Eigen::Vector3f contact=Eigen::Vector3f::Zero();
};
struct Footfall {
    Eigen::Vector3f origin=Eigen::Vector3f::Zero();
    float age=1, strength=0;
};
struct Dynamics {
    static constexpr float flightTime=.28f, metres=18.f/7.037f, tonnes=60.f, weightKN=tonnes*9.81f;
    std::array<LegLoad,2> legs{}; // left, right
    std::array<Footfall,4> prints{};
    Eigen::Vector3f center=Eigen::Vector3f::Zero();
    Eigen::Vector3f pressure=Eigen::Vector3f::Zero();
    float normalKN=0;
};

const Dynamics& current_dynamics();
void set_load_view(bool enabled);

// The controller consumes the previous solved pose. Feedback is never
// recomputed on a redraw, and never iterates the same spring twice.
struct Balance {
    struct Chain {
        const ModelNode *hip, *knee, *ankle, *shoulder, *elbow;
        float previousLift=0, peakLift=0, closing=0, pulse=0, elapsed=1;
    };
    std::array<Chain,2> chains{};
    const ModelNode *pelvis, *chest, *pack, *head;
    Dynamics state;
    std::array<float,2> groundOffset{};
    int nextPrint=0;
    float lateral=0, fore=0, compliance=0;
    void sample(const ModelNode& root,float dt,float acceleration,float shift,float run,float launchIn);
};
