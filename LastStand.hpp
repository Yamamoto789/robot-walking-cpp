#pragma once
#include "Model.hpp"
#include "Walk.hpp"

// A released helmet has its own world pose. The live viewer reparents it
// to world space. The exporter retains the animated neck as its parent.
struct HelmetFlight {
    Eigen::Vector3f ejection{}, headCenter{}, velocity{}, spin{};
    Eigen::Matrix3f attitude=Eigen::Matrix3f::Identity();
    std::vector<Eigen::Vector3f> helmet;
    void launch(ModelNode* head);
    void step(ModelNode* head,float seconds);
};

// A fixed-step cinematic layered over the stock gait. Its render hierarchy
// also drives export. The control rig keeps its original mass distribution.
struct LastStand {
    static constexpr int hz=120, ticks=11*hz, hit=216, shot=1008;
    std::unique_ptr<ModelNode> rig;
    int tick=0;
    HelmetFlight flight;
    LastStand();
    void advance();
    ModelNode* part(const std::string& name) const;
    float time() const { return float(tick)/hz; }
    float beam() const;
    Eigen::Vector3f origin(const std::string& name) const;
private:
    void pose();
    void brace(float recoil);
};
