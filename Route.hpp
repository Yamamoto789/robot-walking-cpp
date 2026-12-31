#pragma once
#include "Walk.hpp"
#include <array>

// Alternate a walking and sprinting lap. Start braking while the target
// is still ahead, then wait for the body to stop before changing heading.
struct Route {
    const std::array<Eigen::Vector2f,5> points{{{0,-5},{5,0},{0,5},{-5,0},{0,0}}};
    std::size_t next=0;
    bool sprint=false;
    Movement operator()(GLFWwindow*,const Eigen::Vector2f& position) {
        const Eigen::Vector2f delta=points[next]-position;
        const float remaining=delta.norm();
        const float stop=stopping_distance();
        if(remaining<.2f && stop==0) {
            next=(next+1)%points.size();
            if(!next) sprint=!sprint;
            return {};
        }
        if(remaining<=stop+.16f) return {};
        return {delta.x(),delta.y(),sprint};
    }
};
