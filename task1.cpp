#include "Walk.hpp"
#include <array>

int main() {
    // Targets are world-space XZ points. Completing a circuit alternates
    // between walking and sprinting, starting with a walk.
    const std::array<Eigen::Vector2f, 5> route{{{0, -5}, {5, 0}, {0, 5}, {-5, 0}, {0, 0}}};
    std::size_t next = 0;
    bool sprint = false;
    return run_walk([&](GLFWwindow*, const Eigen::Vector2f& position) {
        Eigen::Vector2f delta = route[next] - position;
        if (delta.norm() < 0.2f) {
            next = (next + 1) % route.size();
            if (next == 0) sprint = !sprint;
            return Movement{0, 0, sprint};
        }
        delta.normalize();
        return Movement{delta.x(), delta.y(), sprint};
    });
}
