#pragma once
#include <Eigen/Core>
#include <functional>
#include <vector>

struct GLFWwindow;

// Both controllers return a direction in the ground plane. The gait solver
// normalizes that direction and blends toward walking or running speed.
struct Movement {
    float dx = 0;
    float dz = 0;
    bool sprint = false;
};

using Controller = std::function<Movement(GLFWwindow*, const Eigen::Vector2f&)>;
int run_walk(const Controller& controller);

// Headless entry points for regression tests and CPU benchmarks. Initialize
// once before stepping. A frame view remains valid until the next draw.
bool initialize_walk();
void update_model(float dx, float dz, float dt, bool speedBoost = false);
const std::vector<Eigen::Vector3f>& rasterize_model();
