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
// Select the detailed kit and a square offline framebuffer before initialization.
void configure_showcase(int size, bool video=false);
// Detach the helmet once. Movement and steering remain enabled.
bool eject_head();
void update_model(float dx, float dz, float dt, bool speedBoost = false);
// Ground distance required to brake from the current speed.
float stopping_distance();
const std::vector<Eigen::Vector3f>& rasterize_model();

// 0 follows the walker. 1..4 inspect the pose. 5 frames the head and chest. 6 shows the rear quarter.
void set_camera(int index);
void set_antialias(bool enabled);
struct ModelNode;
// Valid after initialization, until the next initialize_walk().
const ModelNode& current_robot();
