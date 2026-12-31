#include "Walk.hpp"
#include <GLFW/glfw3.h>

int main() {
    // Opposite keys cancel. Either Shift key requests the faster gait.
    return run_walk([](GLFWwindow* window, const Eigen::Vector2f&) {
        auto down = [window](int key) { return glfwGetKey(window, key) == GLFW_PRESS; };
        return Movement{float(down(GLFW_KEY_D) - down(GLFW_KEY_A)),
                        float(down(GLFW_KEY_S) - down(GLFW_KEY_W)),
                        down(GLFW_KEY_LEFT_SHIFT) || down(GLFW_KEY_RIGHT_SHIFT)};
    });
}
