#include <algorithm>
#include <cctype>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>
#include <limits>
#include <chrono>
#include <cmath>

#include "Eigen/Dense"
#include "Shader.hpp"
#include "Triangle.hpp"
#include "global.hpp"
#include "rasterizer.hpp"
#include "Model.hpp"
#include "robert.hpp"

#include <GLFW/glfw3.h>

// Rodrigues rotation uses a nonzero axis. The bottom row keeps the result affine.
Eigen::Matrix4f get_rotation(float rotation_angle, const Eigen::Vector3f &axis) {
    // Calculate a rotation matrix from rotation axis and angle.
    // Note: rotation_angle is in degree.
    Eigen::Matrix4f rotation_matrix = Eigen::Matrix4f::Identity();

    float rotation_angle_rad = rotation_angle * MY_PI / 180.0;
    float cos_theta = cos(rotation_angle_rad);
    float sin_theta = sin(rotation_angle_rad);

    Eigen::Vector3f axis_ = axis.normalized();
    Eigen::Matrix3f identity = Eigen::Matrix3f::Identity();
    Eigen::Matrix3f ux;
    ux << 0, -axis_.z(), axis_.y(), axis_.z(), 0, -axis_.x(), -axis_.y(), axis_.x(), 0;

    Eigen::Matrix3f rotation_matrix_3x3 =
        cos_theta * identity + (1 - cos_theta) * (axis_ * axis_.transpose()) + sin_theta * ux;
    rotation_matrix.block<3, 3>(0, 0) = rotation_matrix_3x3;

    return rotation_matrix;
}

// The offset occupies the final column because points multiply on the right of the matrix.
Eigen::Matrix4f get_translation(const Eigen::Vector3f &translation) {
    // Calculate a transformation matrix of given translation vector.
    Eigen::Matrix4f trans = Eigen::Matrix4f::Identity();
    trans(0, 3) = translation.x();
    trans(1, 3) = translation.y();
    trans(2, 3) = translation.z();
    return trans;
}

// The camera looks down local -Z. A distinct target and a nonparallel up vector define the
// other two axes.
Eigen::Matrix4f look_at(Eigen::Vector3f eye_pos, Eigen::Vector3f target,
                        Eigen::Vector3f up = Eigen::Vector3f(0, 1, 0)) {
    Eigen::Matrix4f view = Eigen::Matrix4f::Identity();

    Eigen::Vector3f z = (eye_pos - target).normalized();
    Eigen::Vector3f x = up.cross(z).normalized();
    Eigen::Vector3f y = z.cross(x).normalized();

    Eigen::Matrix4f rotate;
    rotate << x.x(), x.y(), x.z(), 0, y.x(), y.y(), y.z(), 0, z.x(), z.y(), z.z(), 0, 0, 0, 0, 1;

    Eigen::Matrix4f translate;
    translate << 1, 0, 0, -eye_pos[0], 0, 1, 0, -eye_pos[1], 0, 0, 1, -eye_pos[2], 0, 0, 0, 1;

    view = rotate * translate * view;
    return view;
}

// This helper targets the origin. The animation pass instead aims above ground level.
Eigen::Matrix4f get_view_matrix(Eigen::Vector3f eye_pos) {
    Eigen::Matrix4f view = Eigen::Matrix4f::Identity();

    view = look_at(eye_pos, Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(0, 1, 0));

    return view;
}

// Rotate around the local pivot before translating it into world space.
Eigen::Matrix4f get_model_matrix(float rotation_angle, const Eigen::Vector3f &axis,
                                 const Eigen::Vector3f &translation) {
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();

    Eigen::Matrix4f rotation = get_rotation(rotation_angle, axis);

    Eigen::Matrix4f trans = get_translation(translation);

    model = trans * rotation * model;
    return model;
}

// Vertical field of view is in degrees. The last row saves minus view z in clip w.
Eigen::Matrix4f get_projection_matrix(float eye_fovy, float aspect_ratio, float zNear, float zFar) {
    // Create the projection matrix for the given parameters.
    // Then return it.
    Eigen::Matrix4f projection = Eigen::Matrix4f::Identity();

    float eye_fovy_rad = eye_fovy * MY_PI / 180.0;
    float top = zNear * tan(eye_fovy_rad / 2.0);
    float bottom = -top;
    float right = top * aspect_ratio;
    float left = -right;

    projection << zNear / right, 0, 0, 0, 0, zNear / top, 0, 0, 0, 0, (zNear + zFar) / (zNear - zFar),
        2 * zNear * zFar / (zNear - zFar), 0, 0, -1, 0;

    return projection;
}

// Identity callback for the shader interface. The current triangle path applies its own MVP.
Eigen::Vector3f vertex_shader(const vertex_shader_payload &payload) {
    return payload.position;
}

// Reflection helper for a unit normal. The active shader uses a halfway vector instead.
static Eigen::Vector3f reflect(const Eigen::Vector3f &vec, const Eigen::Vector3f &axis) {
    auto costheta = vec.dot(axis);
    return (2 * costheta * axis - vec).normalized();
}

// Blinn-Phong lighting uses view-space positions, so the eye is at the origin. Scale to
// display RGB only after summing the lights.
Eigen::Vector3f fragment_shader(const fragment_shader_payload &payload) {
    Eigen::Vector3f ka = Eigen::Vector3f(0.005, 0.005, 0.005);
    Eigen::Vector3f kd = payload.color;
    Eigen::Vector3f ks = Eigen::Vector3f(0.7937, 0.7937, 0.7937);

    Eigen::Vector3f amb_light_intensity{10, 10, 10};

    float p = 150;

    std::vector<light> lights = payload.view_lights;
    Eigen::Vector3f point = payload.view_pos;
    Eigen::Vector3f normal = payload.normal.normalized();

    Eigen::Vector3f result_color = {0, 0, 0};
    Eigen::Vector3f La = ka.cwiseProduct(amb_light_intensity);  // Multiply matching RGB channels.

    int i = 0;
    for (auto &light : lights) {
        // Shadow visibility gates diffuse and specular terms per light.
        // Ambient illumination is independent of visibility and is added
        // once after the loop.
        // An inverse-square falloff needs distance squared, while the angular terms use unit
        // directions.
        Vector3f l = (light.position - point).normalized();
        float r2 = (light.position - point).squaredNorm();
        Vector3f intensity = light.intensity / r2;
        Vector3f Ld = kd.cwiseProduct(intensity) * std::max(0.f, normal.dot(l));
        
        Vector3f v = (-point).normalized();
        Vector3f h = (l + v).normalized();
        Vector3f Ls = ks.cwiseProduct(intensity) * std::pow(std::max(0.f, normal.dot(h)), p);

        int in_light = 1;
        if (payload.in_light.size() > i) {
            in_light = payload.in_light[i];
        }

        result_color += (Ld + Ls) * in_light;
        i++;
    }
    result_color += La;

    return result_color * 255.f;
}

// Application details
// The CPU rasterizer uses a fixed resolution even on high-density displays.
const int renderWidth = 700;
const int renderHeight = 700;
const char windowName[] = "Walk";
const Eigen::Vector3f backgroundColor(18.0f, 22.0f, 30.0f);

// Mesh 
std::vector<Triangle *> TriangleList;

// Robert model and core body parts
std::unique_ptr<ModelNode> robert;
ModelNode* waistJoint;
ModelNode* lShoulder;
ModelNode* rShoulder;
ModelNode* lHip;
ModelNode* lKnee;
ModelNode* lAnkle;
ModelNode* rHip;
ModelNode* rKnee;
ModelNode* rAnkle;

// Environment and rasterizer details
std::function<Eigen::Vector3f(fragment_shader_payload)> active_shader = fragment_shader;
rst::rasterizer r(renderWidth, renderHeight);
Eigen::Vector3f eye_pos = {0, 10, 20};
std::vector<light> lights = {light{{-20, 20, 20}, {1100, 1100, 1100}}};

// Speed is measured in world units per second. Yaw is stored in degrees on the root.
// Model states for animations (position and orientation (yaw) is already stored in `robert`)
struct RobotState {
    float speed = 0.0f;
    float targetSpeed = 0.0f; 
    float targetYaw = 0.0f;
    float idleTime = 0.0f;  // Time spent standing still, used for idle breathing animations
    bool wasMoving = false;  // True if the robot was moving in the previous frame
    bool initialized = false;
    
    // Keep track of original waist locations for idle animation
    float baseWaistX = 0.0f;
    float baseWaistY = 0.0f;
};

// Represents the walking pattern or "gait" of the robot.
// Foot targets live in the hip-local YZ plane. They survive between frames, including a
// change of speed.
struct GaitState {
    bool ready = false; 
    bool swingLeft = false;  // True if the left leg is swinging forward, false if it's the right leg
    bool nextStraightStartSwingLeft = false;  // Decides which leg to step with first when starting to walk straight
    float swingProgress = 0.0f;  // Progress of the current step, from 0 (start) to 1 (end)
    float swingStartZ = 0.0f;  // Z position of the swinging foot at the start of the step
    float stanceStartZ = 0.0f;  // Z position of the planted foot at the start of the step
    float leftFootY = 0.0f;
    float leftFootZ = 0.0f;
    float rightFootY = 0.0f;
    float rightFootZ = 0.0f;
};

RobotState robotState;
GaitState gaitState;

// The cubic has zero slope at both endpoints, easing the swinging foot into and out of
// contact.
float smooth_pulse(float value) {
    value = std::clamp(value, 0.0f, 1.0f);
    return value * value * (3.0f - 2.0f * value);
}

// Interpolate between the recorded lift-off position and the current stride target.
float lerp(float a, float b, float t) {
    return a + (b - a) * t;
}

// Choose the short turn when the requested heading crosses the -180/180 seam.
float wrap_angle(float angle) {
    while (angle > 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

// The caller supplies a world-space XZ direction and elapsed seconds. Bind all named joints
// before the first update.
void update_model(float dx, float dz, float dt, bool speedBoost = false) {
    // 1. Input and speed state -------------------------
    const bool moving = (dx != 0.0f || dz != 0.0f);
    
    // Speeds per second
    const float walkSpeed = 2.4f;
    const float runSpeed = 4.5f;
    const float speedBlend = 10.8f;
    const float turnBlend = 4.0f;
    const float turnStartThreshold = 8.0f;

    if (!robotState.initialized) {
        robotState.baseWaistX = waistJoint->position.x();
        robotState.baseWaistY = waistJoint->position.y();
        robotState.initialized = true;
    }

    robotState.targetSpeed = moving ? (speedBoost ? runSpeed : walkSpeed) : 0.0f;

    // Blend toward the requested speed so the gait follows the travel speed.
    robotState.speed += (robotState.targetSpeed - robotState.speed) * std::min(1.0f, speedBlend * dt);
    if (std::fabs(robotState.speed) < 0.0005f) robotState.speed = 0.0f;
    float gaitScale = robotState.speed / walkSpeed;

    // 2. Leg geometry and gait tuning -------------------------
    // Read the leg lengths from the model hierarchy.
    const Vector3f upperLegOffset = lKnee->parent->position + lKnee->position;
    const Vector3f lowerLegOffset = lAnkle->parent->position + lAnkle->position;
    const float upperLegLength = upperLegOffset.norm();
    const float lowerLegLength = lowerLegOffset.norm();
    const float neutralFootY = upperLegOffset.y() + lowerLegOffset.y();
    const float neutralFootZ = upperLegOffset.z() + lowerLegOffset.z();

    // Change movement scales depending on how fast the robot is moving
    const float strideScale = std::clamp(0.55f + 0.45f * gaitScale, 0.55f, 1.30f);
    const float liftScale = std::clamp(0.50f + 0.50f * gaitScale, 0.50f, 1.20f);
    const float armScale = std::clamp(0.50f + 0.50f * gaitScale, 0.50f, 1.20f);
    const float waistScale = std::clamp(0.50f + 0.50f * gaitScale, 0.50f, 1.20f);

    // Define foot trajectory targets
    const float groundY = neutralFootY + 0.02f;
    const float stepFrontZ = neutralFootZ + 0.24f * strideScale;
    const float stepBackZ = neutralFootZ - 0.24f * strideScale;
    const float stepLift = 0.28f * liftScale;
    const float stepRange = stepFrontZ - stepBackZ;

    if (!gaitState.ready) {
        gaitState.leftFootY = groundY;
        gaitState.rightFootY = groundY;
        gaitState.leftFootZ = neutralFootZ;
        gaitState.rightFootZ = neutralFootZ;
        gaitState.swingStartZ = neutralFootZ;
        gaitState.stanceStartZ = neutralFootZ;
        gaitState.ready = true;
    }

    // Record both feet at the same instant. During the step the swing interpolates forward
    // while the stance moves back by root travel.
    auto begin_step = [&](bool nextSwingLeft) {
        gaitState.swingLeft = nextSwingLeft;
        gaitState.swingProgress = 0.0f;

        if (gaitState.swingLeft) {
            gaitState.swingStartZ = gaitState.leftFootZ;
            gaitState.stanceStartZ = gaitState.rightFootZ;
        } else {
            gaitState.swingStartZ = gaitState.rightFootZ;
            gaitState.stanceStartZ = gaitState.leftFootZ;
        }
    };

    // Standard 2-bone IK
    // Solve the leg in the local yz-plane using the law of cosines.
    auto solve_ik_leg = [&](float targetZ, float targetY, float& hipAngle, float& kneeAngle) {
        float down = -targetY;
        float back = -targetZ;
        // Clamp reach before acos. A fully straight or folded limb makes the knee direction
        // ambiguous.
        float dist = std::sqrt(down * down + back * back);
        float minReach = std::fabs(upperLegLength - lowerLegLength) + 0.001f;
        float maxReach = upperLegLength + lowerLegLength - 0.001f;
        dist = std::clamp(dist, minReach, maxReach);

        float cosKnee =
            (dist * dist - upperLegLength * upperLegLength - lowerLegLength * lowerLegLength) /
            (2.0f * upperLegLength * lowerLegLength);
        cosKnee = std::clamp(cosKnee, -1.0f, 1.0f);

        float kneeRadians = std::acos(cosKnee);
        float hipRadians = std::atan2(back, down) -
            std::atan2(lowerLegLength * std::sin(kneeRadians),
                       upperLegLength + lowerLegLength * std::cos(kneeRadians));

        hipAngle = hipRadians * 180.0f / MY_PI;
        kneeAngle = kneeRadians * 180.0f / MY_PI;
    };

    // 3. Root movement and orientation -------------------------
    float travel = 0.0f;
    float yawDelta = 0.0f;

    robert->position.y() = 0.0f;

    if (moving) {
        Vector3f dir(dx, 0, dz);
        // Normalize first so diagonal input travels the same distance as a single-axis input.
        dir = dir.normalized() * (robotState.speed * dt);
        travel = dir.norm();

        robert->position.x() += dir.x();
        robert->position.z() += dir.z();

        // Turn toward the motion direction over time
        robotState.targetYaw = std::atan2(dx, dz) * 180.0f / MY_PI;
        yawDelta = wrap_angle(robotState.targetYaw - robert->rotation.y());
        robert->rotation.y() += yawDelta * std::min(1.0f, turnBlend * dt);

        robotState.idleTime = 0.0f;
    } else {
        robotState.idleTime += 3.0f * dt;
    }

    // 4. Footstep state and foot target update -------------------------
    if (moving) {
        if (!robotState.wasMoving) {
            bool startWithLeftSwing = false;
            if (yawDelta > turnStartThreshold) {
                // Turning left: step out with right leg first.
                startWithLeftSwing = false;
            } else if (yawDelta < -turnStartThreshold) {
                // Turning right: step out with left leg first.
                startWithLeftSwing = true;
            } else {
                // Straight start: alternate the first step leg between starts.
                startWithLeftSwing = gaitState.nextStraightStartSwingLeft;
                gaitState.nextStraightStartSwingLeft = !gaitState.nextStraightStartSwingLeft;
            }
            begin_step(startWithLeftSwing);
        }

        // Advance by distance rather than frame count. The supporting foot defines the
        // remaining span of a step.
        float stanceSpan = std::max(std::fabs(gaitState.stanceStartZ - stepBackZ), 0.001f);
        float swingRate = travel / stanceSpan;
        float swingHeight = std::sin(std::clamp(gaitState.swingProgress, 0.0f, 1.0f) * MY_PI) * stepLift;
        float swingAmount = smooth_pulse(gaitState.swingProgress);

        // One foot stays on the ground while the other swings forward.
        if (gaitState.swingLeft) {
            gaitState.rightFootZ -= travel;
            gaitState.rightFootY = groundY;

            gaitState.leftFootZ = lerp(gaitState.swingStartZ, stepFrontZ, swingAmount);
            gaitState.leftFootY = groundY + swingHeight;
        } else {
            gaitState.leftFootZ -= travel;
            gaitState.leftFootY = groundY;

            gaitState.rightFootZ = lerp(gaitState.swingStartZ, stepFrontZ, swingAmount);
            gaitState.rightFootY = groundY + swingHeight;
        }

        // Once step has finished, start next step (with other foot)
        gaitState.swingProgress += swingRate;
        if (gaitState.swingProgress >= 1.0f) {
            if (gaitState.swingLeft) {
                gaitState.leftFootZ = stepFrontZ;
                gaitState.leftFootY = groundY;
                gaitState.rightFootZ = stepBackZ;
                gaitState.rightFootY = groundY;
                begin_step(false);
            } else {
                gaitState.rightFootZ = stepFrontZ;
                gaitState.rightFootY = groundY;
                gaitState.leftFootZ = stepBackZ;
                gaitState.leftFootY = groundY;
                begin_step(true);
            }
        }
    } else {
        // On stopping, blend both feet toward the neutral pose without moving the root.
        float returnBlend = std::min(1.0f, 9.0f * dt);
        gaitState.leftFootZ += (neutralFootZ - gaitState.leftFootZ) * returnBlend;
        gaitState.rightFootZ += (neutralFootZ - gaitState.rightFootZ) * returnBlend;
        gaitState.leftFootY += (groundY - gaitState.leftFootY) * returnBlend;
        gaitState.rightFootY += (groundY - gaitState.rightFootY) * returnBlend;
        gaitState.swingProgress = 0.0f;
    }

    // 5. Solve leg IK and apply joint rotation -------------------------
    float leftHipAngle = 0.0f;
    float leftKneeAngle = 0.0f;
    float rightHipAngle = 0.0f;
    float rightKneeAngle = 0.0f;

    solve_ik_leg(gaitState.leftFootZ, gaitState.leftFootY, leftHipAngle, leftKneeAngle);
    solve_ik_leg(gaitState.rightFootZ, gaitState.rightFootY, rightHipAngle, rightKneeAngle);

    lHip->rotation.x() = leftHipAngle;
    rHip->rotation.x() = rightHipAngle;
    lKnee->rotation.x() = leftKneeAngle;
    rKnee->rotation.x() = rightKneeAngle;

    // Keep feet flat on the ground by countering the hip and knee rotations
    lAnkle->rotation.x() = -(lHip->rotation.x() + lKnee->rotation.x());
    rAnkle->rotation.x() = -(rHip->rotation.x() + rKnee->rotation.x());

    // 6. Upper-body motion -------------------------
    // Opposite arm swing: right leg forward => left arm forward.
    // Use the separation of the feet as a signed phase so arm swing follows the actual
    // stride.
    float phase = 0.0f;
    if (stepRange > 0.0f) {
        phase = std::clamp((gaitState.rightFootZ - gaitState.leftFootZ) / stepRange, -1.0f, 1.0f);
    }

    float walkBob = std::sin(std::clamp(gaitState.swingProgress, 0.0f, 1.0f) * MY_PI) * 0.07f *
        std::clamp(gaitScale, 0.0f, 1.2f);
    float idleBreath = std::sin(robotState.idleTime) * 0.035f;

    lShoulder->rotation.x() = -phase * 22.0f * armScale;
    rShoulder->rotation.x() = phase * 22.0f * armScale;

    waistJoint->rotation.y() = phase * 10.0f * waistScale;
    waistJoint->position.x() = robotState.baseWaistX + phase * 0.08f * waistScale;
    waistJoint->position.y() = robotState.baseWaistY + (moving ? walkBob : idleBreath);

    if (moving) {
        // Shift the torso over the support leg to make the walk read more clearly.
        waistJoint->rotation.x() = 0.0f;
        waistJoint->rotation.z() = -phase * 4.0f * waistScale;
    } else {
        // A small breathing loop to make the idle pose feel less rigid.
        waistJoint->rotation.x() = std::sin(robotState.idleTime * 0.7f) * 1.2f;
        waistJoint->rotation.z() = std::sin(robotState.idleTime * 0.4f) * 1.0f;
        waistJoint->position.x() += std::sin(robotState.idleTime * 0.35f) * 0.015f;
    }

    robotState.wasMoving = moving;
}

// Rebuild world-space geometry after posing. TriangleList owns the allocations, while draw
// only borrows them.
void rasterize_model() {
    for (auto t : TriangleList) delete t;
    TriangleList.clear();
    collectRobertMeshes(robert.get(), Eigen::Matrix4f::Identity(), TriangleList);

    r.clear(rst::Buffers::Color | rst::Buffers::Depth);
    std::fill(r.frame_buffer().begin(), r.frame_buffer().end(), backgroundColor);
    r.set_view(look_at(eye_pos, Eigen::Vector3f(0, 1.4f, 0), Eigen::Vector3f(0, 1, 0)));
    r.set_projection(get_projection_matrix(30.0, 1, 0.1, 50));
    r.set_lights(lights);

    r.set_model(get_model_matrix(0, {0, 1, 0}, {0, 0, 0}));
    r.draw(TriangleList, true, rst::Shading::Phong);
}

// GLFW handles input and presentation. Projection, visibility and shading all run on the CPU.
int run_glfw() {
    // 1. Initialise GLFW library
    if (!glfwInit()) {
        std::cerr << "Failed to initialize GLFW\n";
        return -1;
    }

    // 2. Create GLFW window
    GLFWwindow* window = glfwCreateWindow(700, 700, "Walk", NULL, NULL);
    if (!window) {
        glfwTerminate();
        return -1;
    }
    glfwMakeContextCurrent(window);

    // 2.5. Fix issue on Mac where scene only appears on top left quadrant
    // https://stackoverflow.com/questions/70907459/glfw-window-on-macbook-16-displaying-content-only-in-upper-left-of-window
    int fbWidth, fbHeight;
    glfwGetFramebufferSize(window, &fbWidth, &fbHeight);

    float scaleX = (float)fbWidth / renderWidth;
    float scaleY = (float)fbHeight / renderHeight;

    int frame_count = 0;
    float lastFrameTime = glfwGetTime();

    // Waypoints are XZ positions. The acceptance radius tolerates a frame crossing a target.
    std::vector<Eigen::Vector2f> waypoints = {
        {0, -5}, {5, 0}, {0, 5}, {-5, 0}, {0, 0}
    };
    int current_waypoint = 0;
    
    // No speed boost on first cycle
    bool speedBoost = false;

    while (!glfwWindowShouldClose(window)) {
        // 3. Poll for any user inputs
        glfwPollEvents();

        float dx = 0.0f, dz = 0.0f;
        
        if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS) break;

        // 4. Move towards next waypoint
        Eigen::Vector2f target = waypoints[current_waypoint];
        Eigen::Vector2f pos(robert->position.x(), robert->position.z());
        Eigen::Vector2f diff = target - pos;
        
        if (diff.norm() < 0.2f) {
            current_waypoint = (current_waypoint + 1) % waypoints.size();
            // A completed loop toggles the speed request for the entire next circuit.
            if (current_waypoint == 0) speedBoost = !speedBoost;  // Alternate sprinting
        } else {
            diff.normalize();
            dx = diff.x();
            dz = diff.y();
        }

        // Get time since last frame
        // Limit one simulation step to 50 ms to bound travel after a long frame or pause.
        float now = glfwGetTime();
        float dt = std::min(0.05f, now - lastFrameTime);
        lastFrameTime = now;

        update_model(dx, dz, dt, speedBoost);
        rasterize_model();

        // 5. Collect all pixels from the rasterizer and place them into the OpenGL frame
        // Pack rows as RGB bytes. The negative pixel zoom below flips the top-first CPU
        // buffer for OpenGL.
        std::vector<unsigned char> color_buffer(700 * 700 * 3);
        const auto& fb = r.frame_buffer();
        for (int i = 0; i < fb.size(); i++) {
            color_buffer[i*3] = std::clamp(static_cast<int>(fb[i].x()), 0, 255); // R
            color_buffer[i*3+1] = std::clamp(static_cast<int>(fb[i].y()), 0, 255); // G
            color_buffer[i*3+2] = std::clamp(static_cast<int>(fb[i].z()), 0, 255); // B
        }

        // 6. Clear the window and set up for the next frame
        glClear(GL_COLOR_BUFFER_BIT); // Clear the window
        glPixelZoom(scaleX, -scaleY); // Scale scene to whole window; Image was initially drawn upside-down, this flips it
        glRasterPos2i(-1, 1); // Rasterizer origin set to top-left corner
        
        // 7. Push the matrix to the OpenGL frame using glDrawPixels
        // (This is initially stored in a hidden buffer)
        glDrawPixels(700, 700, GL_RGB, GL_UNSIGNED_BYTE, color_buffer.data());

        // 8. Swap the current buffer with the hidden buffer to display what we just drew
        glfwSwapBuffers(window);

        if (frame_count % 60 == 0) {
            std::cout << "frame count: " << frame_count << '\n';
        }
        frame_count++;
    }
    return 0;
}

// Bind pointers once after building the tree. Joint names must match the model definition
// exactly.
int main(int argc, const char **argv) {
    robert = buildRobertModel();
    collectRobertMeshes(robert.get(), Eigen::Matrix4f::Identity(), TriangleList);
    r.set_vertex_shader(vertex_shader);
    r.set_fragment_shader(active_shader);

    waistJoint = findNodeByName(robert.get(), "Robert Waist Joint");
    lShoulder = findNodeByName(robert.get(), "Robert Left Shoulder Joint");
    rShoulder = findNodeByName(robert.get(), "Robert Right Shoulder Joint");
    lHip = findNodeByName(robert.get(), "Robert Left Hip Joint");
    lKnee = findNodeByName(robert.get(), "Robert Left Knee Joint");
    lAnkle = findNodeByName(robert.get(), "Robert Left Ankle Joint");
    rHip = findNodeByName(robert.get(), "Robert Right Hip Joint");
    rKnee = findNodeByName(robert.get(), "Robert Right Knee Joint");
    rAnkle = findNodeByName(robert.get(), "Robert Right Ankle Joint");

    return run_glfw();  
}
