
#include <iostream>
#include <vector>
#include <Eigen/Dense>
#include "Model.hpp"

// ---- Transformation Matrices ----
// Column vectors use w = 1 for a position and w = 0 for a direction, so translation only
// moves points.
Matrix4f translationMatrix(const Vector3f& t) {
    Matrix4f M = Matrix4f::Identity(); 
    M.block<3,1>(0,3) = t;
    return M;
}

// Scale acts about the local origin before a part is positioned at its joint.
Matrix4f scalingMatrix(const Vector3f& s) {
    Matrix4f M = Matrix4f::Identity();
    M(0,0) = s.x();
    M(1,1) = s.y();
    M(2,2) = s.z();
    return M;
}

// The rig stores angles in degrees. Convert at the trigonometric boundary on each axis.
Matrix4f rotationX(float degrees) {
    float r = degrees * M_PI / 180.0f;
    Matrix4f M;

    M << 1, 0, 0, 0,
         0, cos(r), -sin(r), 0,
         0, sin(r), cos(r), 0,
         0, 0, 0, 1;

    return M;
}

Matrix4f rotationY(float degrees) {
    float r = degrees * M_PI / 180.0f;
    Matrix4f M;

    M << cos(r), 0, sin(r), 0,
         0, 1, 0, 0,
         -sin(r), 0, cos(r), 0,
         0, 0, 0, 1;

    return M;
}

Matrix4f rotationZ(float degrees) {
    float r = degrees * M_PI / 180.0f;
    Matrix4f M;

    M << cos(r), -sin(r), 0, 0,
         sin(r), cos(r), 0, 0,
         0, 0, 1, 0,
         0, 0, 0, 1;

    return M;
}

// Rightmost acts first, so a local point rotates around X, then Y, then Z.
Matrix4f rotationMatrix(const Vector3f& eulerDeg) {
    return rotationZ(eulerDeg.z()) * rotationY(eulerDeg.y()) * rotationX(eulerDeg.x());
}

// ---- Unit Cube ----
// Bake the transform into twelve triangles. Separate face normals keep cube edges sharp.
std::vector<Triangle> createUnitCube(const Matrix4f& transform, const Vector3f& color) {
    std::vector<Triangle> triangles;
    static const std::vector<Vector3f> vertices = {
        Vector3f(0.5, -0.5, 0.5),
        Vector3f(0.5, -0.5, -0.5),
        Vector3f(-0.5, -0.5, -0.5),
        Vector3f(-0.5, -0.5, 0.5),
        Vector3f(0.5, 0.5, 0.5),
        Vector3f(0.5, 0.5, -0.5),
        Vector3f(-0.5, 0.5, -0.5),
        Vector3f(-0.5, 0.5, 0.5),
    };
    static const int faces[12][3] = {
        {0, 3, 2}, {0, 2, 1},
        {1, 5, 4}, {1, 4, 0},
        {0, 4, 7}, {0, 7, 3},
        {3, 7, 6}, {3, 6, 2},
        {2, 6, 5}, {2, 5, 1},
        {4, 5, 6}, {4, 6, 7} 
    };

    triangles.reserve(12);
    for (int i = 0; i < 12; i++) {
        Triangle& t = triangles.emplace_back();
        for (int j = 0; j < 3; j++) {
            Vector3f v_local = vertices[faces[i][j]];
            Vector4f v_world = transform * v_local.homogeneous();
            t.setVertex(j, v_world);
            
            // Default color, normal, etc. can be set here
            t.setColor(j, color[0], color[1], color[2]);
        }
        
        // Calculate basic face normal
        Vector3f a = t.v[0].head<3>();
        Vector3f b = t.v[1].head<3>();
        Vector3f c = t.v[2].head<3>();
        Vector3f normal = (b - a).cross(c - a).normalized();
        t.setNormal(0, normal);
        t.setNormal(1, normal);
        t.setNormal(2, normal);

    }
    return triangles;
}

// Names also select geometry. Renaming a joint can change both the mesh and the animation
// lookup.
bool usesSphereMesh(const std::string& name) {
    std::string lower = name;
    std::transform(lower.begin(), lower.end(), lower.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return lower.find("joint") != std::string::npos;
}

// Each pole has a single position. Wrap the seam by index so adjacent edges
// share exactly the same coordinates, including the last longitude.
std::vector<Triangle> createUnitSphere(const Matrix4f& transform,
                                       const Vector3f& color, int stacks, int slices) {
    if (stacks < 2 || slices < 3) return {};
    const Matrix3f normalMat = transform.block<3, 3>(0, 0).inverse().transpose();
    std::vector<Vector3f> points;
    points.emplace_back(0, 1, 0);
    for (int i = 1; i < stacks; ++i) {
        float phi = static_cast<float>(M_PI) * i / stacks;
        for (int j = 0; j < slices; ++j) {
            float theta = 2.f * static_cast<float>(M_PI) * j / slices;
            points.emplace_back(std::sin(phi) * std::cos(theta), std::cos(phi),
                                std::sin(phi) * std::sin(theta));
        }
    }
    const int south = static_cast<int>(points.size());
    points.emplace_back(0, -1, 0);

    std::vector<Triangle> triangles;
    triangles.reserve(2 * (stacks - 1) * slices);
    auto emit = [&](int a, int b, int c) {
        auto& face = triangles.emplace_back();
        int corner = 0;
        for (int index : {a, b, c}) {
            const auto& p = points[index];
            face.setVertex(corner, transform * p.homogeneous());
            face.setNormal(corner, (normalMat * p).normalized());
            face.setColor(corner++, color.x(), color.y(), color.z());
        }
    };
    for (int j = 0; j < slices; ++j) {
        int left = 1 + j, right = 1 + (j + 1) % slices;
        emit(0, right, left);
        for (int i = 1; i < stacks - 1; ++i) {
            emit(left, right, left + slices);
            emit(right, right + slices, left + slices);
            left += slices;
            right += slices;
        }
        emit(left, right, south);
    }
    return triangles;
}
