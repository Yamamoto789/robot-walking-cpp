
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
std::vector<Triangle*> createUnitCube(const Matrix4f& transform, const Vector3f& color) {
    std::vector<Triangle*> triangles;
    std::vector<Vector3f> vertices = {
        Vector3f(0.5, -0.5, 0.5),
        Vector3f(0.5, -0.5, -0.5),
        Vector3f(-0.5, -0.5, -0.5),
        Vector3f(-0.5, -0.5, 0.5),
        Vector3f(0.5, 0.5, 0.5),
        Vector3f(0.5, 0.5, -0.5),
        Vector3f(-0.5, 0.5, -0.5),
        Vector3f(-0.5, 0.5, 0.5),
    };
    int faces[12][3] = {
        {0, 3, 2}, {0, 2, 1},
        {1, 5, 4}, {1, 4, 0},
        {0, 4, 7}, {0, 7, 3},
        {3, 7, 6}, {3, 6, 2},
        {2, 6, 5}, {2, 5, 1},
        {4, 5, 6}, {4, 6, 7} 
    };

    for (int i = 0; i < 12; i++) {
        Triangle* t = new Triangle();
        for (int j = 0; j < 3; j++) {
            Vector3f v_local = vertices[faces[i][j]];
            Vector4f v_world = transform * v_local.homogeneous();
            t->setVertex(j, v_world);
            
            // Default color, normal, etc. can be set here
            t->setColor(j, color[0], color[1], color[2]);
        }
        
        // Calculate basic face normal
        Vector3f a = t->v[0].head<3>();
        Vector3f b = t->v[1].head<3>();
        Vector3f c = t->v[2].head<3>();
        Vector3f normal = (b - a).cross(c - a).normalized();
        t->setNormal(0, normal);
        t->setNormal(1, normal);
        t->setNormal(2, normal);

        triangles.push_back(t);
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

// The local radius is one. The caller owns each returned triangle and releases it on mesh
// rebuild.
std::vector<Triangle*> createUnitSphere(const Matrix4f& transform,
                                        const Vector3f& color,
                                        int stacks,
                                        int slices) {
    std::vector<Triangle*> triangles;
    triangles.reserve(static_cast<size_t>(stacks * slices * 2));

    // Normals transform by the inverse transpose to stay perpendicular under nonuniform
    // scale.
    Matrix3f normalMat = transform.block<3, 3>(0, 0).inverse().transpose();

    auto sphereVertex = [](float u, float v) {
        const float phi = v * static_cast<float>(M_PI);          // 0..pi
        const float theta = u * 2.0f * static_cast<float>(M_PI); // 0..2pi
        return Vector3f(std::sin(phi) * std::cos(theta),
                        std::cos(phi),
                        std::sin(phi) * std::sin(theta));
    };

    // Each latitude band shares corner positions with its neighbors. The pole rows collapse
    // to a point.
    for (int i = 0; i < stacks; ++i) {
        float v0 = static_cast<float>(i) / static_cast<float>(stacks);
        float v1 = static_cast<float>(i + 1) / static_cast<float>(stacks);

        for (int j = 0; j < slices; ++j) {
            float u0 = static_cast<float>(j) / static_cast<float>(slices);
            float u1 = static_cast<float>(j + 1) / static_cast<float>(slices);

            Vector3f p00 = sphereVertex(u0, v0);
            Vector3f p10 = sphereVertex(u1, v0);
            Vector3f p01 = sphereVertex(u0, v1);
            Vector3f p11 = sphereVertex(u1, v1);

            Vector3f n00 = (normalMat * p00).normalized();
            Vector3f n10 = (normalMat * p10).normalized();
            Vector3f n01 = (normalMat * p01).normalized();
            Vector3f n11 = (normalMat * p11).normalized();

            Vector4f w00 = transform * p00.homogeneous();
            Vector4f w10 = transform * p10.homogeneous();
            Vector4f w01 = transform * p01.homogeneous();
            Vector4f w11 = transform * p11.homogeneous();

            Triangle* t1 = new Triangle();
            t1->setVertex(0, w00);
            t1->setVertex(1, w01);
            t1->setVertex(2, w10);
            t1->setColor(0, color.x(), color.y(), color.z());
            t1->setColor(1, color.x(), color.y(), color.z());
            t1->setColor(2, color.x(), color.y(), color.z());
            t1->setNormal(0, n00);
            t1->setNormal(1, n01);
            t1->setNormal(2, n10);
            triangles.push_back(t1);

            Triangle* t2 = new Triangle();
            t2->setVertex(0, w10);
            t2->setVertex(1, w01);
            t2->setVertex(2, w11);
            t2->setColor(0, color.x(), color.y(), color.z());
            t2->setColor(1, color.x(), color.y(), color.z());
            t2->setColor(2, color.x(), color.y(), color.z());
            t2->setNormal(0, n10);
            t2->setNormal(1, n01);
            t2->setNormal(2, n11);
            triangles.push_back(t2);
        }
    }

    return triangles;
}