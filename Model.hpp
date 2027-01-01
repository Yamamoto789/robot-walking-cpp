
#pragma once

#include "Triangle.hpp"
#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <cmath>
#include <memory>
#include <Eigen/Dense>

using namespace Eigen;

// Positions and Euler angles belong to the parent joint frame. Scale records the baked design dimensions.
struct ModelNode {
    std::string name;
    Vector3f position;
    Vector3f rotation;
    Vector3f scale;

    ModelNode* parent = nullptr;
    bool hasGeometry = false;
    Vector3f color;
    // Geometry is baked in physical units. Joint transforms never stretch children.
    std::vector<Triangle> mesh;
    bool kit = false;
    std::vector<Triangle> equipmentMesh;
    Finish finish = Finish::Paint;

    // The root owns its descendants. A child points back to its parent without extending its
    // lifetime.
    std::vector<std::unique_ptr<ModelNode>> children;

    ModelNode(const std::string& name,
              const Vector3f& pos = Vector3f::Zero(),
              const Vector3f& rot = Vector3f::Zero(),
              const Vector3f& scl = Vector3f::Ones(),
              bool geom = true,
              const Vector3f col = {255, 255, 255})
        : name(name), position(pos), rotation(rot), scale(scl), hasGeometry(geom), color(col) {}

    // The builder takes scale before rotation, whereas the constructor takes rotation before
    // scale.
    ModelNode* addChild(const std::string& name,
                        const Vector3f& pos,
                        const Vector3f& scl,
                        const Vector3f& rot = Vector3f::Zero(),
                        bool geom = true,
                        const Vector3f col = {255, 255, 255}) {
        children.push_back(std::make_unique<ModelNode>(name, pos, rot, scl, geom, col));
        children.back()->parent = this;
        return children.back().get();
    }
};


// ---- Transformation Matrices ----
Matrix4f translationMatrix(const Vector3f& t);
Matrix4f scalingMatrix(const Vector3f& s);
Matrix4f rotationX(float degrees);
Matrix4f rotationY(float degrees);
Matrix4f rotationZ(float degrees);
Matrix4f rotationMatrix(const Vector3f& eulerDeg);

// ---- Unit Cube ----
std::vector<Triangle> createUnitCube(const Matrix4f& transform, const Vector3f& color);

// ---- Unit Sphere ----
std::vector<Triangle> createUnitSphere(const Matrix4f& transform, const Vector3f& color, int stacks = 10, int slices = 16);