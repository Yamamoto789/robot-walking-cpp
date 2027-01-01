#pragma once
#include "rasterizer.hpp"
#include "Model.hpp"
#include "Dynamics.hpp"

Matrix4f jointPose(const ModelNode* node);
Vector3f shadeSurface(const fragment_shader_payload& payload);
void drawStudio(rst::rasterizer& renderer, const std::vector<Triangle>& triangles,
                const ModelNode& root, const ModelNode& left, const ModelNode& right,
                int camera, bool antialias,const Dynamics& dynamics,bool inspect,bool recording);
