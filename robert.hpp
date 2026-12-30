#pragma once

#include "Model.hpp"

// Build a humanoid robot model.
// The visible waist joint carries the upper body while the legs stay attached to the root.
std::unique_ptr<ModelNode> buildRobertModel();

// Append world-space triangles to the supplied list. Existing entries stay in place.
// Collect meshes for the robot model.
// Visible nodes whose names contain "joint" (case insensitive) use spheres. Others use cubes.
void collectRobertMeshes(const ModelNode* node,
                         const Matrix4f& parentJointWorld,
                         std::vector<Triangle*>& outTriangles);

// Used to extract specific nodes from the robot model.
ModelNode* findNodeByName(ModelNode* node, const std::string& name);