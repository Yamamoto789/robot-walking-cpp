#pragma once

#include "Model.hpp"

// Build a humanoid robot model.
// The waist is a dedicated joint node (no geometry) so upper/lower body can rotate naturally.
std::unique_ptr<ModelNode> buildRobertModel();

// Collect meshes for the robot model.
// Nodes with "Hand" in their names are generated as spheres; others are cubes.
void collectRobertMeshes(const ModelNode* node,
                         const Matrix4f& parentJointWorld,
                         std::vector<Triangle*>& outTriangles);

// Used to extract specific nodes from the robot model.
ModelNode* findNodeByName(ModelNode* node, const std::string& name);