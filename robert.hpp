#pragma once

#include "Model.hpp"

// Each leg swings in its own outward-tilted plane. The ankle mount undoes
// this cant before toe-out is applied, keeping the planted sole level.
inline constexpr float hipSpread = 6.5f;
inline constexpr float ankleHeight = .74f;
inline constexpr float groundPlane = -3.77f;

// Display kit uses the same named joints as the procedural engineering rig.
void use_model07(bool active);
void fit_model07(ModelNode& root, bool includeEquipment=true);
void set_equipment(bool value);
bool equipment();

// Build a humanoid robot model.
// The waist pivot carries the upper body while the legs stay attached to the root.
std::unique_ptr<ModelNode> buildRobertModel();

// Append world-space triangles to the supplied list. Existing entries stay in place.
// Rigid transforms rotate precomputed, local-space normals.
void collectRobertMeshes(const ModelNode* node,
                         const Matrix4f& parentJointWorld,
                         std::vector<Triangle>& outTriangles);

// Used to extract specific nodes from the robot model.
ModelNode* findNodeByName(ModelNode* node, const std::string& name);
