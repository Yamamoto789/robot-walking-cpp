#include "robert.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>

// Return the first exact match in depth-first order. The pointer is valid only while the rig
// lives.
ModelNode* findNodeByName(ModelNode* node, const std::string& name) {
    if (!node) return nullptr;
    if (node->name == name) return node;
    for (auto& child : node->children) {
        ModelNode* found = findNodeByName(child.get(), name);
        if (found) return found;
    }
    return nullptr;
}

// Children inherit translation and rotation only. Passing full below would stretch offsets
// whenever a parent mesh changes size.
void collectRobertMeshes(const ModelNode* node,
                         const Matrix4f& parentJointWorld,
                         std::vector<Triangle>& outTriangles) {
    const Matrix4f parentTR = parentJointWorld * translationMatrix(node->position)
                              * rotationMatrix(node->rotation);
    if (node->hasGeometry) {
        // Only the pose and color vary. Keep both unit meshes alive across frames.
        static const auto sphere = createUnitSphere(Matrix4f::Identity(), Vector3f::Ones());
        static const auto cube = createUnitCube(Matrix4f::Identity(), Vector3f::Ones());
        const bool round = usesSphereMesh(node->name);
        const auto& mesh = round ? sphere : cube;
        const Vector3f size = round ? Vector3f::Constant(node->scale.mean()) : node->scale;
        const Matrix4f full = parentTR * scalingMatrix(size);
        // Cube normals are axis-aligned and joint scales are uniform. For both
        // primitives the rigid part alone maps the unit normals into world space.
        const auto rotation = parentTR.topLeftCorner<3, 3>();
        const Vector3f color = node->color / 255.f;
        for (const auto& face : mesh) {
            auto& world = outTriangles.emplace_back(face);
            for (int i = 0; i < 3; ++i) {
                world.v[i] = full * face.v[i];
                world.normal[i] = rotation * face.normal[i];
                world.color[i] = color;
            }
        }
    }

    for (const auto& child : node->children) {
        collectRobertMeshes(child.get(), parentTR, outTriangles);
    }
}

// Palette values are in byte units. Mesh collection converts them to reflectance.
std::unique_ptr<ModelNode> buildRobertModel() {
    const Vector3f cBody(135, 140, 150);
    const Vector3f cDark(85, 90, 100);
    const Vector3f cJoint(165, 170, 180);
    const Vector3f cAccent(210, 210, 210);
    const Vector3f cHeadWhite(238, 239, 244);
    const Vector3f cHeadBlue(70, 95, 170);
    const Vector3f cHeadRed(214, 68, 68);
    const Vector3f cHeadGold(236, 203, 62);
    const Vector3f cSensor(95, 226, 210);
    const Vector3f sWaistJoint = Vector3f::Constant(0.42f);
    const Vector3f sNeckJoint = Vector3f::Constant(0.24f);
    const Vector3f sShoulderJoint = Vector3f::Constant(0.34f);
    const Vector3f sElbowJoint = Vector3f::Constant(0.18f);
    const Vector3f sWristJoint = Vector3f::Constant(0.16f);
    const Vector3f sHipJoint = Vector3f::Constant(0.28f);
    const Vector3f sKneeJoint = Vector3f::Constant(0.26f);
    const Vector3f sAnkleJoint = Vector3f::Constant(0.18f);

    // The lower torso is the root. Its position and yaw move the entire character in world
    // space.
    auto lowerTorso = std::make_unique<ModelNode>(
        "Robert Lower Torso",
        Vector3f(0.0f, 0.0f, 0.0f),
        Vector3f(0.0f, 0.0f, 0.0f),
        Vector3f(1.96f, 1.36f, 0.98f),
        true,
        cBody);

    // Skirt panels follow the pelvis even as the animated waist twists above them.
    (void)lowerTorso->addChild(
        "Robert Front Skirt Left",
        Vector3f(0.34f, -0.84f, 0.44f),
        Vector3f(0.48f, 0.52f, 0.18f),
        Vector3f(8.0f, 0.0f, 0.0f),
        true,
        cHeadRed);

    (void)lowerTorso->addChild(
        "Robert Front Skirt Left Upper Groove",
        Vector3f(0.34f, -0.64f, 0.54f),
        Vector3f(0.34f, 0.04f, 0.04f),
        Vector3f(8.0f, 0.0f, 0.0f),
        true,
        cDark);

    (void)lowerTorso->addChild(
        "Robert Front Skirt Left Inner Groove",
        Vector3f(0.24f, -0.88f, 0.55f),
        Vector3f(0.04f, 0.28f, 0.04f),
        Vector3f(8.0f, 0.0f, -10.0f),
        true,
        cDark);

    (void)lowerTorso->addChild(
        "Robert Front Skirt Left Outer Groove",
        Vector3f(0.46f, -0.90f, 0.55f),
        Vector3f(0.04f, 0.24f, 0.04f),
        Vector3f(8.0f, 0.0f, 10.0f),
        true,
        cDark);

    (void)lowerTorso->addChild(
        "Robert Front Skirt Right",
        Vector3f(-0.34f, -0.84f, 0.44f),
        Vector3f(0.48f, 0.52f, 0.18f),
        Vector3f(8.0f, 0.0f, 0.0f),
        true,
        cHeadRed);

    (void)lowerTorso->addChild(
        "Robert Front Skirt Right Upper Groove",
        Vector3f(-0.34f, -0.64f, 0.54f),
        Vector3f(0.34f, 0.04f, 0.04f),
        Vector3f(8.0f, 0.0f, 0.0f),
        true,
        cDark);

    (void)lowerTorso->addChild(
        "Robert Front Skirt Right Inner Groove",
        Vector3f(-0.24f, -0.88f, 0.55f),
        Vector3f(0.04f, 0.28f, 0.04f),
        Vector3f(8.0f, 0.0f, 10.0f),
        true,
        cDark);

    (void)lowerTorso->addChild(
        "Robert Front Skirt Right Outer Groove",
        Vector3f(-0.46f, -0.90f, 0.55f),
        Vector3f(0.04f, 0.24f, 0.04f),
        Vector3f(8.0f, 0.0f, -10.0f),
        true,
        cDark);

    (void)lowerTorso->addChild(
        "Robert Side Skirt Left",
        Vector3f(1.02f, -0.46f, 0.02f),
        Vector3f(0.16f, 0.62f, 0.68f),
        Vector3f(0.0f, 0.0f, -8.0f),
        true,
        cHeadWhite);

    (void)lowerTorso->addChild(
        "Robert Side Skirt Right",
        Vector3f(-1.02f, -0.46f, 0.02f),
        Vector3f(0.16f, 0.62f, 0.68f),
        Vector3f(0.0f, 0.0f, 8.0f),
        true,
        cHeadWhite);

    (void)lowerTorso->addChild(
        "Robert Left Waist Armor",
        Vector3f(0.76f, -0.08f, 0.22f),
        Vector3f(0.20f, 0.34f, 0.34f),
        Vector3f(0.0f, 0.0f, -8.0f),
        true,
        cHeadBlue);

    (void)lowerTorso->addChild(
        "Robert Left Waist Cap",
        Vector3f(0.74f, 0.12f, 0.24f),
        Vector3f(0.14f, 0.10f, 0.26f),
        Vector3f(0.0f, 0.0f, -8.0f),
        true,
        cHeadWhite);

    (void)lowerTorso->addChild(
        "Robert Left Waist Flare Plate",
        Vector3f(1.10f, 0.02f, 0.12f),
        Vector3f(0.08f, 0.46f, 0.46f),
        Vector3f(0.0f, 8.0f, -22.0f),
        true,
        cHeadWhite);

    (void)lowerTorso->addChild(
        "Robert Left Waist Flare Trim",
        Vector3f(1.14f, 0.14f, 0.16f),
        Vector3f(0.06f, 0.16f, 0.28f),
        Vector3f(0.0f, 8.0f, -22.0f),
        true,
        cHeadBlue);

    (void)lowerTorso->addChild(
        "Robert Left Waist Vernier Housing",
        Vector3f(0.88f, -0.10f, 0.40f),
        Vector3f(0.12f, 0.14f, 0.12f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    (void)lowerTorso->addChild(
        "Robert Left Waist Vernier Nozzle",
        Vector3f(0.90f, -0.10f, 0.50f),
        Vector3f(0.08f, 0.08f, 0.08f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cAccent);

    (void)lowerTorso->addChild(
        "Robert Right Waist Armor",
        Vector3f(-0.76f, -0.08f, 0.22f),
        Vector3f(0.20f, 0.34f, 0.34f),
        Vector3f(0.0f, 0.0f, 8.0f),
        true,
        cHeadBlue);

    (void)lowerTorso->addChild(
        "Robert Right Waist Cap",
        Vector3f(-0.74f, 0.12f, 0.24f),
        Vector3f(0.14f, 0.10f, 0.26f),
        Vector3f(0.0f, 0.0f, 8.0f),
        true,
        cHeadWhite);

    (void)lowerTorso->addChild(
        "Robert Right Waist Flare Plate",
        Vector3f(-1.10f, 0.02f, 0.12f),
        Vector3f(0.08f, 0.46f, 0.46f),
        Vector3f(0.0f, -8.0f, 22.0f),
        true,
        cHeadWhite);

    (void)lowerTorso->addChild(
        "Robert Right Waist Flare Trim",
        Vector3f(-1.14f, 0.14f, 0.16f),
        Vector3f(0.06f, 0.16f, 0.28f),
        Vector3f(0.0f, -8.0f, 22.0f),
        true,
        cHeadBlue);

    (void)lowerTorso->addChild(
        "Robert Right Waist Vernier Housing",
        Vector3f(-0.88f, -0.10f, 0.40f),
        Vector3f(0.12f, 0.14f, 0.12f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    (void)lowerTorso->addChild(
        "Robert Right Waist Vernier Nozzle",
        Vector3f(-0.90f, -0.10f, 0.50f),
        Vector3f(0.08f, 0.08f, 0.08f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cAccent);

    (void)lowerTorso->addChild(
        "Robert Left Front Waist Vent Housing",
        Vector3f(0.52f, -0.28f, 0.44f),
        Vector3f(0.18f, 0.22f, 0.11f),
        Vector3f(0.0f, 0.0f, 10.0f),
        true,
        cDark);

    (void)lowerTorso->addChild(
        "Robert Left Front Waist Vent Fin Upper",
        Vector3f(0.52f, -0.22f, 0.48f),
        Vector3f(0.10f, 0.03f, 0.04f),
        Vector3f(0.0f, 0.0f, 10.0f),
        true,
        cHeadGold);

    (void)lowerTorso->addChild(
        "Robert Left Front Waist Vent Fin Lower",
        Vector3f(0.52f, -0.30f, 0.48f),
        Vector3f(0.10f, 0.03f, 0.04f),
        Vector3f(0.0f, 0.0f, 10.0f),
        true,
        cHeadGold);

    (void)lowerTorso->addChild(
        "Robert Right Front Waist Vent Housing",
        Vector3f(-0.52f, -0.28f, 0.44f),
        Vector3f(0.18f, 0.22f, 0.11f),
        Vector3f(0.0f, 0.0f, -10.0f),
        true,
        cDark);

    (void)lowerTorso->addChild(
        "Robert Right Front Waist Vent Fin Upper",
        Vector3f(-0.52f, -0.22f, 0.48f),
        Vector3f(0.10f, 0.03f, 0.04f),
        Vector3f(0.0f, 0.0f, -10.0f),
        true,
        cHeadGold);

    (void)lowerTorso->addChild(
        "Robert Right Front Waist Vent Fin Lower",
        Vector3f(-0.52f, -0.30f, 0.48f),
        Vector3f(0.10f, 0.03f, 0.04f),
        Vector3f(0.0f, 0.0f, -10.0f),
        true,
        cHeadGold);

    (void)lowerTorso->addChild(
        "Robert Codpiece Frame",
        Vector3f(0.0f, -0.38f, 0.34f),
        Vector3f(0.48f, 0.12f, 0.10f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    (void)lowerTorso->addChild(
        "Robert Codpiece Core",
        Vector3f(0.0f, -0.44f, 0.40f),
        Vector3f(0.28f, 0.26f, 0.12f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)lowerTorso->addChild(
        "Robert Codpiece Left Warning Plate",
        Vector3f(0.16f, -0.44f, 0.48f),
        Vector3f(0.08f, 0.10f, 0.04f),
        Vector3f(0.0f, 0.0f, 12.0f),
        true,
        cHeadGold);

    (void)lowerTorso->addChild(
        "Robert Codpiece Right Warning Plate",
        Vector3f(-0.16f, -0.44f, 0.48f),
        Vector3f(0.08f, 0.10f, 0.04f),
        Vector3f(0.0f, 0.0f, -12.0f),
        true,
        cHeadGold);

    (void)lowerTorso->addChild(
        "Robert Codpiece Tip",
        Vector3f(0.0f, -0.64f, 0.48f),
        Vector3f(0.18f, 0.24f, 0.12f),
        Vector3f(10.0f, 0.0f, 0.0f),
        true,
        cHeadWhite);

    (void)lowerTorso->addChild(
        "Robert Rear Skirt",
        Vector3f(0.0f, -0.74f, -0.44f),
        Vector3f(1.00f, 0.36f, 0.16f),
        Vector3f(-8.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    // Waist joint allows upper body rotation independent of legs.
    // Keep the waist pivot above the hips. Its translation also carries the idle and walking
    // offsets.
    auto waistJoint = lowerTorso->addChild(
        "Robert Waist Joint",
        Vector3f(0.0f, 0.85f, 0.0f),
        sWaistJoint,
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cJoint);

    (void)waistJoint->addChild(
        "Robert Waist Segment Upper Rail",
        Vector3f(0.0f, 0.26f, 0.28f),
        Vector3f(0.70f, 0.08f, 0.14f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    (void)waistJoint->addChild(
        "Robert Waist Segment Lower Rail",
        Vector3f(0.0f, 0.10f, 0.34f),
        Vector3f(0.58f, 0.08f, 0.12f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    (void)waistJoint->addChild(
        "Robert Waist Segment Left Block",
        Vector3f(0.20f, 0.16f, 0.40f),
        Vector3f(0.16f, 0.16f, 0.10f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)waistJoint->addChild(
        "Robert Waist Segment Right Block",
        Vector3f(-0.20f, 0.16f, 0.40f),
        Vector3f(0.16f, 0.16f, 0.10f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)waistJoint->addChild(
        "Robert Waist Segment Core",
        Vector3f(0.0f, 0.14f, 0.46f),
        Vector3f(0.20f, 0.20f, 0.10f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadGold);

    (void)waistJoint->addChild(
        "Robert Waist Segment Face Plate",
        Vector3f(0.0f, 0.20f, 0.54f),
        Vector3f(0.26f, 0.18f, 0.08f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadWhite);

    (void)waistJoint->addChild(
        "Robert Waist Segment Left V Plate",
        Vector3f(0.18f, 0.18f, 0.54f),
        Vector3f(0.22f, 0.14f, 0.08f),
        Vector3f(0.0f, 0.0f, -22.0f),
        true,
        cHeadWhite);

    (void)waistJoint->addChild(
        "Robert Waist Segment Right V Plate",
        Vector3f(-0.18f, 0.18f, 0.54f),
        Vector3f(0.22f, 0.14f, 0.08f),
        Vector3f(0.0f, 0.0f, 22.0f),
        true,
        cHeadWhite);

    (void)waistJoint->addChild(
        "Robert Waist Segment Center V Notch",
        Vector3f(0.0f, 0.10f, 0.58f),
        Vector3f(0.10f, 0.10f, 0.04f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    (void)waistJoint->addChild(
        "Robert Waist Segment Left V Trim",
        Vector3f(0.12f, 0.27f, 0.60f),
        Vector3f(0.10f, 0.03f, 0.03f),
        Vector3f(0.0f, 0.0f, -22.0f),
        true,
        cHeadBlue);

    (void)waistJoint->addChild(
        "Robert Waist Segment Right V Trim",
        Vector3f(-0.12f, 0.27f, 0.60f),
        Vector3f(0.10f, 0.03f, 0.03f),
        Vector3f(0.0f, 0.0f, 22.0f),
        true,
        cHeadBlue);

    (void)waistJoint->addChild(
        "Robert Waist Segment Left Vent Housing",
        Vector3f(0.30f, 0.18f, 0.56f),
        Vector3f(0.14f, 0.12f, 0.06f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    (void)waistJoint->addChild(
        "Robert Waist Segment Right Vent Housing",
        Vector3f(-0.30f, 0.18f, 0.56f),
        Vector3f(0.14f, 0.12f, 0.06f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    (void)waistJoint->addChild(
        "Robert Waist Segment Left Vent Fin Upper",
        Vector3f(0.30f, 0.21f, 0.60f),
        Vector3f(0.08f, 0.02f, 0.02f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadGold);

    (void)waistJoint->addChild(
        "Robert Waist Segment Left Vent Fin Lower",
        Vector3f(0.30f, 0.15f, 0.60f),
        Vector3f(0.08f, 0.02f, 0.02f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadGold);

    (void)waistJoint->addChild(
        "Robert Waist Segment Right Vent Fin Upper",
        Vector3f(-0.30f, 0.21f, 0.60f),
        Vector3f(0.08f, 0.02f, 0.02f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadGold);

    (void)waistJoint->addChild(
        "Robert Waist Segment Right Vent Fin Lower",
        Vector3f(-0.30f, 0.15f, 0.60f),
        Vector3f(0.08f, 0.02f, 0.02f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadGold);

    (void)waistJoint->addChild(
        "Robert Waist Segment Center Trim",
        Vector3f(0.0f, 0.26f, 0.60f),
        Vector3f(0.16f, 0.04f, 0.04f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    // The chest, backpack, head and both shoulders inherit the waist pose through this node.
    auto upperTorso = waistJoint->addChild(
        "Robert Upper Torso",
        Vector3f(0.0f, 0.8f, 0.0f),
        Vector3f(2.08f, 1.72f, 1.08f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    // The backpack projects along local negative Z, behind the chest plates.
    (void)upperTorso->addChild(
        "Robert Backpack Mount",
        Vector3f(0.0f, 0.04f, -0.60f),
        Vector3f(1.08f, 1.16f, 0.18f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    (void)upperTorso->addChild(
        "Robert Backpack Spine",
        Vector3f(0.0f, -0.04f, -0.68f),
        Vector3f(0.20f, 1.25f, 0.16f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cAccent);

    (void)upperTorso->addChild(
        "Robert Backpack Left Strut",
        Vector3f(0.34f, 0.06f, -0.66f),
        Vector3f(0.12f, 0.82f, 0.14f),
        Vector3f(0.0f, 0.0f, -8.0f),
        true,
        cBody);

    (void)upperTorso->addChild(
        "Robert Backpack Right Strut",
        Vector3f(-0.34f, 0.06f, -0.66f),
        Vector3f(0.12f, 0.82f, 0.14f),
        Vector3f(0.0f, 0.0f, 8.0f),
        true,
        cBody);

    (void)upperTorso->addChild(
        "Robert Backpack Core",
        Vector3f(0.0f, 0.10f, -0.84f),
        Vector3f(0.92f, 0.96f, 0.34f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)upperTorso->addChild(
        "Robert Backpack Left Thruster",
        Vector3f(0.58f, -0.06f, -0.90f),
        Vector3f(0.30f, 0.92f, 0.30f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    (void)upperTorso->addChild(
        "Robert Backpack Right Thruster",
        Vector3f(-0.58f, -0.06f, -0.90f),
        Vector3f(0.30f, 0.92f, 0.30f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    (void)upperTorso->addChild(
        "Robert Backpack Left Nozzle",
        Vector3f(0.58f, -0.54f, -0.92f),
        Vector3f(0.20f, 0.16f, 0.20f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cAccent);

    (void)upperTorso->addChild(
        "Robert Backpack Right Nozzle",
        Vector3f(-0.58f, -0.54f, -0.92f),
        Vector3f(0.20f, 0.16f, 0.20f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cAccent);

    (void)upperTorso->addChild(
        "Robert Backpack Left Fin",
        Vector3f(0.74f, 0.30f, -0.66f),
        Vector3f(0.14f, 0.56f, 0.12f),
        Vector3f(0.0f, 0.0f, -10.0f),
        true,
        cHeadWhite);

    (void)upperTorso->addChild(
        "Robert Backpack Right Fin",
        Vector3f(-0.74f, 0.30f, -0.66f),
        Vector3f(0.14f, 0.56f, 0.12f),
        Vector3f(0.0f, 0.0f, 10.0f),
        true,
        cHeadWhite);

    // Front panels use positive Z. Their offsets are relative to the torso, independent of
    // its scale.
    (void)upperTorso->addChild(
        "Robert Chest Plate",
        Vector3f(0.0f, 0.04f, 0.52f),
        Vector3f(1.72f, 1.12f, 0.15f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadWhite);

    (void)upperTorso->addChild(
        "Robert Chest Collar",
        Vector3f(0.0f, 0.60f, 0.52f),
        Vector3f(1.80f, 0.22f, 0.16f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)upperTorso->addChild(
        "Robert Left Chest Block",
        Vector3f(0.48f, 0.14f, 0.58f),
        Vector3f(0.42f, 0.62f, 0.14f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)upperTorso->addChild(
        "Robert Left Chest Vent Housing",
        Vector3f(0.82f, 0.08f, 0.62f),
        Vector3f(0.24f, 0.36f, 0.12f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    // (void)upperTorso->addChild(
    //     "Robert Left Chest Vent Frame",
    //     Vector3f(0.82f, 0.10f, 0.68f),
    //     Vector3f(0.28f, 0.12f, 0.06f),
    //     Vector3f(0.0f, 0.0f, 0.0f),
    //     true,
    //     cHeadWhite);

    (void)upperTorso->addChild(
        "Robert Left Chest Vent Fin Upper",
        Vector3f(0.82f, 0.16f, 0.69f),
        Vector3f(0.18f, 0.04f, 0.04f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadGold);

    (void)upperTorso->addChild(
        "Robert Left Chest Vent Fin Lower",
        Vector3f(0.82f, 0.06f, 0.69f),
        Vector3f(0.18f, 0.04f, 0.04f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadGold);

    (void)upperTorso->addChild(
        "Robert Right Chest Block",
        Vector3f(-0.48f, 0.14f, 0.58f),
        Vector3f(0.42f, 0.62f, 0.14f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)upperTorso->addChild(
        "Robert Right Chest Vent Housing",
        Vector3f(-0.82f, 0.08f, 0.62f),
        Vector3f(0.24f, 0.36f, 0.12f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    // (void)upperTorso->addChild(
    //     "Robert Right Chest Vent Frame",
    //     Vector3f(-0.82f, 0.10f, 0.68f),
    //     Vector3f(0.28f, 0.12f, 0.06f),
    //     Vector3f(0.0f, 0.0f, 0.0f),
    //     true,
    //     cHeadWhite);

    (void)upperTorso->addChild(
        "Robert Right Chest Vent Fin Upper",
        Vector3f(-0.82f, 0.16f, 0.69f),
        Vector3f(0.18f, 0.04f, 0.04f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadGold);

    (void)upperTorso->addChild(
        "Robert Right Chest Vent Fin Lower",
        Vector3f(-0.82f, 0.06f, 0.69f),
        Vector3f(0.18f, 0.04f, 0.04f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadGold);

    (void)upperTorso->addChild(
        "Robert Chest Intake Housing",
        Vector3f(0.0f, 0.12f, 0.62f),
        Vector3f(0.48f, 0.24f, 0.10f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    (void)upperTorso->addChild(
        "Robert Chest Intake Lip",
        Vector3f(0.0f, 0.28f, 0.66f),
        Vector3f(0.56f, 0.08f, 0.06f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)upperTorso->addChild(
        "Robert Chest Intake Fin Upper",
        Vector3f(0.0f, 0.16f, 0.67f),
        Vector3f(0.32f, 0.05f, 0.04f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadGold);

    (void)upperTorso->addChild(
        "Robert Chest Intake Fin Lower",
        Vector3f(0.0f, 0.05f, 0.67f),
        Vector3f(0.32f, 0.05f, 0.04f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadGold);

    (void)upperTorso->addChild(
        "Robert Chest Core",
        Vector3f(0.0f, -0.14f, 0.58f),
        Vector3f(0.60f, 0.76f, 0.12f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)upperTorso->addChild(
        "Robert Chest Cockpit",
        Vector3f(0.0f, -0.24f, 0.68f),
        Vector3f(0.28f, 0.28f, 0.12f),
        Vector3f(0.0f, 0.0f, 45.0f),
        true,
        cHeadRed);

    (void)upperTorso->addChild(
        "Robert Abdomen Frame",
        Vector3f(0.0f, -0.72f, 0.50f),
        Vector3f(0.88f, 0.26f, 0.14f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    (void)upperTorso->addChild(
        "Robert Abdomen Left Block",
        Vector3f(0.24f, -0.72f, 0.58f),
        Vector3f(0.18f, 0.18f, 0.10f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)upperTorso->addChild(
        "Robert Abdomen Right Block",
        Vector3f(-0.24f, -0.72f, 0.58f),
        Vector3f(0.18f, 0.18f, 0.10f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)upperTorso->addChild(
        "Robert Abdomen Core",
        Vector3f(0.0f, -0.72f, 0.60f),
        Vector3f(0.22f, 0.22f, 0.12f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadGold);

    // Attach head details beneath the neck to keep a single pivot for any future head
    // rotation.
    auto neckJoint = upperTorso->addChild(
        "Robert Neck Joint",
        Vector3f(0.0f, 1.0f, 0.0f),
        sNeckJoint,
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cJoint);

    auto head = neckJoint->addChild(
        "Robert Head",
        Vector3f(0.0f, 0.65f, 0.0f),
        Vector3f(1.02f, 1.02f, 1.02f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadWhite);

    (void)head->addChild(
        "Robert Face Frame",
        Vector3f(0.0f, 0.02f, 0.48f),
        Vector3f(0.62f, 0.78f, 0.05f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    (void)head->addChild(
        "Robert Brow Plate",
        Vector3f(0.0f, 0.26f, 0.56f),
        Vector3f(0.58f, 0.20f, 0.10f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)head->addChild(
        "Robert Eye Visor",
        Vector3f(0.0f, 0.12f, 0.61f),
        Vector3f(0.40f, 0.12f, 0.08f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cSensor);

    (void)head->addChild(
        "Robert Face Mask",
        Vector3f(0.0f, -0.04f, 0.58f),
        Vector3f(0.44f, 0.28f, 0.12f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cAccent);

    (void)head->addChild(
        "Robert Left Cheek Vent",
        Vector3f(0.24f, -0.06f, 0.58f),
        Vector3f(0.08f, 0.18f, 0.10f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)head->addChild(
        "Robert Right Cheek Vent",
        Vector3f(-0.24f, -0.06f, 0.58f),
        Vector3f(0.08f, 0.18f, 0.10f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)head->addChild(
        "Robert Chin Guard",
        Vector3f(0.0f, -0.30f, 0.62f),
        Vector3f(0.20f, 0.16f, 0.14f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadRed);

    (void)head->addChild(
        "Robert Forehead Crest",
        Vector3f(0.0f, 0.54f, 0.54f),
        Vector3f(0.14f, 0.32f, 0.10f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadGold);

    (void)head->addChild(
        "Robert Left V-Fin",
        Vector3f(0.28f, 0.70f, 0.50f),
        Vector3f(0.12f, 0.72f, 0.10f),
        Vector3f(0.0f, 0.0f, -30.0f),
        true,
        cHeadGold);

    (void)head->addChild(
        "Robert Right V-Fin",
        Vector3f(-0.28f, 0.70f, 0.50f),
        Vector3f(0.12f, 0.72f, 0.10f),
        Vector3f(0.0f, 0.0f, 30.0f),
        true,
        cHeadGold);

    (void)head->addChild(
        "Robert Left Head Side Pod",
        Vector3f(0.50f, 0.06f, 0.02f),
        Vector3f(0.12f, 0.34f, 0.34f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)head->addChild(
        "Robert Right Head Side Pod",
        Vector3f(-0.50f, 0.06f, 0.02f),
        Vector3f(0.12f, 0.34f, 0.34f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    // Left arm
    // The shoulder drives the entire arm chain. Armor offsets stay fixed in each segment
    // frame.
    auto lShoulder = upperTorso->addChild(
        "Robert Left Shoulder Joint",
        Vector3f(1.08f, 0.44f, 0.0f),
        sShoulderJoint,
        Vector3f(0.0f, 0.0f, 30.0f),
        true,
        cJoint);

    (void)lShoulder->addChild(
        "Robert Left Shoulder Armor",
        Vector3f(0.30f, 0.06f, 0.0f),
        Vector3f(0.68f, 0.40f, 0.70f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)lShoulder->addChild(
        "Robert Left Shoulder Cover",
        Vector3f(0.18f, 0.24f, 0.0f),
        Vector3f(0.38f, 0.18f, 0.50f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadWhite);

    auto lUpperArm = lShoulder->addChild(
        "Robert Left Upper Arm",
        Vector3f(0.0f, -0.57f, 0.0f),
        Vector3f(0.44f, 1.15f, 0.44f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cBody);

    auto lElbow = lUpperArm->addChild(
        "Robert Left Elbow Joint",
        Vector3f(0.0f, -0.60f, 0.0f),
        sElbowJoint,
        Vector3f(-12.0f, 0.0f, 0.0f),
        true,
        cJoint);

    auto lForearm = lElbow->addChild(
        "Robert Left Forearm",
        Vector3f(0.0f, -0.59f, 0.0f),
        Vector3f(0.28f, 1.12f, 0.28f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    (void)lForearm->addChild(
        "Robert Left Forearm Left Armor",
        Vector3f(0.21f, -0.02f, 0.02f),
        Vector3f(0.12f, 0.90f, 0.46f),
        Vector3f(0.0f, 0.0f, -12.0f),
        true,
        cHeadBlue);

    (void)lForearm->addChild(
        "Robert Left Forearm Right Armor",
        Vector3f(-0.21f, -0.02f, 0.02f),
        Vector3f(0.12f, 0.90f, 0.46f),
        Vector3f(0.0f, 0.0f, 12.0f),
        true,
        cHeadBlue);

    (void)lForearm->addChild(
        "Robert Left Forearm Upper Wedge",
        Vector3f(0.0f, 0.22f, 0.12f),
        Vector3f(0.32f, 0.26f, 0.13f),
        Vector3f(-14.0f, 0.0f, 0.0f),
        true,
        cHeadWhite);

    (void)lForearm->addChild(
        "Robert Left Forearm Mid Wedge",
        Vector3f(0.0f, -0.02f, 0.16f),
        Vector3f(0.42f, 0.34f, 0.15f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadWhite);

    (void)lForearm->addChild(
        "Robert Left Forearm Lower Wedge",
        Vector3f(0.0f, -0.24f, 0.18f),
        Vector3f(0.52f, 0.30f, 0.18f),
        Vector3f(12.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)lForearm->addChild(
        "Robert Left Forearm Wrist Guard",
        Vector3f(0.0f, -0.42f, 0.12f),
        Vector3f(0.58f, 0.18f, 0.34f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    auto lWrist = lForearm->addChild(
        "Robert Left Wrist Joint",
        Vector3f(0.0f, -0.60f, 0.0f),
        sWristJoint,
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cJoint);

    (void)lWrist->addChild(
        "Robert Left Hand",
        Vector3f(0.0f, -0.14f, 0.0f),
        Vector3f(0.28f, 0.28f, 0.28f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cAccent);

    // Right arm
    // Mirror the shoulder across local X. The gait controller supplies the opposite swing
    // angle.
    auto rShoulder = upperTorso->addChild(
        "Robert Right Shoulder Joint",
        Vector3f(-1.08f, 0.44f, 0.0f),
        sShoulderJoint,
        Vector3f(0.0f, 0.0f, -30.0f),
        true,
        cJoint);

    (void)rShoulder->addChild(
        "Robert Right Shoulder Armor",
        Vector3f(-0.30f, 0.06f, 0.0f),
        Vector3f(0.68f, 0.40f, 0.70f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)rShoulder->addChild(
        "Robert Right Shoulder Cover",
        Vector3f(-0.18f, 0.24f, 0.0f),
        Vector3f(0.38f, 0.18f, 0.50f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadWhite);

    auto rUpperArm = rShoulder->addChild(
        "Robert Right Upper Arm",
        Vector3f(0.0f, -0.57f, 0.0f),
        Vector3f(0.44f, 1.15f, 0.44f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cBody);

    auto rElbow = rUpperArm->addChild(
        "Robert Right Elbow Joint",
        Vector3f(0.0f, -0.60f, 0.0f),
        sElbowJoint,
        Vector3f(-12.0f, 0.0f, 0.0f),
        true,
        cJoint);

    auto rForearm = rElbow->addChild(
        "Robert Right Forearm",
        Vector3f(0.0f, -0.59f, 0.0f),
        Vector3f(0.28f, 1.12f, 0.28f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    (void)rForearm->addChild(
        "Robert Right Forearm Left Armor",
        Vector3f(0.21f, -0.02f, 0.02f),
        Vector3f(0.12f, 0.90f, 0.46f),
        Vector3f(0.0f, 0.0f, -12.0f),
        true,
        cHeadBlue);

    (void)rForearm->addChild(
        "Robert Right Forearm Right Armor",
        Vector3f(-0.21f, -0.02f, 0.02f),
        Vector3f(0.12f, 0.90f, 0.46f),
        Vector3f(0.0f, 0.0f, 12.0f),
        true,
        cHeadBlue);

    (void)rForearm->addChild(
        "Robert Right Forearm Upper Wedge",
        Vector3f(0.0f, 0.22f, 0.12f),
        Vector3f(0.32f, 0.26f, 0.13f),
        Vector3f(-14.0f, 0.0f, 0.0f),
        true,
        cHeadWhite);

    (void)rForearm->addChild(
        "Robert Right Forearm Mid Wedge",
        Vector3f(0.0f, -0.02f, 0.16f),
        Vector3f(0.42f, 0.34f, 0.15f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadWhite);

    (void)rForearm->addChild(
        "Robert Right Forearm Lower Wedge",
        Vector3f(0.0f, -0.24f, 0.18f),
        Vector3f(0.52f, 0.30f, 0.18f),
        Vector3f(12.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)rForearm->addChild(
        "Robert Right Forearm Wrist Guard",
        Vector3f(0.0f, -0.42f, 0.12f),
        Vector3f(0.58f, 0.18f, 0.34f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    auto rWrist = rForearm->addChild(
        "Robert Right Wrist Joint",
        Vector3f(0.0f, -0.60f, 0.0f),
        sWristJoint,
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cJoint);

    (void)rWrist->addChild(
        "Robert Right Hand",
        Vector3f(0.0f, -0.14f, 0.0f),
        Vector3f(0.28f, 0.28f, 0.28f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cAccent);

    // Left leg
    // Hip to knee and knee to ankle each span two offsets. The IK solver reads both the
    // segment and its child joint.
    auto lHip = lowerTorso->addChild(
        "Robert Left Hip Joint",
        Vector3f(0.52f, -0.74f, 0.0f),
        sHipJoint,
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cJoint);

    auto lThigh = lHip->addChild(
        "Robert Left Thigh",
        Vector3f(0.0f, -0.72f, 0.0f),
        Vector3f(0.66f, 1.45f, 0.66f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cBody);

    auto lKnee = lThigh->addChild(
        "Robert Left Knee Joint",
        Vector3f(0.0f, -0.74f, 0.0f),
        sKneeJoint,
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cJoint);

    (void)lKnee->addChild(
        "Robert Left Knee Armor",
        Vector3f(0.0f, -0.16f, 0.18f),
        Vector3f(0.52f, 0.24f, 0.22f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    auto lShin = lKnee->addChild(
        "Robert Left Shin",
        Vector3f(0.0f, -0.66f, 0.0f),
        Vector3f(0.38f, 1.22f, 0.38f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    (void)lShin->addChild(
        "Robert Left Shin Left Armor",
        Vector3f(0.24f, 0.04f, 0.02f),
        Vector3f(0.14f, 1.00f, 0.50f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)lShin->addChild(
        "Robert Left Shin Right Armor",
        Vector3f(-0.24f, 0.04f, 0.02f),
        Vector3f(0.14f, 1.00f, 0.50f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)lShin->addChild(
        "Robert Left Shin Front Armor",
        Vector3f(0.0f, -0.02f, 0.18f),
        Vector3f(0.76f, 1.08f, 0.20f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadWhite);

    (void)lShin->addChild(
        "Robert Left Ankle Guard",
        Vector3f(0.0f, -0.42f, 0.18f),
        Vector3f(0.80f, 0.22f, 0.34f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    // Ankle pitch cancels hip and knee pitch so that foot details share a level sole.
    auto lAnkle = lShin->addChild(
        "Robert Left Ankle Joint",
        Vector3f(0.0f, -0.68f, 0.05f),
        sAnkleJoint,
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cJoint);

    auto lFoot = lAnkle->addChild(
        "Robert Left Foot",
        Vector3f(0.0f, -0.12f, 0.25f),
        Vector3f(0.64f, 0.24f, 0.98f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    (void)lFoot->addChild(
        "Robert Left Foot Instep Armor",
        Vector3f(0.0f, 0.10f, 0.08f),
        Vector3f(0.72f, 0.16f, 0.60f),
        Vector3f(-12.0f, 0.0f, 0.0f),
        true,
        cHeadWhite);

    (void)lFoot->addChild(
        "Robert Left Foot Toe Armor",
        Vector3f(0.0f, 0.02f, 0.46f),
        Vector3f(0.80f, 0.19f, 0.36f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadWhite);

    (void)lFoot->addChild(
        "Robert Left Foot Heel Armor",
        Vector3f(0.0f, 0.08f, -0.36f),
        Vector3f(0.48f, 0.22f, 0.30f),
        Vector3f(10.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    // Right leg
    // The controller reuses left-leg lengths for both sides. Keep the mirrored Y and Z
    // offsets equal.
    auto rHip = lowerTorso->addChild(
        "Robert Right Hip Joint",
        Vector3f(-0.52f, -0.74f, 0.0f),
        sHipJoint,
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cJoint);

    auto rThigh = rHip->addChild(
        "Robert Right Thigh",
        Vector3f(0.0f, -0.72f, 0.0f),
        Vector3f(0.66f, 1.45f, 0.66f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cBody);

    auto rKnee = rThigh->addChild(
        "Robert Right Knee Joint",
        Vector3f(0.0f, -0.74f, 0.0f),
        sKneeJoint,
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cJoint);

    (void)rKnee->addChild(
        "Robert Right Knee Armor",
        Vector3f(0.0f, -0.16f, 0.18f),
        Vector3f(0.52f, 0.24f, 0.22f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    auto rShin = rKnee->addChild(
        "Robert Right Shin",
        Vector3f(0.0f, -0.66f, 0.0f),
        Vector3f(0.38f, 1.22f, 0.38f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    (void)rShin->addChild(
        "Robert Right Shin Left Armor",
        Vector3f(0.24f, 0.04f, 0.02f),
        Vector3f(0.14f, 1.00f, 0.50f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)rShin->addChild(
        "Robert Right Shin Right Armor",
        Vector3f(-0.24f, 0.04f, 0.02f),
        Vector3f(0.14f, 1.00f, 0.50f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    (void)rShin->addChild(
        "Robert Right Shin Front Armor",
        Vector3f(0.0f, -0.02f, 0.18f),
        Vector3f(0.76f, 1.08f, 0.20f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadWhite);

    (void)rShin->addChild(
        "Robert Right Ankle Guard",
        Vector3f(0.0f, -0.42f, 0.18f),
        Vector3f(0.80f, 0.22f, 0.34f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    auto rAnkle = rShin->addChild(
        "Robert Right Ankle Joint",
        Vector3f(0.0f, -0.68f, 0.05f),
        sAnkleJoint,
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cJoint);

    auto rFoot = rAnkle->addChild(
        "Robert Right Foot",
        Vector3f(0.0f, -0.12f, 0.25f),
        Vector3f(0.64f, 0.24f, 0.98f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cDark);

    (void)rFoot->addChild(
        "Robert Right Foot Instep Armor",
        Vector3f(0.0f, 0.10f, 0.08f),
        Vector3f(0.72f, 0.16f, 0.60f),
        Vector3f(-12.0f, 0.0f, 0.0f),
        true,
        cHeadWhite);

    (void)rFoot->addChild(
        "Robert Right Foot Toe Armor",
        Vector3f(0.0f, 0.02f, 0.46f),
        Vector3f(0.80f, 0.19f, 0.36f),
        Vector3f(0.0f, 0.0f, 0.0f),
        true,
        cHeadWhite);

    (void)rFoot->addChild(
        "Robert Right Foot Heel Armor",
        Vector3f(0.0f, 0.08f, -0.36f),
        Vector3f(0.48f, 0.22f, 0.30f),
        Vector3f(10.0f, 0.0f, 0.0f),
        true,
        cHeadBlue);

    return lowerTorso;
}
