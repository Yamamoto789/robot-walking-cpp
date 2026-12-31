#include "robert.hpp"
#include "Primitives.hpp"

ModelNode* findNodeByName(ModelNode* node, const std::string& name) {
    if (!node || node->name == name) return node;
    for (auto& child : node->children)
        if (auto* found = findNodeByName(child.get(), name)) return found;
    return nullptr;
}

// Local meshes already contain the actual taper, bevel and scale. Only
// rigid transforms remain, so each normal transforms by the rotation alone.
void collectRobertMeshes(const ModelNode* node, const Matrix4f& parent, std::vector<Triangle>& out) {
    const Matrix4f pose = parent * translationMatrix(node->position) * rotationMatrix(node->rotation);
    if (node->hasGeometry) {
        const Vector3f color = node->color / 255.f;
        for (const auto& face : node->mesh) {
            auto& t = out.emplace_back(face);
            t.finish = node->finish;
            for (int k=0; k<3; ++k) {
                t.v[k] = pose * face.v[k];
                t.normal[k] = pose.topLeftCorner<3,3>() * face.normal[k];
                t.color[k] = color;
            }
        }
    }
    for (const auto& child : node->children) collectRobertMeshes(child.get(), pose, out);
}

namespace {
using V = Vector3f;
using Node = ModelNode*;
const V zero(0,0,0);
struct Coat { V rgb; Finish type = Finish::Paint; };
const Coat shell{{222,230,234}}, trim{{151,171,191}}, blue{{43,85,149}},
           navy{{33,53,85}}, red{{194,64,53}}, gold{{255,173,50}},
           frame{{48,62,79},Finish::Frame}, steel{{117,139,158},Finish::Metal},
           rubber{{28,36,45},Finish::Rubber}, lens{{58,246,219},Finish::Sensor};

// Pivots are independent of the parts that cover them. Their names form
// the contract with the gait controller, never a geometry selector.
Node pivot(Node p, const std::string& name, V at, V rotation=zero) {
    return p->addChild("Robert "+name, at, V::Ones(), rotation, false);
}

Node plate(Node p, const std::string& name, V at, V size, Coat coat,
           float bevel=0, float topX=1, float topZ=1, float lean=0, V rotation=zero) {
    auto* n = p->addChild("Robert "+name, at, size, rotation, true, coat.rgb);
    n->mesh = armorBox(size, bevel, topX, topZ, lean);
    n->finish = coat.type;
    return n;
}

// Radii are independent to support recessed nozzles and stepped axles.
Node drum(Node p, const std::string& name, V at, float bottom, float top, float length,
          Coat coat, V rotation=zero, int sides=12) {
    auto* n = p->addChild("Robert "+name, at, {2*bottom,length,2*bottom},rotation,true,coat.rgb);
    n->mesh = radialPart(bottom,top,length,sides);
    n->finish = coat.type;
    return n;
}

void helmet(Node chest) {
    auto neck = pivot(chest,"Neck Joint",{0,.79f,0});
    drum(neck,"Neck ring",zero,.29f,.24f,.34f,steel);
    auto head = pivot(neck,"Head",{0,.53f,0});
    plate(head,"Helmet",{0,.02f,-.06f},{.91f,.83f,.82f},shell,.16f,.89f,.88f,-.04f);
    plate(head,"Crown",{0,.404f,-.07f},{.65f,.17f,.62f},trim,.07f,.78f,.87f);
    plate(head,"Helmet rear seal",{0,.094f,-.461f},{.554f,.145f,.09f},navy,.021f);
    plate(head,"Rear sensor",{0,.10f,-.51f},{.218f,.052f,.025f},lens);
    // The frame stands proud of the helmet. The dark reveal around the
    // luminous strip must remain visible from the front (issue #3).
    plate(head,"Face Frame",{0,.035f,.373f},{.79f,.41f,.17f},frame,.054f,1.06f);
    plate(head,"Optical slit",{0,.094f,.465f},{.60f,.085f,.035f},lens,.009f,.94f);
    plate(head,"Brow",{0,.245f,.372f},{.86f,.156f,.32f},shell,.055f,.85f,.7f,-.045f);
    plate(head,"Respirator",{0,-.182f,.394f},{.31f,.32f,.24f},shell,.07f,1.38f,.92f,.03f);
    plate(head,"Filter",{0,-.225f,.518f},{.215f,.07f,.026f},navy);
    plate(head,"Brow badge",{0,.264f,.526f},{.156f,.156f,.064f},navy,.018f,.72f);
    plate(head,"Chin",{0,-.362f,.335f},{.23f,.125f,.26f},steel,.032f,1.2f);
    for (float s : {-1.f,1.f}) {
        const std::string id = s>0 ? "Left " : "Right ";
        plate(head,id+"Cheek",{s*.31f,-.165f,.278f},{.155f,.409f,.365f},shell,.047f,1.29f,1,-.04f,{0,0,-s*13});
        drum(head,id+"Receiver",{s*.442f,.014f,-.067f},.188f,.166f,.128f,navy,{0,0,-90*s},8);
        drum(head,id+"Receiver cap",{s*.512f,.014f,-.067f},.115f,.102f,.046f,gold,{0,0,-90*s},6);
        // Rear-swept communication vanes leave the visor unobstructed.
        plate(head,id+"Aerial",{s*.502f,.246f,-.22f},{.082f,.59f,.16f},gold,.014f,.46f,.38f,-.13f,{-22,0,-s*16});
    }
}

void trunk(Node pelvis, Node waist, Node chest) {
    plate(pelvis,"Hip housing",zero,{1.48f,.68f,.83f},navy,.105f,.91f);
    plate(pelvis,"Belt",{0,.215f,.065f},{1.56f,.18f,.87f},steel,.054f);
    plate(pelvis,"Codpiece Frame",{0,-.195f,.484f},{.31f,.66f,.195f},shell,.05f,1.39f);
    plate(pelvis,"Codpiece Core",{0,-.11f,.6f},{.224f,.31f,.105f},navy,.037f,1.17f);
    plate(pelvis,"Belt lock",{0,-.078f,.662f},{.118f,.16f,.036f},gold);
    drum(waist,"Waist bearing",{0,-.055f,0},.47f,.51f,.31f,frame);
    plate(waist,"Abdomen",{0,.185f,0},{1.05f,.54f,.868f},red,.10f,1.24f,1.1f);
    plate(waist,"Abdomen seam",{0,.13f,.45f},{.96f,.043f,.045f},navy);
    plate(chest,"Breastplate",{0,.112f,0},{1.49f,1.046f,1.05f},blue,.145f,1.43f,1.12f,.016f);
    plate(chest,"Collar",{0,.65f,0},{1.55f,.2f,.87f},navy,.082f,.84f);
    plate(chest,"Bridge",{0,.205f,.588f},{.445f,.74f,.255f},navy,.07f,1.44f,1,.05f);
    plate(chest,"Rangefinder",{0,.246f,.758f},{.328f,.198f,.094f},steel,.028f);
    plate(chest,"Rangefinder lens",{0,.246f,.816f},{.224f,.091f,.034f},lens);
    plate(chest,"Keel",{0,-.252f,.54f},{.48f,.21f,.22f},trim,.04f,1.5f);
    plate(chest,"Backpack",{0,.036f,-.685f},{1.19f,1.08f,.57f},frame,.11f,.92f);
    plate(chest,"Battery",{0,.07f,-.975f},{.52f,.775f,.19f},blue,.055f);
    plate(chest,"Battery strip",{0,.21f,-1.079f},{.28f,.07f,.045f},lens);
    helmet(chest);
}

// Mirror one parametrized kit about the model's sagittal plane.
void equipment(Node pelvis, Node chest, float s, const std::string& id) {
    auto vent = plate(chest,id+"Intake",{s*.609f,.16f,.58f},{.414f,.43f,.21f},frame,.039f,1.055f,1,0,{0,0,-s*9});
    for (int i=-1; i<=1; ++i)
        plate(vent,id+"Louver "+std::to_string(i),{0,.113f*i,.107f},{.333f,.058f,.082f},gold,0,1,1,0,{-15,0,0});
    plate(chest,id+"Pack rail",{s*.475f,.235f,-.923f},{.225f,.92f,.23f},trim,.043f);
    drum(chest,id+"Thruster",{s*.462f,-.331f,-.942f},.227f,.149f,.45f,steel,{16,0,0});
    drum(chest,id+"Exhaust",{s*.462f,-.55f,-1.005f},.164f,.146f,.049f,rubber,{16,0,0});
    auto flank=plate(pelvis,id+"Waist Armor",{s*.911f,-.331f,-.02f},{.254f,.81f,.784f},shell,.064f,.85f,.87f,0,{0,0,s*14});
    plate(flank,id+"Waist Cap",{s*.117f,.192f,0},{.105f,.22f,.58f},blue,.031f);
    drum(flank,id+"Waist Vernier Housing",{s*.133f,-.106f,0},.172f,.133f,.089f,steel,{0,0,-s*90},6);
    drum(flank,id+"Vernier",{s*.19f,-.106f,0},.086f,.08f,.057f,navy,{0,0,-s*90},6);
    // Positive local Z faces forward. Negative pitch swings the lower edge out.
    auto hinge = pivot(pelvis,id+"Skirt Hinge",{s*.532f,.048f,.512f},{-10,0,0});
    auto skirt = plate(hinge,id+"Front Skirt",{0,-.446f,0},{.654f,.856f,.18f},shell,.056f,.855f);
    plate(skirt,id+"Skirt inset",{0,.183f,.09f},{.41f,.144f,.055f},navy,.016f);
    plate(skirt,id+"Skirt marker",{s*.09f,.183f,.12f},{.16f,.063f,.025f},gold);
    plate(pelvis,id+"Rear Skirt",{s*.39f,-.352f,-.529f},{.756f,.805f,.188f},trim,.052f,.9f,1,0,{14,0,0});
}

void arm(Node chest, float s, const std::string& id) {
    const V axle(0,0,-s*90);
    auto shoulder = pivot(chest,id+"Shoulder Joint",{s*1.24f,.327f,0},{0,0,s*10});
    drum(shoulder,id+"Shoulder axle",zero,.275f,.275f,.616f,steel,axle);
    // The pauldron rotates on a second bearing, independent of arm swing.
    auto bearing = pivot(chest,id+"Pauldron pivot",shoulder->position);
    auto shellTop = plate(bearing,id+"Shoulder Armor",{s*.278f,.127f,0},{1.01f,.756f,1.011f},shell,.11f,.81f,.84f,0,{0,0,s*6});
    plate(shellTop,id+"Shoulder rail",{0,.358f,0},{.78f,.144f,.736f},trim,.053f,.94f);
    plate(shellTop,id+"Shoulder band",{0,-.166f,.473f},{.762f,.096f,.058f},blue,.014f);
    plate(shellTop,id+"Panel tab",{s*.233f,.056f,.488f},{.164f,.179f,.054f},trim,.02f);
    plate(shellTop,id+"Panel screw",{s*.233f,.056f,.521f},{.086f,.052f,.028f},navy);
    plate(shellTop,id+"Rear band",{0,.017f,-.481f},{.684f,.12f,.051f},navy,.014f);
    plate(shellTop,id+"Shoulder beacon",{s*.437f,.085f,0},{.088f,.145f,.326f},gold,.028f);
    plate(shoulder,id+"Upper Arm",{0,-.549f,0},{.515f,.88f,.564f},shell,.079f,1.15f);
    auto elbow = pivot(shoulder,id+"Elbow Joint",{0,-1.091f,0},{-13,0,0});
    drum(elbow,id+"Elbow pin",zero,.214f,.214f,.525f,frame,axle);
    drum(elbow,id+"Elbow cap",{s*.271f,0,0},.135f,.127f,.052f,steel,axle,6);
    auto forearm=plate(elbow,id+"Forearm",{0,-.606f,0},{.655f,.918f,.704f},shell,.085f,.86f,.87f);
    plate(forearm,id+"Forearm guard",{s*.274f,-.031f,0},{.18f,.76f,.57f},trim,.059f,.74f,.75f,0,{0,0,s*4});
    plate(forearm,id+"Wrist stripe",{0,-.27f,.351f},{.39f,.089f,.046f},navy);
    plate(forearm,id+"Control",{0,.152f,.333f},{.19f,.289f,.079f},trim,.035f,.73f);
    plate(forearm,id+"Control strip",{0,.166f,.374f},{.083f,.174f,.029f},navy);
    auto wrist=pivot(elbow,id+"Wrist Joint",{0,-1.102f,0});
    drum(wrist,id+"Cuff",zero,.282f,.306f,.191f,frame);
    auto hand=plate(wrist,id+"Hand",{0,-.292f,0},{.393f,.467f,.47f},frame,.063f);
    plate(hand,id+"Knuckle plate",{s*.187f,.035f,0},{.123f,.34f,.414f},steel,.044f);
    for (int k=0;k<4;++k)
        plate(hand,id+"Finger "+std::to_string(k),{-s*.142f,.145f-.101f*k,.056f},{.222f,.091f,.493f},rubber,.026f);
    plate(hand,id+"Thumb",{-s*.212f,.025f,.234f},{.162f,.279f,.214f},steel,.041f,1,1,0,{-25,0,0});
}

void leg(Node pelvis, float s, const std::string& id) {
    const V axle(0,0,-s*90);
    auto hip = pivot(pelvis,id+"Hip Joint",{s*.528f,-.39f,0});
    drum(hip,id+"Hip bearing",zero,.267f,.267f,.521f,frame,axle);
    auto thigh=plate(hip,id+"Thigh",{0,-.77f,0},{.607f,1.34f,.648f},shell,.092f,1.09f,1.05f);
    plate(thigh,id+"Thigh inset",{s*.303f,-.274f,0},{.079f,.54f,.32f},trim,.032f);
    plate(thigh,id+"Thigh seam",{0,-.355f,.321f},{.48f,.052f,.033f},trim);
    auto knee=pivot(thigh,id+"Knee Joint",{0,-.78f,0});
    drum(knee,id+"Knee axle",zero,.26f,.26f,.71f,frame,axle);
    drum(knee,id+"Knee cap",{s*.363f,0,0},.187f,.153f,.079f,steel,axle,8);
    auto link=pivot(knee,id+"Knee linkage",zero);
    plate(link,id+"Knee Armor",{0,0,.343f},{.605f,.53f,.39f},trim,.078f,.84f,.82f);
    plate(link,id+"Knee lock",{0,.036f,.533f},{.314f,.092f,.037f},navy);
    auto shin=plate(knee,id+"Shin",{0,-.77f,-.011f},{.644f,1.264f,.775f},shell,.099f,1.19f,1.135f,-.054f);
    plate(shin,id+"Shin ridge",{0,-.038f,.357f},{.313f,1.061f,.189f},trim,.045f,1.32f,.94f);
    plate(shin,id+"Calf",{0,.113f,-.399f},{.572f,.846f,.421f},navy,.072f,1.132f,1,-.063f);
    plate(shin,id+"Calf grille",{0,.094f,-.656f},{.389f,.271f,.062f},frame,.023f);
    for(int k : {-1,1})
        plate(shin,id+"Calf fin "+std::to_string(k),{0,.102f+.059f*k,-.69f},{.286f,.041f,.029f},steel);
    plate(shin,id+"Ankle Guard",{0,-.486f,.021f},{.854f,.34f,.96f},trim,.079f,.86f,.88f);
    plate(shin,id+"Shin badge",{0,.196f,.454f},{.259f,.136f,.054f},navy,.02f);
    plate(shin,id+"Shin reflector",{0,.206f,.484f},{.114f,.048f,.021f},gold);
    plate(shin,id+"Calf outer",{s*.354f,.065f,-.109f},{.152f,.817f,.521f},trim,.059f,1.18f,1.11f,-.076f);
    drum(shin,id+"Calf bolt",{s*.445f,.213f,-.144f},.118f,.1f,.064f,frame,axle,6);
    drum(shin,id+"Calf cap",{s*.474f,.213f,-.144f},.067f,.052f,.044f,steel,axle,6);
    auto ankle=pivot(shin,id+"Ankle Joint",{0,-.78f,.011f});
    drum(ankle,id+"Ankle pin",zero,.194f,.194f,.72f,frame,axle);
    // Ankle origin to tread is 0.30. Keep all upper shells above the tread.
    auto foot=plate(ankle,id+"Foot",{0,-.167f,.19f},{.848f,.18f,1.432f},red,.066f,.96f);
    plate(foot,id+"Sole",{0,-.079f,0},{.844f,.108f,1.434f},rubber,.047f);
    plate(foot,id+"Instep",{0,.185f,.145f},{.772f,.324f,.76f},shell,.069f,.81f,.67f,-.107f);
    plate(foot,id+"Toe",{0,.114f,.521f},{.839f,.181f,.477f},red,.056f,.89f,.69f,-.094f);
    plate(foot,id+"Heel",{0,.14f,-.519f},{.785f,.237f,.368f},red,.062f,.91f);
}
} // namespace

std::unique_ptr<ModelNode> buildRobertModel() {
    auto root = std::make_unique<ModelNode>("Robert Lower Torso",zero,zero,V::Ones(),false);
    auto waist = pivot(root.get(),"Waist Joint",{0,.494f,0});
    auto chest = pivot(waist,"Upper Torso",{0,.755f,0});
    trunk(root.get(),waist,chest);
    for(float s : {-1.f,1.f}) {
        const std::string id = s>0 ? "Left " : "Right ";
        equipment(root.get(),chest,s,id);
        arm(chest,s,id);
        leg(root.get(),s,id);
    }
    return root;
}
