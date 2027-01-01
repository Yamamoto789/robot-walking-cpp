#include "robert.hpp"
#include "Primitives.hpp"
#include <algorithm>
#include <array>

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
    if (node->kit || node->hasGeometry) {
        const Vector3f color = node->color / 255.f;
        auto append = [&](const std::vector<Triangle>& mesh) {
          for (const auto& face : mesh) {
            auto& t = out.emplace_back(face);
            if (!node->kit) t.finish = node->finish;
            for (int k=0; k<3; ++k) {
                t.v[k] = pose * face.v[k];
                t.normal[k] = pose.topLeftCorner<3,3>() * face.normal[k];
                if (!node->kit) t.color[k] = color;
            }
          }
        };
        append(node->mesh);
        if (equipment()) append(node->equipmentMesh);
    }
    for (const auto& child : node->children) collectRobertMeshes(child.get(), pose, out);
}

namespace {
using V = Vector3f;
using Node = ModelNode*;
const V zero(0,0,0);
struct Coat { V rgb; Finish type = Finish::Paint; };
const Coat shell{{236,236,232}}, trim{{188,191,192}}, navy{{26,34,51}},
           red{{204,43,38}}, gold{{255,188,49}}, ochre{{157,91,20}},
           frame{{46,49,56},Finish::Frame}, steel{{95,100,108},Finish::Metal},
           rubber{{19,20,24},Finish::Rubber}, lens{{27,152,96},Finish::Sensor};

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

// Build a rigid shell around the pivot, preserving its own local coordinate
// system for badges or joint mounts. The bounds never rescale children.
using Section = ArmorSection;
Node loft(Node p, const std::string& name, V at, Coat coat,
          std::initializer_list<Section> rings, V rotation=zero) {
    auto mesh=armorLoft(rings);
    Eigen::AlignedBox3f bounds;
    for (const auto& face:mesh)
        for (const auto& v:face.v) bounds.extend(v.head<3>());
    auto node=p->addChild("Robert "+name,at,bounds.sizes(),rotation,true,coat.rgb);
    node->mesh=std::move(mesh);
    node->finish=coat.type;
    return node;
}

// A convex, beveled outline in the local XY plane. Mirror the outline
// before winding it so both sides work with the same back-face culling.
using XY = Eigen::Vector2f;
Node panel(Node p, const std::string& name, V at, float side, Coat coat,
           float depth, std::initializer_list<XY> outline, V rotation=zero) {
    std::vector<XY> points(outline);
    XY center=XY::Zero();
    float area=0;
    for(auto& v:points) { v.x()*=side; center+=v; }
    center/=float(points.size());
    for(size_t i=0;i<points.size();++i) {
        const auto& a=points[i];
        const auto& b=points[(i+1)%points.size()];
        area+=a.x()*b.y()-a.y()*b.x();
    }
    if(area<0) std::reverse(points.begin(),points.end());
    auto part=p->addChild("Robert "+name,at,V::Ones(),rotation,true,coat.rgb);
    part->finish=coat.type;
    Eigen::AlignedBox3f bounds;
    auto vertex=[&](size_t i,int layer)->V {
        const XY a=points[i%points.size()];
        const XY q=layer==2 ? a+.073f*(center-a) : a;
        return {q.x(),q.y(),layer==0 ? -depth : layer==1 ? -std::min(depth*.28f,.018f) : 0.f};
    };
    auto face=[&](V a,V b,V c) {
        auto& t=part->mesh.emplace_back();
        const V normal=(b-a).cross(c-a).normalized();
        int j=0;
        for(const V& v:{a,b,c}) {
            bounds.extend(v);
            t.setVertex(j,{v.x(),v.y(),v.z(),1});
            t.setNormal(j,normal);
            t.setColor(j++,255,255,255);
        }
    };
    for(size_t i=0;i<points.size();++i) {
        for(int k=0;k<2;++k) {
            const V a=vertex(i,k), b=vertex(i+1,k), c=vertex(i+1,k+1), d=vertex(i,k+1);
            face(a,b,c); face(a,c,d);
        }
        if(i>0 && i+1<points.size()) {
            face(vertex(0,2),vertex(i,2),vertex(i+1,2));
            face(vertex(0,0),vertex(i+1,0),vertex(i,0));
        }
    }
    part->scale=bounds.sizes();
    return part;
}

void quad(Node node,V a,V b,V c,V d) {
    auto triangle=[node](V a,V b,V c) {
        auto& t=node->mesh.emplace_back();
        const V n=(b-a).cross(c-a).normalized();
        int k=0;
        for(const V& v:{a,b,c}) {
            t.setVertex(k,{v.x(),v.y(),v.z(),1});
            t.setNormal(k,n);
            t.setColor(k++,255,255,255);
        }
    };
    triangle(a,b,c);
    triangle(a,c,d);
}

// Close the perimeter and back of a grid of quads. In a vent row,
// recess only the inner columns. A split at column zero carries the
// face's central fold through both vents without a wall down the middle.
template<class Row, size_t N, class Point, class Vent>
void ventedPanel(Node body,const Row (&rows)[N],Point point,V back,V inset,
                 bool folded,Vent makeVent) {
    Eigen::AlignedBox3f bounds;
    for(size_t i=0;i+1<N;++i) {
        Node slot=makeVent(i);
        if(slot) slot->finish=rubber.type;
        for(int j=-2;j<2;) {
            const int next=(!folded && j==-1) ? 1 : j+1;
            const V a=point(rows[i],j), b=point(rows[i],next);
            const V d=point(rows[i+1],j), c=point(rows[i+1],next);
            for(const auto& v:{a,b,c,d}) {
                bounds.extend(v);
                bounds.extend(v+back);
            }
            if(slot && j>=-1 && next<=1) {
                Node walls=folded ? slot : body;
                quad(slot,a+inset,b+inset,c+inset,d+inset);
                quad(walls,a,b,b+inset,a+inset);
                quad(walls,d,d+inset,c+inset,c);
                if(j==-1) quad(walls,a,a+inset,d+inset,d);
                if(next==1) quad(walls,b,c,c+inset,b+inset);
            } else quad(body,a,b,c,d);
            quad(body,b+back,a+back,d+back,c+back);
            if(j==-2) quad(body,a,d,d+back,a+back);
            if(next==2) quad(body,b,b+back,c+back,c);
            if(i==0) quad(body,a,a+back,b+back,b);
            if(i+2==N) quad(body,d,c,c+back,d+back);
            j=next;
        }
    }
    body->scale=bounds.sizes();
}

// Rounded rectangular sections preserve the flat attachment surfaces. Use
// analytic quarter-circle tangents on the corners, then tilt each normal
// along the height profile. The end caps keep their own flat normals.
void shellLoft(Node head,const std::string& id,std::initializer_list<Section> profile) {
    auto node=head->addChild("Robert "+id,zero,V::Ones(),zero,true,shell.rgb);
    constexpr int steps=5, count=4*(steps+1);
    struct Sample { V p, n; };
    using Ring=std::array<Sample,count>;
    std::vector<Ring> rings;
    Eigen::AlignedBox3f bounds;
    for(const auto& r:profile) {
        auto& ring=rings.emplace_back();
        for(int i=0;i<count;++i) {
            const int corner=i/(steps+1);
            const float a=(corner+float(i%(steps+1))/steps)*float(MY_PI*.5);
            const V outward(std::sin(a),0,std::cos(a));
            const V center(r.x+(corner<2 ? 1:-1)*(.5f*r.width-r.cut),r.y,
                           r.z+((corner==0 || corner==3) ? 1:-1)*(.5f*r.depth-r.cut));
            ring[i]={center+r.cut*outward,outward};
            bounds.extend(ring[i].p);
        }
    }
    node->scale=bounds.sizes();
    for(size_t k=0;k<rings.size();++k) {
        for(int j=0;j<count;++j) {
            auto& n=rings[k][j].n;
            const V up=rings[std::min(k+1,rings.size()-1)][j].p-rings[k?k-1:k][j].p;
            n.y()=-n.dot(up)/up.y();
            n.normalize();
        }
    }
    auto emit=[node](Sample a,Sample b,Sample c) {
        auto& t=node->mesh.emplace_back();
        int i=0;
        for(const auto& v:{a,b,c}) {
            t.setVertex(i,{v.p.x(),v.p.y(),v.p.z(),1});
            t.setNormal(i,v.n);
            t.setColor(i++,255,255,255);
        }
    };
    for(int i=0;i<count;++i) {
        const int j=(i+1)%count;
        for(size_t k=1;k<rings.size();++k) {
            const auto& lo=rings[k-1];
            const auto& hi=rings[k];
            emit(lo[i],lo[j],hi[j]);
            emit(lo[i],hi[j],hi[i]);
        }
        for(bool top:{false,true}) {
            const auto& ring=top ? rings.back() : rings.front();
            const auto& r=top ? *(profile.end()-1) : *profile.begin();
            const V n(0,top?1.f:-1.f,0);
            emit({{r.x,r.y,r.z},n},{ring[top?i:j].p,n},{ring[top?j:i].p,n});
        }
    }
}

// Wrap the face plate around a central ridge. Columns at the inner third
// split the two shallow vents from the cheeks. Recess the dark liner behind
// the cutouts so that its edge disappears naturally at oblique angles.
void facePlate(Node head) {
    auto mask=head->addChild("Robert Mask",zero,V::Ones(),zero,true,shell.rgb);
    // The narrow bridge projects beyond the cheek planes. Let the
    // fold recede as it approaches the red chin, keeping both slots open.
    struct Row { float y, halfWidth, rise, setback; };
    constexpr Row rows[]={
        {-.27f,.053f,.006f,.03f},
        {-.248f,.078f,.003f,.01f},
        {-.213f,.092f,0,0},
        {-.128f,.108f,.012f,0},
        {-.117f,.109f,.012f,0},
        {-.086f,.114f,.013f,0},
        {-.075f,.115f,.013f,0},
        {-.055f,.118f,.019f,0},
        {-.038f,.119f,.022f,.037f}
    };
    auto point=[](const Row& r,int col)->V {
        const float x=std::abs(col)==2 ? r.halfWidth : .031f*std::abs(col);
        const float y=r.y+(col==0 ? r.rise : 0);
        return {col<0 ? -x : x,y,.422f+.26f*y-.785f*x-r.setback};
    };
    ventedPanel(mask,rows,point,{0,0,-.072f},{0,0,-.015f},true,[head](size_t i)->Node {
        if(i!=3 && i!=5) return nullptr;
        return head->addChild("Robert Mask vent "+std::to_string((i-1)/2),zero,
                              {.062f,.024f,.046f},zero,true,rubber.rgb);
    });
}

// Mold three openings into one sloped cheek panel. The midsection
// jogs inwards and the bottom port extends down towards the jaw.
void intakes(Node head,const std::string& id,float s) {
    auto rim=pivot(head,id+"Vent rim",{s*.235f,-.065f,.167f},{-4,35*s,s*2});
    loft(rim,id+"Intake block",zero,shell,{
        {-.179f,.102f,.163f,.024f,-.012f},{-.115f,.115f,.158f,.024f,-.017f},
        {.103f,.115f,.158f,.02f,-.017f},{.157f,.084f,.15f,.018f,-.01f}});
    auto grille=rim->addChild("Robert "+id+"Grille",zero,V::Ones(),zero,true,shell.rgb);
    struct Row { float y, x, width, depth; };
    constexpr Row rows[]={
        {-.16f,0,.019f,.071f},{-.106f,0,.021f,.089f},
        {-.019f,0,.023f,.096f},{.002f,0,.022f,.096f},
        {.043f,.012f,.022f,.091f},{.062f,.012f,.022f,.089f},
        {.102f,.012f,.023f,.087f},{.14f,0,.021f,.071f}
    };
    auto point=[s](const Row& r,int col) -> V {
        const bool outer=std::abs(col)==2;
        return {outer ? col*.025f : s*r.x+col*r.width,r.y,r.depth-(outer?.007f:0)};
    };
    ventedPanel(grille,rows,point,{0,0,-.039f},{0,0,-.017f},false,[&](size_t i)->Node {
        if(i%2==0) return nullptr;
        return rim->addChild("Robert "+id+"Cheek vent "+std::to_string((5-i)/2),
                             zero,{.046f,rows[i+1].y-rows[i].y,.017f},zero,true,rubber.rgb);
    });
}

// One continuous slot under the brow. The side plates form the lower
// boundary of the sockets, leaving only a thin black reveal around the eyes.
void helmet(Node chest) {
    auto neck=pivot(chest,"Neck Joint",{0,.473f,0});
    drum(neck,"Neck ring",zero,.19f,.173f,.255f,frame);
    auto head=pivot(neck,"Head",{0,.385f,.026f},{3.f,0,0});
    const V radius(.292f,.316f,.321f);
    auto dome=head->addChild("Robert Helmet",{0,.007f,-.043f},2*radius,zero,true,shell.rgb);
    dome->mesh=createUnitSphere(scalingMatrix(radius),shell.rgb,22,44);
    shellLoft(head,"Nape",{
        {-.278f,.463f,.322f,.114f,-.162f},{-.263f,.51f,.364f,.135f,-.159f},
        {-.231f,.548f,.408f,.156f,-.151f},{-.076f,.565f,.421f,.173f,-.147f},
        {.049f,.551f,.418f,.177f,-.144f},{.11f,.51f,.389f,.169f,-.142f},
        {.144f,.444f,.347f,.156f,-.141f}});
    loft(head,"Dorsal crest",zero,shell,{
        {.144f,.167f,.53f,.028f,.006f},{.31f,.154f,.5f,.017f,.041f},
        {.401f,.126f,.361f,.012f,.115f},{.412f,.106f,.319f,.01f,.111f}});
    plate(head,"Camera well",{0,.321f,.294f},{.105f,.143f,.026f},rubber,.007f,.813f,1,.001f);
    plate(head,"Camera glass",{0,.328f,.309f},{.077f,.109f,.009f},{{11,55,37}},.004f,.821f);
    plate(head,"Rear sensor",{0,.066f,-.357f},{.166f,.079f,.048f},frame,.012f);
    plate(head,"Rear beacon",{0,.066f,-.386f},{.106f,.035f,.012f},lens);
    loft(head,"Face Frame",zero,rubber,{
        {-.049f,.245f,.155f,.038f,.234f},{-.018f,.356f,.15f,.032f,.238f},
        {.034f,.363f,.157f,.032f,.241f},{.072f,.322f,.124f,.026f,.216f}});
    loft(head,"Visor housing",zero,shell,{
        {.056f,.395f,.155f,.04f,.222f},{.115f,.437f,.154f,.053f,.211f},
        {.204f,.317f,.159f,.062f,.175f}});
    facePlate(head);
    loft(head,"Chin",zero,red,{
        {-.296f,.035f,.072f,.016f,.341f},{-.269f,.08f,.12f,.031f,.342f},
        {-.221f,.065f,.107f,.03f,.35f},{-.169f,.015f,.068f,.006f,.357f}});
    for(float s:{-1.f,1.f}) {
        const std::string id=s>0 ? "Left " : "Right ";
        // Reflective optical glass sits behind the brow instead of lighting
        // the entire eye aperture with a uniform emissive polygon.
        auto eye=panel(head,id+"Optic",{0,0,.343f},s,{{17,95,61},Finish::Metal},.03f,
              {{.025f,.027f},{.136f,.034f},{.132f,.008f},{.099f,-.006f},{.054f,.001f}},
              {0,7*s,0});
        // Round the optical cover's normals so a small highlight tracks
        // the viewing direction across the dark green lens.
        for(auto& t:eye->mesh) for(int i=0;i<3;++i) {
            auto& n=t.normal[i];
            if(n.z()>.95f)
                n=V((t.v[i].x()-s*.09f)*5.5f,(t.v[i].y()-.006f)*14.f,1).normalized();
        }
        panel(head,id+"Brow",{0,0,.400f},s,shell,.14f,
              {{-.001f,.031f},{.198f,.049f},{.213f,.064f},{.148f,.123f},{0,.163f}},
              {0,21*s,0});
        shellLoft(head,id+"Cheek",{
            {-.274f,.076f,.277f,.028f,.141f,s*.17f},
            {-.265f,.104f,.321f,.027f,.14f,s*.174f},
            {-.245f,.115f,.343f,.024f,.138f,s*.175f},
            {-.112f,.12f,.361f,.021f,.144f,s*.178f},
            {-.052f,.123f,.371f,.021f,.145f,s*.18f},
            {-.038f,.119f,.368f,.02f,.144f,s*.186f},
            {-.011f,.095f,.355f,.021f,.138f,s*.202f},
            {.034f,.08f,.332f,.021f,.13f,s*.211f},
            {.102f,.068f,.254f,.023f,.101f,s*.223f},
            {.122f,.04f,.222f,.014f,.097f,s*.223f}});
        shellLoft(head,id+"Ear",{
            {-.264f,.088f,.326f,.038f,-.054f,s*.262f},
            {-.254f,.118f,.375f,.052f,-.052f,s*.261f},
            {-.223f,.141f,.391f,.066f,-.051f,s*.26f},
            {-.098f,.145f,.395f,.069f,-.047f,s*.257f},
            {.028f,.14f,.373f,.066f,-.046f,s*.25f},
            {.077f,.131f,.326f,.061f,-.044f,s*.241f},
            {.105f,.108f,.276f,.05f,-.042f,s*.231f},
            {.116f,.079f,.225f,.036f,-.041f,s*.223f}});
        intakes(head,id,s);
        plate(head,id+"Ear slit",{s*.329f,-.077f,-.008f},{.014f,.062f,.049f},steel,.004f);
        plate(head,id+"Antenna",{s*.291f,.284f,.374f},{.09f,.609f,.09f},gold,
              .024f,.036f,.045f,.043f,{0,0,-s*60});
    }
    loft(head,"Forehead clasp",zero,red,{
        {.038f,.025f,.079f,.011f,.408f},{.099f,.139f,.144f,.049f,.409f},
        {.164f,.15f,.162f,.057f,.402f},{.241f,.106f,.135f,.033f,.345f}});
}

// The center block stands farther forward than the radiators. Its red
// hatch follows the change in slope at the lower edge of the chest.
void trunk(Node pelvis, Node waist, Node chest, Node pack) {
    plate(pelvis,"Hip housing",zero,{1.27f,.628f,.704f},frame,.094f);
    plate(pelvis,"Belt",{0,.275f,.03f},{1.17f,.177f,.791f},navy,.045f,.88f);
    loft(pelvis,"Codpiece Frame",zero,shell,{
        {-.535f,.254f,.355f,.049f,.407f},{-.321f,.374f,.412f,.051f,.494f},
        {.238f,.343f,.309f,.041f,.534f},{.334f,.293f,.25f,.031f,.505f}});
    plate(pelvis,"Codpiece Core",{0,.027f,.684f},{.291f,.502f,.087f},shell,.028f,1.02f);
    plate(pelvis,"Belt lock",{0,.107f,.733f},{.045f,.118f,.026f},steel,.009f,1.12f);
    drum(waist,"Waist bearing",{0,.054f,0},.418f,.461f,.276f,rubber);
    plate(waist,"Abdomen",{0,.113f,0},{.964f,.276f,.759f},frame,.058f,1.057f);
    loft(chest,"Breastplate",zero,navy,{
        {-.446f,1.148f,.764f,.132f},{-.362f,1.362f,.924f,.137f},
        {-.128f,1.499f,1.027f,.107f},{.241f,1.498f,1.081f,.084f,.014f},
        {.405f,1.28f,.832f,.121f,-.051f}});
    loft(chest,"Bridge",zero,navy,{
        {-.581f,.36f,.304f,.042f,.377f},{-.155f,.505f,.42f,.045f,.544f},
        {.291f,.522f,.426f,.036f,.568f},{.38f,.481f,.386f,.038f,.577f}});
    loft(chest,"Hatch",zero,red,{
        {-.555f,.219f,.142f,.03f,.533f},{-.178f,.258f,.102f,.029f,.769f},
        {.196f,.248f,.091f,.019f,.788f},{.216f,.215f,.079f,.014f,.786f}});
    plate(chest,"Collar",{0,.435f,-.035f},{.656f,.126f,.692f},gold,.044f,.96f,.89f);
    plate(pelvis,"Rear buckle",{0,-.054f,-.638f},{.416f,.708f,.286f},shell,.056f,.807f,.908f,.074f);
    plate(pack,"Pack spine",{0,.018f,-.63f},{.864f,.923f,.596f},frame,.083f);
    plate(pack,"Pack latch",{0,.18f,-1.012f},{.271f,.243f,.094f},frame,.039f);
    plate(pack,"Pack cover",{0,.171f,-.926f},{.486f,.482f,.17f},rubber,.049f,.784f);
    helmet(chest);
}

void equipment(Node pelvis, Node chest, Node pack, float s, const std::string& id) {
    plate(chest,id+"Collar lip",{s*.275f,.49f,-.009f},{.086f,.121f,.564f},
          gold,.019f,1,1,0,{-10,0,-s*14});
    plate(chest,id+"Chest skirt",{s*.472f,-.253f,.426f},{.332f,.303f,.182f},navy,.041f,1.19f,.94f,.045f);
    auto radiator=plate(chest,id+"Intake",{s*.483f,.062f,.571f},{.406f,.314f,.165f},gold,.041f,
                        .986f,.96f,0,{0,s*8,0});
    plate(radiator,id+"Air duct",{0,0,.086f},{.34f,.19f,.024f},{{77,43,18}},.012f);
    for (int k:{-1,1})
        plate(radiator,id+"Louver "+std::to_string(k),{0,k*.054f,.105f},{.354f,.039f,.051f},
              gold,.009f,1,1,0,{-14,0,0});
    plate(chest,id+"Sensor socket",{s*.553f,.342f,.367f},{.146f,.112f,.168f},frame,.018f);
    plate(chest,id+"Chest sensor",{s*.553f,.409f,.385f},{.092f,.151f,.108f},{{54,132,94}},.015f,.885f);
    plate(chest,id+"Sensor glint",{s*.575f,.427f,.442f},{.014f,.093f,.008f},{{148,244,176},Finish::Sensor});

    // Rear view shows two upright pylons and two stacked exhausts on each side.
    loft(pack,id+"Pack pod",zero,frame,{
        {-.626f,.247f,.504f,.067f,-.687f,s*.337f},{-.346f,.39f,.637f,.051f,-.781f,s*.348f},
        {.106f,.452f,.58f,.067f,-.714f,s*.378f},{.443f,.391f,.428f,.056f,-.653f,s*.433f},
        {.604f,.263f,.28f,.058f,-.628f,s*.456f}});
    loft(pack,id+"Pylon",zero,frame,{
        {.312f,.285f,.331f,.052f,-.682f,s*.479f},{.644f,.217f,.276f,.024f,-.701f,s*.488f},
        {1.297f,.137f,.221f,.02f,-.763f,s*.482f},{1.342f,.128f,.214f,.018f,-.766f,s*.482f}});
    plate(pack,id+"Pylon plate",{s*.451f,.498f,-.891f},{.283f,.267f,.152f},frame,.049f,.86f);
    drum(pack,id+"Pylon hinge",{s*.461f,.447f,-.966f},.068f,.057f,.054f,rubber,{-90,0,0},8);
    plate(pack,id+"Pylon port",{s*.484f,.953f,-.601f},{.069f,.122f,.071f},rubber,.007f);
    for (int j=0;j<4;++j)
        plate(pack,id+"Pylon slit "+std::to_string(j),{s*.482f,1.117f+.054f*j,-.872f-.004f*j},
              {.094f,.028f,.036f},rubber);
    for(int j=0;j<2;++j) {
        const auto tag=id+"Exhaust "+std::to_string(j);
        auto nozzle=pack->addChild("Robert "+tag,{s*(.328f-.047f*j),-.056f-.344f*j,-1.084f+.084f*j},
                                    {.343f,.361f,.343f},{-117,0,s*6},true,steel.rgb);
        nozzle->mesh=turbineBell(.171f,.361f,.173f);
        nozzle->finish=steel.type;
        drum(nozzle,tag+" throat",{0,.041f,0},.115f,.107f,.077f,rubber);
    }

    // Keep the skirt's rear plane flat for the moving thigh. The outer
    // armor is offset independently so the belt stays narrow.
    auto flank=plate(pelvis,id+"Waist Armor",{s*.828f,-.086f,0},{.224f,.893f,.666f},shell,
                     .047f,.784f,.76f,0,{0,0,s*24});
    plate(flank,id+"Waist Cap",{s*.105f,.141f,0},{.09f,.434f,.484f},shell,.031f);
    plate(flank,id+"Waist Vernier Housing",{s*.119f,-.217f,0},{.058f,.161f,.293f},trim,.013f);
    auto hinge=pivot(pelvis,id+"Skirt Hinge",{s*.445f,.314f,.51f},{-10,0,0});
    auto skirt=loft(hinge,id+"Front Skirt",{0,-.506f,0},shell,{
        {-.496f,.403f,.153f,.044f,0,s*.09f},{-.374f,.561f,.161f,.043f,0,s*.124f},
        {.283f,.534f,.161f,.039f,0,s*.017f},{.496f,.405f,.149f,.034f,0,-s*.043f}}, {0,0,s*12});
    panel(skirt,id+"Upper skirt", {0,0,.126f},s,shell,.067f,
          {{-.202f,.452f},{.162f,.452f},{.266f,.174f},{-.168f,-.031f}});
    plate(skirt,id+"Skirt notch",{s*.067f,.379f,.127f},{.029f,.061f,.017f},frame,.005f);
    auto slot=plate(skirt,id+"Skirt vent",{s*-.152f,.104f,.146f},{.131f,.453f,.136f},trim,
                    .012f,1,1,0,{0,0,-s*6});
    plate(slot,id+"Skirt recess",{0,0,.074f},{.079f,.398f,.021f},frame);
    plate(slot,id+"Vent divider",{0,-.031f,.092f},{.105f,.036f,.04f},shell);
    for(int k=0;k<2;++k)
        plate(skirt,id+"Skirt catch "+std::to_string(k),{s*(.116f+.126f*k),-.366f,.083f},
              {.035f,.099f,.034f},trim,.008f,1,1,0,{0,0,s*14});
    plate(pelvis,id+"Rear Skirt",{s*.367f,-.129f,-.494f},{.731f,.909f,.208f},shell,.078f,.878f,1,0,{12,0,0});
    plate(pelvis,id+"Rear lip",{s*.417f,-.171f,-.596f},{.565f,.035f,.071f},trim,.01f);
    plate(pelvis,id+"Rear catch",{s*.453f,-.397f,-.663f},{.027f,.127f,.062f},steel);
}

// Split the high shoulder shell into overlapping faces. The shoulder
// axle swings freely under an independently driven upper bearing.
void arm(Node chest, float s, const std::string& id) {
    const V axle(0,0,-s*90);
    auto shoulder=pivot(chest,id+"Shoulder Joint",{s*1.12f,.31f,0},{0,0,s*13});
    drum(shoulder,id+"Shoulder axle",{-s*.167f,0,0},.237f,.237f,.722f,frame,axle);
    auto pad=pivot(chest,id+"Pauldron pivot",shoulder->position);
    loft(pad,id+"Shoulder Armor",zero,shell,{
        {-.229f,.526f,.627f,.078f,0,s*.052f},{-.028f,.681f,.737f,.094f,0,s*.105f},
        {.312f,.846f,.785f,.103f,0,s*.157f},{.456f,.627f,.684f,.079f,0,s*.154f},
        {.524f,.414f,.422f,.049f,0,s*.139f}});
    loft(pad,id+"Shoulder ridge",zero,shell,{
        {.203f,.349f,.81f,.068f,0,-s*.131f},{.526f,.187f,.634f,.054f,0,-s*.154f},
        {.555f,.145f,.522f,.034f,0,-s*.157f}});
    for(float d:{1.f,-1.f}) {
        panel(pad,id+(d>0?"Shoulder face":"Shoulder back"),{0,0,.454f*d},s*d,shell,.171f,
              {{-.289f,.204f},{.086f,.321f},{.349f,.386f},{.554f,.241f},
               {.327f,-.133f},{-.206f,-.235f}}, {0,d>0 ? 0.f:180.f,0});
    }
    plate(pad,id+"Shoulder flange",{s*.274f,.41f,0},{.362f,.129f,.659f},shell,
          .028f,.866f,.918f,0,{0,0,-s*9});
    plate(pad,id+"Upper arm shield",{s*.386f,-.079f,0},{.112f,.556f,.461f},navy,.033f,
          1.3f,1.21f,0,{0,0,-s*13});
    auto duct=plate(pad,id+"Shoulder vent",{s*.525f,.224f,0},{.056f,.222f,.433f},gold,
                    .024f,1,1,0,{0,0,-s*24});
    for(int i=-1;i<2;++i)
        plate(duct,id+"Grille "+std::to_string(i),{s*.03f,i*.048f,0},{.024f,.018f,.309f},ochre);
    plate(shoulder,id+"Upper Arm",{0,-.286f,0},{.381f,.591f,.405f},shell,.045f,1.033f);
    plate(shoulder,id+"Arm cuff",{0,-.471f,-.205f},{.284f,.145f,.059f},trim,.022f);
    plate(shoulder,id+"Arm inset",{0,-.522f,.204f},{.312f,.024f,.017f},trim);
    auto elbow=pivot(shoulder,id+"Elbow Joint",{0,-.743f,0},{-13,0,-s*3});
    plate(elbow,id+"Elbow link",zero,{.292f,.514f,.311f},frame,.052f);
    for(int k:{-1,1}) {
        drum(elbow,id+"Elbow pin "+std::to_string(k),{0,k*.115f,0},.126f,.126f,.34f,rubber,axle);
        plate(elbow,id+"Elbow rib "+std::to_string(k),{0,k*.104f,.132f},{.281f,.064f,.082f},steel,.013f);
    }
    auto cuff=loft(elbow,id+"Forearm",{0,-.556f,0},shell,{
        {-.404f,.364f,.439f,.046f},{-.296f,.469f,.533f,.065f},
        {.169f,.476f,.579f,.068f},{.356f,.379f,.421f,.034f}});
    plate(cuff,id+"Gauntlet seam",{0,-.121f,0},{.477f,.029f,.562f},trim,.056f);
    plate(cuff,id+"Forearm hatch",{0,-.237f,.259f},{.292f,.214f,.063f},shell,.021f);
    auto brace=plate(cuff,id+"Bracer",{s*.207f,.089f,0},{.128f,.696f,.491f},shell,.035f,.831f,.793f);
    plate(brace,id+"Bracer rib",{s*.064f,.075f,0},{.029f,.257f,.074f},trim,.012f);
    plate(cuff,id+"Rear slide",{0,.144f,-.268f},{.243f,.653f,.158f},shell,.023f);
    plate(cuff,id+"Slide lock",{0,.012f,-.353f},{.152f,.33f,.031f},frame,.013f);
    drum(cuff,id+"Arm socket",{0,-.231f,-.275f},.095f,.095f,.059f,rubber,{-90,0,0});
    auto wrist=pivot(elbow,id+"Wrist Joint",{0,-.957f,0},{0,-s*13,0});
    drum(wrist,id+"Cuff",zero,.138f,.159f,.161f,steel);
    auto hand=plate(wrist,id+"Palm",{0,-.216f,0},{.279f,.31f,.323f},frame,.051f);
    plate(hand,id+"Knuckle plate",{s*.136f,.005f,0},{.113f,.322f,.384f},shell,.044f);
    for(int k=0;k<4;++k) {
        const auto name=id+"Finger "+std::to_string(k);
        auto finger=plate(hand,name,{s*(.053f-.007f*k),-.136f+.008f*k,.135f-.093f*k},
                          {.17f,.147f,.087f},rubber,.019f,1,1,0,{0,0,-s*17});
        plate(finger,name+" tip",{-s*.122f,.024f,0},{.123f,.139f,.085f},frame,
              .016f,1,1,0,{0,0,-s*27});
    }
    plate(hand,id+"Thumb",{-s*.122f,.021f,.15f},{.136f,.213f,.123f},
          frame,.036f,.87f,1,.038f,{-21,0,-s*24});
}

// The controller measures these two links from the actual joint offsets.
// A shorter thigh and long shin put the knee just below the skirt opening.
void leg(Node pelvis, float s, const std::string& id) {
    const V axle(0,0,-s*90);
    auto hip=pivot(pelvis,id+"Hip Joint",{s*.532f,.602f,0},{0,0,s*hipSpread});
    drum(hip,id+"Hip bearing",zero,.247f,.247f,.48f,frame,axle);
    auto thigh=loft(hip,id+"Thigh",{0,-.68f,0},shell,{
        {-.53f,.468f,.442f,.068f},{-.382f,.599f,.617f,.101f},
        {.238f,.643f,.648f,.089f},{.506f,.502f,.542f,.093f}});
    plate(thigh,id+"Outer thigh tab",{s*.216f,-.105f,.292f},{.041f,.087f,.052f},trim,.012f);
    plate(thigh,id+"Thigh guard",{0,.051f,.322f},{.246f,.023f,.023f},trim,.008f);
    plate(thigh,id+"Thigh inset",{s*.289f,-.039f,-.069f},{.079f,.498f,.289f},shell,.029f,.859f);
    plate(thigh,id+"Thigh cuff",{0,-.428f,.277f},{.256f,.354f,.114f},frame,.029f,.967f);
    plate(thigh,id+"Thigh piston",{0,-.445f,.334f},{.174f,.285f,.046f},steel,.013f);
    auto knee=pivot(thigh,id+"Knee Joint",{0,-.682f,0});
    drum(knee,id+"Knee axle",zero,.216f,.216f,.512f,frame,axle);
    drum(knee,id+"Knee pin",{s*.259f,0,0},.119f,.099f,.032f,rubber,axle,8);
    auto link=pivot(knee,id+"Knee linkage",zero);
    // Paired tines leave a narrow channel over the black shin actuator.
    loft(link,id+"Knee Armor",zero,shell,{
        {-.422f,.355f,.282f,.043f,.295f},{-.214f,.448f,.291f,.052f,.292f},
        {.108f,.303f,.239f,.039f,.235f},{.251f,.256f,.138f,.028f,.23f}});
    plate(link,id+"Knee inset",{0,-.23f,.432f},{.137f,.113f,.038f},trim,.018f,1.22f);
    plate(link,id+"Knee latch",{0,-.215f,.448f},{.104f,.065f,.026f},shell,.009f,1.13f);
    for(float d:{1.f,-1.f})
        loft(link,id+(d>0?"Outer tine":"Inner tine"),zero,shell,{
            {-.81f,.063f,.127f,.026f,.269f,d*.112f},{-.636f,.088f,.206f,.034f,.292f,d*.123f},
            {-.359f,.119f,.217f,.03f,.319f,d*.143f}});
    auto shin=loft(knee,id+"Shin",{0,-1.09f,0},shell,{
        {-.825f,.745f,.745f,.139f,.032f},{-.711f,.744f,.715f,.126f,.038f},
        {-.379f,.548f,.536f,.118f,-.011f},{.135f,.506f,.549f,.098f,-.024f},
        {.559f,.578f,.634f,.092f,-.06f},{.801f,.431f,.456f,.081f,-.035f}});
    plate(shin,id+"Knee socket",{0,.865f,0},{.409f,.404f,.453f},frame,.073f);
    plate(shin,id+"Shin channel",{0,.464f,.251f},{.158f,.885f,.162f},rubber,.022f);
    plate(shin,id+"Shin actuator",{0,.457f,.317f},{.094f,.545f,.061f},frame,.017f);
    // Segmented calf fairings bulge to the outside and expose a yellow
    // radiator on the lower rear slope. The rear strut remains visible.
    for(float d:{s,-s}) {
        const auto tag=id+(d==s?"Calf outer":"Calf inner");
        auto lobe=loft(shin,tag,zero,shell,{
            {.011f,.148f,.434f,.065f,-.103f,d*.299f},{.168f,.218f,.668f,.081f,-.112f,d*.335f},
            {.344f,.252f,.789f,.107f,-.149f,d*.342f},{.648f,.19f,.674f,.076f,-.104f,d*.312f},
            {.787f,.098f,.462f,.035f,-.09f,d*.25f}});
        plate(lobe,tag+" cover",{d*.408f,.447f,-.137f},{.095f,.376f,.502f},shell,.043f,.65f,.704f,0,{0,0,d*9});
        plate(lobe,tag+" seam",{d*.467f,.367f,-.129f},{.025f,.021f,.334f},trim);
        auto grille=plate(lobe,tag+" rim",{d*.381f,.17f,-.275f},{.143f,.343f,.243f},
                          trim,.036f,1,1.117f,-.038f,{0,0,-d*15});
        plate(grille,tag+" vent",{d*.068f,0,0},{.041f,.239f,.161f},gold,.012f,1,1.18f,-.024f);
        plate(grille,tag+" shadow",{d*.087f,.068f,-.004f},{.015f,.05f,.113f},ochre);
        drum(shin,tag+" cable",{d*.134f,.721f,-.256f},.052f,.051f,.539f,rubber,{14,0,0},8);
    }
    loft(shin,id+"Calf spine",zero,shell,{
        {-.581f,.245f,.166f,.037f,-.259f},{-.11f,.396f,.261f,.048f,-.313f},
        {.195f,.429f,.323f,.058f,-.378f},{.349f,.318f,.231f,.046f,-.312f}});
    plate(shin,id+"Calf latch",{0,.063f,-.491f},{.275f,.116f,.066f},trim,.017f);
    plate(shin,id+"Achilles",{0,-.738f,-.276f},{.287f,.69f,.242f},frame,.046f);

    // A flared lower rim and a separate band over the foot form two
    // overlapping layers. The band follows the ankle through toe-off.
    loft(shin,id+"Ankle Guard",zero,shell,{
        {-.856f,.771f,.806f,.141f,.035f},{-.769f,.761f,.782f,.127f,.041f},
        {-.526f,.635f,.665f,.124f,.039f},{-.465f,.611f,.605f,.114f,.023f}});
    plate(shin,id+"Ankle crest",{0,-.689f,.414f},{.188f,.12f,.052f},trim,.018f,.9f,1,-.029f);
    plate(shin,id+"Ankle seal",{0,-.898f,0},{.609f,.192f,.629f},rubber,.096f);
    plate(shin,id+"Ankle strut",{0,-1.039f,0},{.379f,.369f,.383f},frame,.069f);
    auto ankle=pivot(shin,id+"Ankle Joint",{0,-1.20f,0});
    auto bed=pivot(ankle,id+"Sole bearing",zero,{0,0,-s*hipSpread});
    auto toeAxis=pivot(bed,id+"Toe axis",zero,{0,24*s,0});
    auto foot=loft(toeAxis,id+"Foot",{0,.196f-ankleHeight,.049f},red,{
        {-.149f,.869f,1.094f,.136f},{.057f,.821f,1.029f,.118f},
        {.162f,.76f,.867f,.112f}});
    loft(foot,id+"Sole",zero,rubber,{
        {-.196f,.786f,1.363f,.106f,.199f},{-.139f,.85f,1.435f,.125f,.199f}});
    loft(foot,id+"Toe",zero,red,{
        {-.179f,.917f,.759f,.122f,.698f},{-.153f,.93f,.779f,.134f,.69f},
        {.026f,.794f,.634f,.101f,.632f},{.069f,.716f,.533f,.098f,.595f}});
    for(int k:{-1,1})
        plate(foot,id+(k==1?"Toe tread":"Inner tread"),{k*.189f,-.141f,1.069f},
              {.048f,.077f,.048f},{{117,27,24}},.008f,1,1,-.039f);
    loft(foot,id+"Instep",zero,shell,{
        {.029f,.727f,1.268f,.109f,.286f},{.171f,.659f,1.193f,.097f,.29f},
        {.244f,.597f,.916f,.077f,.184f},{.379f,.528f,.575f,.083f,.087f}});
    plate(foot,id+"Tongue",{0,.312f,.494f},{.294f,.421f,.119f},frame,.022f,1,1,0,{-57,0,0});
    plate(foot,id+"Heel",{0,.096f,-.371f},{.718f,.296f,.321f},shell,.061f,.887f,1,0);
    plate(toeAxis,id+"Ankle saddle",{0,-.139f,.179f},{.539f,.286f,.456f},frame,.067f);
    plate(toeAxis,id+"Ankle band",{0,.013f,.322f},{.82f,.246f,.609f},shell,.074f,.922f,.91f,-.059f);
    drum(toeAxis,id+"Ankle disc",{s*.386f,0,0},.325f,.288f,.193f,trim,axle,8);
    drum(toeAxis,id+"Ankle hub",{s*.481f,0,0},.163f,.137f,.061f,steel,axle,8);
    drum(toeAxis,id+"Ankle bearing",{s*.517f,0,0},.079f,.076f,.022f,frame,axle,8);
}

} // namespace

std::unique_ptr<ModelNode> buildRobertModel() {
    auto root = std::make_unique<ModelNode>("Robert Lower Torso",zero,zero,V::Ones(),false);
    auto pelvis = pivot(root.get(),"Pelvis",{0,1.01f,0});
    auto waist = pivot(root.get(),"Waist Joint",{0,1.32f,0});
    auto chest = pivot(waist,"Upper Torso",{0,.605f,0});
    // Keep pods, pylons and nozzles rigid on a shared suspension.
    auto pack=pivot(chest,"Pack mount",zero);
    trunk(pelvis,waist,chest,pack);
    for(float s : {-1.f,1.f}) {
        const std::string id = s>0 ? "Left " : "Right ";
        equipment(pelvis,chest,pack,s,id);
        arm(chest,s,id);
        leg(root.get(),s,id);
    }
    return root;
}
