#include "Primitives.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>

// Explicit checks instead of assert(), which Release builds remove.
namespace {

using Mesh = std::vector<Triangle>;
using Key = std::array<float, 3>;

int failures = 0;

void check(bool ok, const std::string& name, const std::string& what)
{
    if (ok)
        return;
    ++failures;
    std::cerr << "FAIL " << name << ": " << what << '\n';
}

bool near(double a, double b, double tolerance = 1e-5) { return std::abs(a - b) <= tolerance; }

Eigen::Vector3d point(const Triangle& t, int i) { return t.v[i].head<3>().cast<double>(); }

Eigen::AlignedBox3d bounds(const Mesh& mesh)
{
    Eigen::AlignedBox3d box;
    for (const auto& t : mesh)
        for (int i = 0; i < 3; ++i)
            box.extend(point(t, i));
    return box;
}

double volume(const Mesh& mesh)
{
    double sum = 0.0;
    for (const auto& t : mesh)
        sum += point(t, 0).dot(point(t, 1).cross(point(t, 2))) / 6.0;
    return sum;
}

// Properties every primitive must satisfy, whatever its shape.
void checkSolid(const Mesh& mesh, const std::string& name, bool requireConvex=true)
{
    check(!mesh.empty(), name, "empty mesh");
    if (mesh.empty())
        return;

    const double scale = bounds(mesh).sizes().maxCoeff();
    std::map<std::pair<Key, Key>, int> edges;
    std::set<Key> vertices;
    bool attributes = true, area = true, normals = true, convex = true;

    for (const auto& t : mesh) {
        for (int i = 0; i < 3; ++i) {
            attributes &= t.v[i].allFinite() && t.v[i].w() == 1.f;
            attributes &= t.color[i] == Eigen::Vector3f::Ones();
            const auto& a = t.v[i];
            const auto& b = t.v[(i + 1) % 3];
            vertices.insert({a.x(), a.y(), a.z()});
            ++edges[{{a.x(), a.y(), a.z()}, {b.x(), b.y(), b.z()}}];
        }

        const Eigen::Vector3d cross =
            (point(t, 1) - point(t, 0)).cross(point(t, 2) - point(t, 0));
        const bool solid = cross.norm() > 1e-10 * scale * scale;
        area &= solid;
        if (!solid)
            continue;

        const Eigen::Vector3d normal = t.normal[0].cast<double>();
        normals &= t.normal[0] == t.normal[1] && t.normal[0] == t.normal[2];
        normals &= near(normal.norm(), 1.0) && normal.dot(cross.normalized()) > 0.9999;
        // In a convex solid, nothing lies in front of an outward-facing plane.
        for (const auto& other : mesh)
            for (int i = 0; i < 3; ++i)
                convex &= normal.dot(point(other, i) - point(t, 0)) <= 1e-4 * scale;
    }

    bool closed = true;
    for (const auto& edge : edges) {
        const auto reverse = edges.find({edge.first.second, edge.first.first});
        closed &= edge.second == 1 && reverse != edges.end() && reverse->second == 1;
    }
    const long euler = static_cast<long>(vertices.size()) - static_cast<long>(edges.size() / 2) +
                       static_cast<long>(mesh.size());

    check(attributes, name, "vertices must be finite, white and have w = 1");
    check(area, name, "degenerate triangle");
    check(normals, name, "normals must be flat, unit length and match the winding");
    check(!requireConvex || convex, name, "a face points inward or the solid is not convex");
    check(closed, name, "every edge must be shared by two opposite windings");
    check(euler == 2, name, "surface is not one closed shell");
    check(volume(mesh) > 0.0, name, "volume must be positive");
}

struct BoxCase {
    std::string name;
    Eigen::Vector3f size;
    float bevel, topX, topZ, leanZ;
};

void testBox(const BoxCase& c)
{
    const Mesh mesh = armorBox(c.size, c.bevel, c.topX, c.topZ, c.leanZ);
    checkSolid(mesh, c.name);

    const double w = c.size.x(), h = c.size.y(), d = c.size.z();
    const double tolerance = 1e-5 * std::max({w, h, d, w * c.topX, d * c.topZ});
    const auto box = bounds(mesh);
    check(near(box.min().y(), -0.5 * h, tolerance) && near(box.max().y(), 0.5 * h, tolerance),
          c.name, "height must stay exact");

    // A bevel may only remove material from the sharp shape.
    bool inside = true;
    for (const auto& t : mesh)
        for (int i = 0; i < 3; ++i) {
            const auto p = point(t, i);
            const double s = p.y() / h + 0.5;
            inside &= std::abs(p.x()) <= 0.5 * w * (1.0 + s * (c.topX - 1.0)) + tolerance;
            inside &= std::abs(p.z() - s * c.leanZ) <=
                      0.5 * d * (1.0 + s * (c.topZ - 1.0)) + tolerance;
        }
    check(inside, c.name, "vertex outside the sharp envelope");

    const double tw = w * c.topX, td = d * c.topZ;
    const double sharp = h * (w * d + tw * td + 0.5 * (w * td + tw * d)) / 3.0;
    if (c.bevel == 0.f)
        check(near(volume(mesh), sharp, 1e-4 * sharp), c.name, "wrong volume");
    else
        check(volume(mesh) < sharp * (1.0 + 1e-6), c.name, "bevel must not add volume");
}

void testBoxes()
{
    const BoxCase cases[] = {
        {"cube", {1.f, 1.f, 1.f}, 0.f, 1.f, 1.f, 0.f},
        {"plate", {3.f, 0.1f, 2.f}, 0.02f, 1.f, 1.f, 0.f},
        {"tall", {0.2f, 4.f, 0.3f}, 0.03f, 1.f, 1.f, 0.f},
        {"tiny", {0.02f, 0.05f, 0.01f}, 0.001f, 0.8f, 0.7f, 0.002f},
        {"large", {200.f, 80.f, 150.f}, 6.f, 0.9f, 0.5f, -20.f},
        {"sharp taper", {1.2f, 0.8f, 0.6f}, 0.f, 0.5f, 0.25f, 0.f},
        {"beveled taper", {1.2f, 0.8f, 0.6f}, 0.08f, 0.5f, 0.25f, 0.f},
        {"flared", {0.6f, 0.5f, 0.4f}, 0.05f, 1.8f, 1.4f, 0.1f},
        {"flat steep taper", {2.f, 0.2f, 2.f}, 0.05f, 0.3f, 0.2f, 0.f},
        {"leaning forward", {0.7f, 1.f, 0.5f}, 0.06f, 1.f, 1.f, 0.4f},
        {"leaning back", {0.7f, 1.f, 0.5f}, 0.f, 0.8f, 0.8f, -0.9f},
        {"sharp ridge", {1.f, 0.7f, 0.9f}, 0.f, 1.f, 0.f, 0.45f},
        {"beveled ridge", {1.f, 0.7f, 0.9f}, 0.1f, 0.6f, 0.f, -0.2f},
        {"pyramid", {1.f, 1.5f, 1.f}, 0.f, 0.f, 0.f, 0.f},
        {"beveled pyramid", {1.f, 1.5f, 1.f}, 0.1f, 0.f, 0.f, 0.2f},
        {"oversized bevel", {1.f, 0.4f, 0.8f}, 100.f, 0.7f, 0.9f, 0.f},
        {"negligible bevel", {1.f, 1.f, 1.f}, 1e-7f, 1.f, 1.f, 0.f},
    };
    for (const auto& c : cases)
        testBox(c);

    check(armorBox({1.f, 1.f, 1.f}).size() == 12, "cube", "expected 12 triangles");
    check(armorBox({1.f, 1.f, 1.f}, 0.1f).size() == 60, "beveled cube", "expected 60 triangles");
    check(armorBox({1.f, 1.f, 1.f}, 0.f, 1.f, 0.f).size() == 8, "ridge", "expected 8 triangles");
}

void testBoxShape()
{
    // Straight sides keep the full size, and the bevel cuts the vertical corners in real units.
    const Eigen::Vector3f size(1.2f, 0.8f, 0.6f);
    const Mesh beveled = armorBox(size, 0.1f);
    const auto box = bounds(beveled);
    check(near((box.sizes() - size.cast<double>()).norm(), 0.0) && near(box.center().norm(), 0.0),
          "beveled box", "bounds must equal the requested size");
    double reach = 0.0;
    for (const auto& t : beveled)
        for (int i = 0; i < 3; ++i)
            reach = std::max(reach, std::abs(point(t, i).x()) + std::abs(point(t, i).z()));
    check(near(reach, 0.5 * (1.2 + 0.6) - 0.1), "beveled box", "corner cut must equal the bevel");

    // The top must have the requested scale and offset.
    Eigen::AlignedBox3d top;
    for (const auto& t : armorBox({2.f, 1.f, 1.f}, 0.f, 0.5f, 0.4f, 0.3f))
        for (int i = 0; i < 3; ++i)
            if (t.v[i].y() == 0.5f)
                top.extend(point(t, i));
    check(near(top.sizes().x(), 1.0) && near(top.sizes().z(), 0.4), "wedge", "wrong top size");
    check(near(top.center().x(), 0.0) && near(top.center().z(), 0.3), "wedge", "wrong top offset");
}

void testRadial(const std::string& name, float r0, float r1, float h, int sides)
{
    const Mesh mesh = radialPart(r0, r1, h, sides);
    checkSolid(mesh, name);
    check(mesh.size() == static_cast<size_t>(4 * sides - 4), name, "wrong triangle count");

    const double tolerance = 1e-5 * std::max({r0, r1, h});
    bool onRings = true;
    for (const auto& t : mesh)
        for (int i = 0; i < 3; ++i) {
            const auto p = point(t, i);
            onRings &= near(std::abs(p.y()), 0.5 * h, tolerance);
            onRings &= near(std::hypot(p.x(), p.z()), p.y() < 0.0 ? r0 : r1, tolerance);
        }
    check(onRings, name, "vertices must lie on the end circles");

    const double polygon = 0.5 * sides * std::sin(2.0 * std::acos(-1.0) / sides);
    const double expected = polygon * h * (double(r0) * r0 + double(r0) * r1 + double(r1) * r1) / 3.0;
    check(near(volume(mesh), expected, 1e-4 * expected), name, "wrong volume");
}

template <class Build> void expectRejected(const std::string& name, Build build)
{
    bool rejected = false;
    try {
        build();
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    check(rejected, name, "invalid input must be rejected");
}

void testInvalidInput()
{
    const float nan = std::numeric_limits<float>::quiet_NaN();
    expectRejected("zero width", [] { armorBox({0.f, 1.f, 1.f}); });
    expectRejected("negative height", [] { armorBox({1.f, -1.f, 1.f}); });
    expectRejected("negative bevel", [] { armorBox({1.f, 1.f, 1.f}, -0.1f); });
    expectRejected("negative top", [] { armorBox({1.f, 1.f, 1.f}, 0.f, -1.f); });
    expectRejected("NaN lean", [nan] { armorBox({1.f, 1.f, 1.f}, 0.f, 1.f, 1.f, nan); });
    expectRejected("zero radius", [] { radialPart(1.f, 0.f, 1.f); });
    expectRejected("NaN height", [nan] { radialPart(1.f, 1.f, nan); });
    expectRejected("two sides", [] { radialPart(1.f, 1.f, 1.f, 2); });
}

} // namespace

int main()
{
    testBoxes();
    testBoxShape();
    testRadial("cylinder", 0.5f, 0.5f, 1.f, 12);
    testRadial("frustum", 0.8f, 0.3f, 0.5f, 12);
    testRadial("inverted frustum", 0.1f, 0.6f, 0.2f, 16);
    testRadial("hex prism", 0.05f, 0.05f, 0.02f, 6);
    testRadial("triangular prism", 1.f, 1.f, 3.f, 3);
    testRadial("thin rod", 0.01f, 0.01f, 5.f, 8);
    testRadial("smooth drum", 40.f, 35.f, 10.f, 64);
    // A narrowed middle is deliberately concave. Check topology and normals
    // independently of the convex half-space test used for boxes and drums.
    const auto waist = armorLoft({{-1,2,1,.2f},{0,1,.8f,.1f,.3f,-.2f},{1,2,1,.2f}});
    checkSolid(waist, "offset waist", false);
    check(waist.size()==44, "offset waist", "missing loft faces");
    Eigen::AlignedBox3d mid;
    for (const auto& face : waist)
        for (int i=0;i<3;++i)
            if (face.v[i].y()==0) mid.extend(point(face,i));
    check(near(mid.center().x(),-.2) && near(mid.center().z(),.3), "offset waist", "wrong center");
    expectRejected("single slice", []{armorLoft({{0,1,1,.1f}});});
    expectRejected("flat loft", []{armorLoft({{0,1,1,.1f},{0,1,1,.1f}});});
    expectRejected("collapsed rim", []{armorLoft({{0,1,1,.1f},{1,1,1,.5f}});});
    checkSolid(turbineBell(.145f,.16f,.10f),"recessed nozzle",false);
    expectRejected("open floor", []{turbineBell(.14f,.16f,.16f);});
    testInvalidInput();

    if (failures == 0)
        std::cout << "primitives: all checks passed\n";
    return failures == 0 ? 0 : 1;
}
