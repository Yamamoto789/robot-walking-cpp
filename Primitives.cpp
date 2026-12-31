#include "Primitives.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace {

using Ring = std::vector<Eigen::Vector3f>;

// Horizontal cross-section of a box: a rectangle with its four corners cut by `cut`.
struct Section {
    double halfX, halfZ, centerZ, cut;
};

bool positive(float value) { return std::isfinite(value) && value > 0.f; }
bool nonNegative(float value) { return std::isfinite(value) && value >= 0.f; }

// Emit one planar convex polygon as a fan. Collapsed edges are dropped, so a ridge or tip
// never produces zero-area triangles.
void addFace(std::vector<Triangle>& mesh, const Ring& corners)
{
    Ring face;
    for (const auto& p : corners)
        if (face.empty() || face.back() != p)
            face.push_back(p);
    while (face.size() > 1 && face.front() == face.back())
        face.pop_back();
    if (face.size() < 3)
        return;

    Eigen::Vector3d area = Eigen::Vector3d::Zero();
    const Eigen::Vector3d origin = face[0].cast<double>();
    for (size_t i = 1; i + 1 < face.size(); ++i) {
        const Eigen::Vector3d a = face[i].cast<double>() - origin;
        const Eigen::Vector3d b = face[i + 1].cast<double>() - origin;
        area += a.cross(b);
    }
    const Eigen::Vector3f normal = (area / area.norm()).cast<float>();

    for (size_t i = 1; i + 1 < face.size(); ++i) {
        const Eigen::Vector3f* points[3] = {&face[0], &face[i], &face[i + 1]};
        Triangle triangle;
        for (int k = 0; k < 3; ++k) {
            triangle.setVertex(k, Eigen::Vector4f(points[k]->x(), points[k]->y(), points[k]->z(), 1.f));
            triangle.setNormal(k, normal);
            triangle.setColor(k, 255.f, 255.f, 255.f);
        }
        mesh.push_back(triangle);
    }
}

// Join successive rings along the profile and cap both ends. Rings turn from +Z toward +X, which is
// counter-clockwise seen from above.
std::vector<Triangle> loft(const std::vector<Ring>& rings)
{
    std::vector<Triangle> mesh;
    addFace(mesh, Ring(rings.front().rbegin(), rings.front().rend()));
    for (size_t r = 0; r + 1 < rings.size(); ++r) {
        const Ring& low = rings[r];
        const Ring& high = rings[r + 1];
        for (size_t i = 0; i < low.size(); ++i) {
            const size_t next = (i + 1) % low.size();
            addFace(mesh, {low[i], low[next], high[next], high[i]});
        }
    }
    addFace(mesh, rings.back());
    return mesh;
}

// Limit the cut so every octagon edge keeps a positive length, including after the rim inset.
// Cuts too small to survive float rounding become sharp corners.
Section makeEnd(double halfX, double halfZ, double centerZ, double bevel, double height)
{
    double cut = std::min({bevel, 0.75 * std::min(halfX, halfZ), 0.8 * height});
    if (cut < 1e-4 * std::max({halfX, halfZ, height}))
        cut = 0.0;
    return {halfX, halfZ, centerZ, cut};
}

Section blend(const Section& a, const Section& b, double t)
{
    const auto mix = [t](double from, double to) { return (1.0 - t) * from + t * to; };
    return {mix(a.halfX, b.halfX), mix(a.halfZ, b.halfZ), mix(a.centerZ, b.centerZ),
            mix(a.cut, b.cut)};
}

// Move all eight sides inward by the same distance. The diagonal sides need a smaller cut.
Section inset(const Section& s, double distance)
{
    return {s.halfX - distance, s.halfZ - distance, s.centerZ,
            s.cut - (2.0 - std::sqrt(2.0)) * distance};
}

// Matching octagon edges stay parallel at every height, so all lofted quads are planar.
Ring boxRing(double y, const Section& s, double centerX=0)
{
    const double x = s.halfX, z = s.halfZ;
    const double ix = x - s.cut, iz = z - s.cut;
    const double outline[8][2] = {{ix, z},   {x, iz},   {x, -iz}, {ix, -z},
                                  {-ix, -z}, {-x, -iz}, {-x, iz}, {-ix, z}};
    Ring ring;
    for (const auto& p : outline)
        ring.push_back(Eigen::Vector3d(centerX + p[0], y, s.centerZ + p[1]).cast<float>());
    return ring;
}

Ring radialRing(float radius, float y, int sides) {
    Ring ring;
    ring.reserve(sides);
    const double step = 2.0 * std::acos(-1.0) / sides;
    for (int i=0;i<sides;++i) {
        const double angle=(i-.5)*step;
        ring.emplace_back(radius*std::sin(angle), y, radius*std::cos(angle));
    }
    return ring;
}

} // namespace

std::vector<Triangle> armorBox(const Eigen::Vector3f& size, float bevel, float topX, float topZ,
                               float leanZ)
{
    if (!positive(size.x()) || !positive(size.y()) || !positive(size.z()) ||
        !nonNegative(bevel) || !nonNegative(topX) || !nonNegative(topZ) || !std::isfinite(leanZ))
        throw std::invalid_argument("armorBox: invalid dimensions");

    const double height = size.y();
    const double halfX = 0.5 * size.x(), halfZ = 0.5 * size.z();
    // Snap a vanishing top to an exact ridge instead of leaving sliver faces.
    const double scaleX = topX < 1e-4f ? 0.0 : topX;
    const double scaleZ = topZ < 1e-4f ? 0.0 : topZ;

    const Section bottom = makeEnd(halfX, halfZ, 0.0, bevel, height);
    const Section top = makeEnd(halfX * scaleX, halfZ * scaleZ, leanZ, bevel, height);
    const double bottomRim = 0.5 * bottom.cut, topRim = 0.5 * top.cut;

    // Rim rings sit on the original sloped sides, which keeps the solid convex and in bounds.
    std::vector<Ring> rings;
    if (bottomRim > 0.0)
        rings.push_back(boxRing(-0.5 * height, inset(bottom, bottomRim)));
    rings.push_back(boxRing(-0.5 * height + bottomRim, blend(bottom, top, bottomRim / height)));
    rings.push_back(boxRing(0.5 * height - topRim, blend(bottom, top, 1.0 - topRim / height)));
    if (topRim > 0.0)
        rings.push_back(boxRing(0.5 * height, inset(top, topRim)));
    return loft(rings);
}

std::vector<Triangle> radialPart(float bottomRadius, float topRadius, float height, int sides)
{
    if (!positive(bottomRadius) || !positive(topRadius) || !positive(height) || sides < 3)
        throw std::invalid_argument("radialPart: invalid dimensions");

    return loft({radialRing(bottomRadius,-height*.5f,sides), radialRing(topRadius,height*.5f,sides)});
}

std::vector<Triangle> turbineBell(float radius, float height, float depth)
{
    if (!positive(radius) || !positive(height) || !positive(depth) || depth>=height)
        throw std::invalid_argument("turbineBell: invalid cavity");
    const float top=.5f*height;
    // Travel up the outside, across the lip, then down the inside.
    // Keeping the ring winding unchanged turns the inner normals inward.
    return loft({radialRing(.86f*radius,-top,12), radialRing(radius,top,12),
                 radialRing(.78f*radius,top,12), radialRing(.66f*radius,top-depth,12)});
}

std::vector<Triangle> armorLoft(std::initializer_list<ArmorSection> sections)
{
    if (sections.size()<2)
        throw std::invalid_argument("armorLoft needs at least two sections");

    std::vector<Ring> rings;
    rings.reserve(sections.size());
    for (const auto& s : sections) {
        if (!std::isfinite(s.y) || !std::isfinite(s.x) || !std::isfinite(s.z) ||
            !positive(s.width) || !positive(s.depth) || !positive(s.cut) ||
            s.cut >= .5f*std::min(s.width,s.depth) ||
            (!rings.empty() && s.y <= rings.back().front().y()))
            throw std::invalid_argument("armorLoft: invalid or unordered section");
        auto ring = boxRing(s.y, {.5*s.width,.5*s.depth,s.z,s.cut}, s.x);
        // Rounding a tiny cut at a large offset can collapse a corner.
        for (size_t j=0;j<ring.size();++j) {
            const auto& a=ring[j];
            const auto& b=ring[(j+1)%ring.size()];
            if (!a.allFinite() || a==b || (j%2==0 && (a.x()==b.x() || a.z()==b.z())))
                throw std::invalid_argument("armorLoft: collapsed section");
        }
        rings.push_back(std::move(ring));
    }
    return loft(rings);
}
