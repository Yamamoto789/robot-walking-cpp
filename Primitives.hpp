#ifndef PRIMITIVES_HPP
#define PRIMITIVES_HPP

#include "Triangle.hpp"
#include <vector>
#include <initializer_list>

// Closed, flat-shaded meshes in local coordinates with +Y up. Faces wind
// counter-clockwise from outside, vertices have w = 1 and the color is white.
// These functions throw std::invalid_argument for non-finite or out-of-range input.

// Box, wedge or tapered armor plate. `size` is the bottom width, full height and bottom depth.
// The top is scaled by topX/topZ (0 gives a sharp ridge or tip) and shifted by leanZ.
// `bevel` is the corner cut in world units, with a half-size bevel around the top and bottom
// rims. It is limited per end to fit, and only removes material from the sharp shape.
std::vector<Triangle> armorBox(const Eigen::Vector3f& size, float bevel = 0.f,
                               float topX = 1.f, float topZ = 1.f, float leanZ = 0.f);

// Capped cylinder, frustum or prism along Y. Radii reach the polygon corners, and a flat side
// faces +Z. Requires sides >= 3.
std::vector<Triangle> radialPart(float bottomRadius, float topRadius, float height,
                                 int sides = 12);

// An open nozzle with a raised lip and recessed floor on its +Y end.
std::vector<Triangle> turbineBell(float radius, float height, float depth);

// Ordered horizontal slices in local coordinates. Width and depth are full spans.
// Equal corner cuts keep corresponding edges parallel, even on an offset shell.
// Changing taper partway through permits waists, flares and other nonconvex profiles.
struct ArmorSection {
    float y, width, depth, cut, z=0, x=0;
};
std::vector<Triangle> armorLoft(std::initializer_list<ArmorSection> sections);

#endif // PRIMITIVES_HPP
