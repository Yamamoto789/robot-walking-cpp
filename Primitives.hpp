#ifndef PRIMITIVES_HPP
#define PRIMITIVES_HPP

#include "Triangle.hpp"
#include <vector>

// Closed, convex, flat-shaded meshes centered on the local origin with +Y up. Faces wind
// counter-clockwise from outside, vertices have w = 1 and the color is white.
// Both functions throw std::invalid_argument for non-finite or out-of-range input.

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

#endif // PRIMITIVES_HPP
