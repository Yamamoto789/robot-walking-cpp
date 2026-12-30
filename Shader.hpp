
#ifndef RASTERIZER_SHADER_H
#define RASTERIZER_SHADER_H
#include <Eigen/Eigen>
#include <vector>
#include "Texture.hpp"

// The draw call transforms world-space light positions into the same view space as the
// surface.
struct light {
    Eigen::Vector3f position;
    Eigen::Vector3f intensity;
};

// A payload owns its light and visibility lists but only borrows the optional texture. An
// empty visibility list means all lights contribute.
struct fragment_shader_payload
{
    fragment_shader_payload()
    {
        texture = nullptr;
    }

    fragment_shader_payload(const Eigen::Vector3f& col, const Eigen::Vector3f& nor,const Eigen::Vector2f& tc, const std::vector<light> vl, Texture* tex) :
         color(col), normal(nor), tex_coords(tc), view_lights(vl), texture(tex) {}


    Eigen::Vector3f view_pos;
    Eigen::Vector3f color;
    Eigen::Vector3f normal;
    Eigen::Vector2f tex_coords;
    std::vector<light> view_lights;
    Texture* texture;

    // To create shadow per light!
    std::vector<int> in_light;
};

// The registered vertex callback receives a position. The current mesh draw path computes its
// own transforms.
struct vertex_shader_payload
{
    Eigen::Vector3f position;
};


#endif //RASTERIZER_SHADER_H
