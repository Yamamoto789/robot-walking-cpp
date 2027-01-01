
#ifndef RASTERIZER_SHADER_H
#define RASTERIZER_SHADER_H
#include <Eigen/Eigen>
#include <vector>
#include "Texture.hpp"
#include "global.hpp"

// The draw call transforms world-space light positions into the same view space as the
// surface.
struct light {
    Eigen::Vector3f position;
    Eigen::Vector3f intensity;
};

// The shader runs synchronously during draw. Borrow that draw's view-space
// lights instead of allocating a separate vector for every visible pixel.
struct fragment_shader_payload
{
    fragment_shader_payload(const Eigen::Vector3f& col, const Eigen::Vector3f& nor,const Eigen::Vector2f& tc, const std::vector<light>& vl, Texture* tex) :
         color(col), normal(nor), tex_coords(tc), view_lights(vl), texture(tex) {}


    Eigen::Vector3f view_pos;
    Eigen::Vector3f color;
    Eigen::Vector3f normal;
    Eigen::Vector2f tex_coords;
    const std::vector<light>& view_lights;
    Texture* texture;
    Finish finish = Finish::Paint;
    float roughness = .4f, metallic = 0.f;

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
