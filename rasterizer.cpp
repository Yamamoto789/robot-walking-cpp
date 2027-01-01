
#include "rasterizer.hpp"

#include <math.h>

#include <algorithm>
#include <array>
#include <vector>

#include "Shader.hpp"
#include "Enamel.hpp"
#include "Triangle.hpp"

// Copy each submitted array into renderer storage. IDs are local to this rasterizer instance.
rst::pos_buf_id rst::rasterizer::load_positions(const std::vector<Eigen::Vector3f> &positions) {
    auto id = get_next_id();
    pos_buf.emplace(id, positions);

    return {id};
}

rst::ind_buf_id rst::rasterizer::load_indices(const std::vector<Eigen::Vector3i> &indices) {
    auto id = get_next_id();
    ind_buf.emplace(id, indices);

    return {id};
}

rst::col_buf_id rst::rasterizer::load_colors(const std::vector<Eigen::Vector3f> &cols) {
    auto id = get_next_id();
    col_buf.emplace(id, cols);

    return {id};
}

rst::col_buf_id rst::rasterizer::load_normals(const std::vector<Eigen::Vector3f> &normals) {
    auto id = get_next_id();
    nor_buf.emplace(id, normals);

    normal_id = id;

    return {id};
}

// Resolve four consecutive subpixels per output pixel. The accumulation assumes a cleared
// destination.
void rst::rasterizer::post_process_buffer() {
    for (int x = 0; x < width; x++) {
        for (int y = 0; y < height; y++) {
            int index = get_index(x, y);
            for (int i = 0; i < 4; i++) {
                frame_buf[index] += ssaa_frame_buf[4 * index + i];
            }
            frame_buf[index] /= 4;
        }
    }
}

// Bresenham's line drawing algorithm
// The caller supplies screen-space endpoints. This line path writes color without a depth
// test.
void rst::rasterizer::draw_line(Eigen::Vector3f begin, Eigen::Vector3f end) {
    auto x1 = begin.x();
    auto y1 = begin.y();
    auto x2 = end.x();
    auto y2 = end.y();

    Eigen::Vector3f line_color = {255, 255, 255};

    int x, y, dx, dy, dx1, dy1, px, py, xe, ye, i;

    dx = x2 - x1;
    dy = y2 - y1;
    dx1 = fabs(dx);
    dy1 = fabs(dy);
    px = 2 * dy1 - dx1;
    py = 2 * dx1 - dy1;

    if (dy1 <= dx1) {
        if (dx >= 0) {
            x = x1;
            y = y1;
            xe = x2;
        } else {
            x = x2;
            y = y2;
            xe = x1;
        }
        Eigen::Vector2i point = Eigen::Vector2i(x, y);
        set_pixel(point, line_color);
        for (i = 0; x < xe; i++) {
            x = x + 1;
            if (px < 0) {
                px = px + 2 * dy1;
            } else {
                if ((dx < 0 && dy < 0) || (dx > 0 && dy > 0)) {
                    y = y + 1;
                } else {
                    y = y - 1;
                }
                px = px + 2 * (dy1 - dx1);
            }
            //            delay(0);
            Eigen::Vector2i point = Eigen::Vector2i(x, y);
            set_pixel(point, line_color);
        }
    } else {
        if (dy >= 0) {
            x = x1;
            y = y1;
            ye = y2;
        } else {
            x = x2;
            y = y2;
            ye = y1;
        }
        Eigen::Vector2i point = Eigen::Vector2i(x, y);
        set_pixel(point, line_color);
        for (i = 0; y < ye; i++) {
            y = y + 1;
            if (py <= 0) {
                py = py + 2 * dx1;
            } else {
                if ((dx < 0 && dy < 0) || (dx > 0 && dy > 0)) {
                    x = x + 1;
                } else {
                    x = x - 1;
                }
                py = py + 2 * (dx1 - dy1);
            }
            //            delay(0);
            Eigen::Vector2i point = Eigen::Vector2i(x, y);
            set_pixel(point, line_color);
        }
    }
}

// Pass zero for directions so the translation column does not affect normals.
auto to_vec4(const Eigen::Vector3f &v3, float w = 1.0f) {
    return Vector4f(v3.x(), v3.y(), v3.z(), w);
}

// For a y-up viewport a counterclockwise triangle owns downward edges
// and horizontal edges directed left. Reverse the rule for clockwise input.
// Canonical endpoint order makes both faces evaluate a shared edge identically.
struct Coverage {
    struct Edge {
        double x, y, dx, dy, sign;
        bool inclusive;
        double evaluate(double px, double py) const {
            return sign * (dx * (py - y) - dy * (px - x));
        }
    };
    Edge edges[3];
    double area;

    explicit Coverage(const Vector4f* vertices) {
        for (int i = 0; i < 3; ++i) {
            const auto& a = vertices[(i + 1) % 3];
            const auto& b = vertices[(i + 2) % 3];
            bool forward = a.y() < b.y() || (a.y() == b.y() && a.x() < b.x());
            const auto& lo = forward ? a : b;
            const auto& hi = forward ? b : a;
            edges[i] = {lo.x(), lo.y(), double(hi.x()) - lo.x(), double(hi.y()) - lo.y(),
                        forward ? 1.0 : -1.0, false};
        }
        area = edges[0].evaluate(vertices[0].x(), vertices[0].y());
        for (auto& edge : edges) {
            if (area < 0) edge.sign = -edge.sign;
            edge.inclusive = edge.sign < 0;
        }
        area = std::abs(area);
    }

    // Reuse the three edge functions as barycentric numerators.
    bool sample(double x, double y, float& a, float& b, float& c) const {
        if (!(area > 0)) return false;
        double weights[3];
        for (int i = 0; i < 3; ++i) {
            weights[i] = edges[i].evaluate(x, y);
            if (weights[i] < 0 || (weights[i] == 0 && !edges[i].inclusive)) return false;
        }
        a = weights[0] / area;
        b = weights[1] / area;
        c = weights[2] / area;
        return true;
    }
};

// The indexed path interpolates vertex colors and optionally resolves four depth samples per
// pixel.
void rst::rasterizer::draw(pos_buf_id pos_buffer, ind_buf_id ind_buffer, col_buf_id col_buffer, Primitive type, bool culling, bool anti_aliasing) {
    // The robot uses the single-sample path. Allocate SSAA storage only on demand.
    if (anti_aliasing && ssaa_frame_buf.empty()) {
        ssaa_frame_buf.assign(4 * frame_buf.size(), Vector3f::Zero());
        ssaa_depth_buf.assign(4 * frame_buf.size(), std::numeric_limits<float>::infinity());
    }
    auto &buf = pos_buf[pos_buffer.pos_id];
    auto &ind = ind_buf[ind_buffer.ind_id];
    auto &col = col_buf[col_buffer.col_id];

    float f1 = (50 - 0.1) / 2.0;
    float f2 = (50 + 0.1) / 2.0;

    Eigen::Matrix4f mvp = projection * view * model;
    for (auto &i : ind) {
        Triangle t;

        std::array<Eigen::Vector4f, 3> mm{view * model * to_vec4(buf[i[0]], 1.0f),
                                          view * model * to_vec4(buf[i[1]], 1.0f),
                                          view * model * to_vec4(buf[i[2]], 1.0f)};

        std::array<Eigen::Vector3f, 3> viewspace_pos;

        std::transform(mm.begin(), mm.end(), viewspace_pos.begin(), [](auto &v) { return v.template head<3>(); });
        
        if (culling) {
            Vector3f v0 = viewspace_pos[0];
            Vector3f v1 = viewspace_pos[1];
            Vector3f v2 = viewspace_pos[2];

            Vector3f e1 = v1 - v0;
            Vector3f e2 = v2 - v0;
            Vector3f N = e1.cross(e2);
            
            Vector3f L = v0; 

            if (L.dot(N) >= 0) {
                continue;
            }
        }

        Eigen::Vector4f v[] = {mvp * to_vec4(buf[i[0]], 1.0f), mvp * to_vec4(buf[i[1]], 1.0f),
                               mvp * to_vec4(buf[i[2]], 1.0f)};

        // Homogeneous division
        for (auto &vec : v) {
            vec /= vec.w();
        }
        // Viewport transformation
        for (auto &vert : v) {
            vert.x() = 0.5 * width * (vert.x() + 1.0);
            vert.y() = 0.5 * height * (vert.y() + 1.0);
            vert.z() = vert.z() * f1 + f2;
        }

        for (int i = 0; i < 3; ++i) {
            t.setVertex(i, v[i]);
        }

        auto col_x = col[i[0]];
        auto col_y = col[i[1]];
        auto col_z = col[i[2]];

        t.setColor(0, col_x[0], col_x[1], col_x[2]);
        t.setColor(1, col_y[0], col_y[1], col_y[2]);
        t.setColor(2, col_z[0], col_z[1], col_z[2]);
        rasterize_triangle(t, anti_aliasing);
    }
    if (anti_aliasing){
        post_process_buffer();
    }
}

// The animated model uses this path. Project positions for coverage while retaining view
// coordinates for lighting.
void rst::rasterizer::draw(const std::vector<Triangle>& TriangleList, bool culling, rst::Shading shading, bool shadow) {
    float f1 = (50 - 0.1) / 2.0;
    float f2 = (50 + 0.1) / 2.0;

    Eigen::Matrix4f mvp = projection * view * model;

    std::vector<light> viewspace_lights;
    for (const auto &l : lights) {
        light view_space_light;
        view_space_light.position = (view * to_vec4(l.position, 1.0f)).head<3>();
        view_space_light.intensity = l.intensity;
        viewspace_lights.push_back(view_space_light);
    }

    const Eigen::Matrix4f modelView = view * model;
    const Eigen::Matrix4f inv_trans = modelView.inverse().transpose();
    for (const auto &t : TriangleList) {
        Triangle newtri = t;

        std::array<Eigen::Vector4f, 3> mm{(modelView * t.v[0]), (modelView * t.v[1]), (modelView * t.v[2])};

        std::array<Eigen::Vector3f, 3> viewspace_pos;

        std::transform(mm.begin(), mm.end(), viewspace_pos.begin(), [](auto &v) { return v.template head<3>(); });

        // The eye is at the view origin. Vertex winding alone sets the face direction used
        // for culling. Model 07 also contains two-sided sheet metal and transfers.
        if (culling && !t.doubleSided) {
            Vector3f v0 = viewspace_pos[0];
            Vector3f v1 = viewspace_pos[1];
            Vector3f v2 = viewspace_pos[2];

            Vector3f e1 = v1 - v0;
            Vector3f e2 = v2 - v0;
            Vector3f N = e1.cross(e2);
            
            Vector3f L = v0; 

            if (L.dot(N) >= 0) {
                continue;
            }
        }

        // Divide only xyz. The original clip w is needed later to reconstruct attributes at a
        // pixel.
        Eigen::Vector4f v[] = {mvp * t.v[0], mvp * t.v[1], mvp * t.v[2]};
        // Homogeneous division
        for (auto &vec : v) {
            vec.x() /= vec.w();
            vec.y() /= vec.w();
            vec.z() /= vec.w();
        }

        Eigen::Vector4f n[] = {inv_trans * to_vec4(t.normal[0], 0.0f), inv_trans * to_vec4(t.normal[1], 0.0f),
                               inv_trans * to_vec4(t.normal[2], 0.0f)};

        // Viewport transformation
        for (auto &vert : v) {
            vert.x() = 0.5 * width * (vert.x() + 1.0);
            vert.y() = 0.5 * height * (vert.y() + 1.0);
            vert.z() = vert.z() * f1 + f2;
        }

        for (int i = 0; i < 3; ++i) {
            // screen space coordinates
            newtri.setVertex(i, v[i]);
        }

        for (int i = 0; i < 3; ++i) {
            // view space normal
            auto normal = n[i].head<3>();
            if (t.doubleSided && normal.dot(viewspace_pos[i]) > 0) normal *= -1;
            newtri.setNormal(i, normal);
        }

        // Also pass view space vertice position
        rasterize_triangle(newtri, viewspace_pos, viewspace_lights, shading, shadow);
    }
}

// Affine interpolation is sufficient for screen-space quantities or equal clip w values.
static Eigen::Vector3f interpolate(float alpha, float beta, float gamma, const Eigen::Vector3f &vert1,
                                   const Eigen::Vector3f &vert2, const Eigen::Vector3f &vert3, float weight) {
    return (alpha * vert1 + beta * vert2 + gamma * vert3) / weight;
}

static Eigen::Vector2f interpolate(float alpha, float beta, float gamma, const Eigen::Vector2f &vert1,
                                   const Eigen::Vector2f &vert2, const Eigen::Vector2f &vert3, float weight) {
    auto u = (alpha * vert1[0] + beta * vert2[0] + gamma * vert3[0]);
    auto v = (alpha * vert1[1] + beta * vert2[1] + gamma * vert3[1]);

    u /= weight;
    v /= weight;

    return Eigen::Vector2f(u, v);
}

// Interpolate attribute/w and divide by interpolated 1/w. Both UV and vector overloads share
// that denominator.
static Eigen::Vector3f interpolate_pc(float alpha, float beta, float gamma, 
                                      const Eigen::Vector3f &vert1, const Eigen::Vector3f &vert2, const Eigen::Vector3f &vert3, 
                                      float w1, float w2, float w3, float w_reciprocal) {
    return (alpha * vert1 / w1 + beta * vert2 / w2 + gamma * vert3 / w3) * w_reciprocal;
}

static Eigen::Vector2f interpolate_pc(float alpha, float beta, float gamma, 
                                      const Eigen::Vector2f &vert1, const Eigen::Vector2f &vert2, const Eigen::Vector2f &vert3, 
                                      float w1, float w2, float w3, float w_reciprocal) {
    auto u = (alpha * vert1[0] / w1 + beta * vert2[0] / w2 + gamma * vert3[0] / w3);
    auto v = (alpha * vert1[1] / w1 + beta * vert2[1] / w2 + gamma * vert3[1] / w3);

    u *= w_reciprocal;
    v *= w_reciprocal;
    
    return Eigen::Vector2f(u, v);
}

// Clamp the search rectangle to valid framebuffer coordinates before computing sample
// indices.
void rst::rasterizer::rasterize_triangle(const Triangle &t, bool anti_aliasing) {
    auto v = t.toVector4();
    const Coverage coverage(t.v);

    // 1. Find out the bounding box of current triangle.
    float min_x = std::min({v[0].x(), v[1].x(), v[2].x()});
    float max_x = std::max({v[0].x(), v[1].x(), v[2].x()});
    float min_y = std::min({v[0].y(), v[1].y(), v[2].y()});
    float max_y = std::max({v[0].y(), v[1].y(), v[2].y()});

    int x_s = std::max(0, (int)std::floor(min_x));
    int x_e = std::min(width - 1, (int)std::ceil(max_x));
    int y_s = std::max(0, (int)std::floor(min_y));
    int y_e = std::min(height - 1, (int)std::ceil(max_y));

    // 2. Iterate through the pixel and find if the current pixel is inside the triangle
    for (int x = x_s; x <= x_e; x++) {
        for (int y = y_s; y <= y_e; y++) {
            if (!anti_aliasing) {
                float alpha, beta, gamma;
                if (coverage.sample(x + 0.5, y + 0.5, alpha, beta, gamma)) {
                    float w_reciprocal = 1.0/(alpha / v[0].w() + beta / v[1].w() + gamma / v[2].w());
                    float z_interpolated = alpha * v[0].z() / v[0].w() + beta * v[1].z() / v[1].w() + gamma * v[2].z() / v[2].w();
                    z_interpolated *= w_reciprocal;

                    // 4. Check if the interpolated depth is closer than the value in the depth buffer.
                    int idx = get_index(x, y);
                    if (z_interpolated < depth_buf[idx]) {
                        // 5. If so, update the depth buffer and set the current pixel to the color of the interpolated color of vertices
                        depth_buf[idx] = z_interpolated;
                        Vector3f interpolated_color = interpolate(alpha, beta, gamma, t.color[0], t.color[1], t.color[2], 1.0);
                        set_pixel(Vector2i(x, y), interpolated_color * 255);
                    }
                }
                continue;
            }

            float offsets[4][2] = {{0.25, 0.25}, {0.75, 0.25}, {0.25, 0.75}, {0.75, 0.75}};

            for (int i = 0; i < 4; i++) {
                float sx = x + offsets[i][0];
                float sy = y + offsets[i][1];
                float alpha, beta, gamma;
                if (coverage.sample(sx, sy, alpha, beta, gamma)) {
                    float w_reciprocal = 1.0/(alpha / v[0].w() + beta / v[1].w() + gamma / v[2].w());
                    float z_interpolated = alpha * v[0].z() / v[0].w() + beta * v[1].z() / v[1].w() + gamma * v[2].z() / v[2].w();
                    z_interpolated *= w_reciprocal;

                    int idx = get_index(x, y) * 4 + i;
                    if (z_interpolated < ssaa_depth_buf[idx]) {
                        ssaa_depth_buf[idx] = z_interpolated;
                        Vector3f interpolated_color = interpolate(alpha, beta, gamma, t.color[0], t.color[1], t.color[2], 1.0);
                        ssaa_frame_buf[idx] = interpolated_color * 255;
                    }
                }
            }
        }
    }
}

// The shaded path uses one pixel-center depth test regardless of where lighting is evaluated.
void rst::rasterizer::rasterize_triangle(const Triangle &t, const std::array<Eigen::Vector3f, 3> &view_pos,
                                         const std::vector<light> &view_lights, rst::Shading shading, bool shadow) {
    auto v = t.toVector4();
    const Coverage coverage(t.v);
    
    // Function that checks if a specific point is `in_light` for each light
    // Shadow matrices and depth maps must share light order, viewport size and depth range.
    auto process_shadows = [&](Vector4f &view_pos, fragment_shader_payload &payload) {
        payload.in_light.resize(shadow_views.size(), 1);
        
        for (int i = 0; i < shadow_views.size(); i++) {
            // Get point coords in light view
            Vector4f view_pos_4f(view_pos.x(), view_pos.y(), view_pos.z(), 1.0f);
            Vector4f world_pos = view.inverse() * view_pos_4f;
            Vector4f shadow_pos = shadow_views[i] * world_pos;
            shadow_pos /= shadow_pos.w();

            // Get pixel coordinates
            float shadow_x = (shadow_pos.x() + 1.0f) * width / 2.0f;
            float shadow_y = (shadow_pos.y() + 1.0f) * height / 2.0f;
            float shadow_z = shadow_pos.z();
            
            // Viewport transformation
            float f1 = (50 - 0.1) / 2.0;
            float f2 = (50 + 0.1) / 2.0;
            float current_depth = shadow_z * f1 + f2;
            
            if (shadow_x >= 0 && shadow_x < width && shadow_y >= 0 && shadow_y < height)
            {
                int idx = get_index((int)shadow_x, (int)shadow_y);
                float shadow_depth = shadow_bufs[i][idx];

                // Bias removes shadow acne
                float bias = 0.005f;
                if (current_depth > shadow_depth + bias)
                {
                    payload.in_light[i] = 0;
                }
            }
        }
    };

    // Find the bounding box of the triangle.
    float min_x = std::min({v[0].x(), v[1].x(), v[2].x()});
    float max_x = std::max({v[0].x(), v[1].x(), v[2].x()});
    float min_y = std::min({v[0].y(), v[1].y(), v[2].y()});
    float max_y = std::max({v[0].y(), v[1].y(), v[2].y()});

    int x_s = std::max(0, (int)std::floor(min_x));
    int x_e = std::min(width - 1, (int)std::ceil(max_x));
    int y_s = std::max(0, (int)std::floor(min_y));
    int y_e = std::min(height - 1, (int)std::ceil(max_y));

    if (shading == rst::Shading::Flat) {
        // Flat shading evaluates the centroid once and reuses its color across covered
        // pixels.
        Vector3f normal = ((view_pos[1]-view_pos[0]).cross(view_pos[2]-view_pos[0])).normalized();
        Vector3f centroid = (view_pos[0] + view_pos[1] + view_pos[2]) / 3.0f;
        Vector3f color = (t.color[0] + t.color[1] + t.color[2]) / 3.0f;
        Vector2f uv = (t.tex_coords[0] + t.tex_coords[1] + t.tex_coords[2]) / 3.0f;

        fragment_shader_payload payload(color, normal, uv, view_lights, texture ? &*texture : nullptr);
        payload.finish = t.finish;
        payload.view_pos = centroid;

        if (shadow) {
            // Get point coords in light view
            Vector4f view_pos_4f(centroid.x(), centroid.y(), centroid.z(), 1.0f);
            process_shadows(view_pos_4f, payload);
        }

        Vector3f flat_color = fragment_shader(payload);

        for (int x = x_s; x <= x_e; x++) {
            for (int y = y_s; y <= y_e; y++) {
                float alpha, beta, gamma;
                if (coverage.sample(x + 0.5, y + 0.5, alpha, beta, gamma)) {
                    float w_reciprocal = 1.0/(alpha / v[0].w() + beta / v[1].w() + gamma / v[2].w());
                    float z_interpolated = alpha * v[0].z() / v[0].w() + beta * v[1].z() / v[1].w() + gamma * v[2].z() / v[2].w();
                    z_interpolated *= w_reciprocal;

                    int idx = get_index(x, y);
                    if (z_interpolated < depth_buf[idx]) {
                        depth_buf[idx] = z_interpolated;
                        set_pixel(Vector2i(x, y), flat_color);
                    }
                }
            }
        }
    } else if (shading == rst::Shading::Gouraud) {
        // Gouraud shading interpolates three already-lit colors, so small highlights can
        // disappear between vertices.
        Vector3f vertex_colors[3];
        for (int i = 0; i < 3; i++) {
            Vector3f normal = t.normal[i];
            Vector3f pos = view_pos[i];
            Vector3f color = t.color[i];
            Vector2f uv = t.tex_coords[i];

            fragment_shader_payload payload(color, normal, uv, view_lights, texture ? &*texture : nullptr);
            payload.finish = t.finish;
            payload.view_pos = pos;

            if (shadow) {
                // Get point coords in light view
                Vector4f view_pos_4f(pos.x(), pos.y(), pos.z(), 1.0f);
                process_shadows(view_pos_4f, payload);
            }

            vertex_colors[i] = fragment_shader(payload);
        }
        
        for (int x = x_s; x <= x_e; x++) {
            for (int y = y_s; y <= y_e; y++) {
                float alpha, beta, gamma;
                if (coverage.sample(x + 0.5, y + 0.5, alpha, beta, gamma)) {
                    float w_reciprocal = 1.0/(alpha / v[0].w() + beta / v[1].w() + gamma / v[2].w());
                    float z_interpolated = alpha * v[0].z() / v[0].w() + beta * v[1].z() / v[1].w() + gamma * v[2].z() / v[2].w();
                    z_interpolated *= w_reciprocal;

                    int idx = get_index(x, y);
                    if (z_interpolated < depth_buf[idx]) {
                        depth_buf[idx] = z_interpolated;
                        Vector3f interpolated_color = interpolate(alpha, beta, gamma, vertex_colors[0], vertex_colors[1], vertex_colors[2], 1.0);
                        set_pixel(Vector2i(x, y), interpolated_color);
                    }
                }
            }
        }
    } else if (shading == rst::Shading::Phong) {
        // Derive the chart frame after posing, once per covered triangle.
        Vector3f du=Vector3f::Zero(),dv=Vector3f::Zero();
        if(t.enamel) {
            const Vector3f u=view_pos[1]-view_pos[0], v=view_pos[2]-view_pos[0];
            const Vector2f a=t.tex_coords[1]-t.tex_coords[0], b=t.tex_coords[2]-t.tex_coords[0];
            const float sign=a.x()*b.y()<a.y()*b.x() ? -1.f : 1.f;
            du=(u*b.y()-v*a.y())*sign;
            dv=(v*a.x()-u*b.x())*sign;
        }
        // Interpolate shading inputs only after depth acceptance. Renormalize the normal
        // before lighting.
        for (int x = x_s; x <= x_e; x++) {
            for (int y = y_s; y <= y_e; y++) {
                float alpha, beta, gamma;
                if (coverage.sample(x + 0.5, y + 0.5, alpha, beta, gamma)) {
                    float w0 = t.v[0].w();
                    float w1 = t.v[1].w();
                    float w2 = t.v[2].w();
                    float weight = alpha + beta + gamma;
                    float z_interpolated = (alpha * t.v[0].z() + beta * t.v[1].z() + gamma * t.v[2].z()) / weight;
                    float w_reciprocal = 1.0 / (alpha / w0 + beta / w1 + gamma / w2);

                    int idx = get_index(x, y);
                    if (z_interpolated < depth_buf[idx]) {
                        depth_buf[idx] = z_interpolated;
                        Vector3f interpolated_color = interpolate_pc(alpha, beta, gamma, t.color[0], t.color[1], t.color[2], w0, w1, w2, w_reciprocal);
                        Vector3f interpolated_normal = interpolate_pc(alpha, beta, gamma, t.normal[0], t.normal[1], t.normal[2], w0, w1, w2, w_reciprocal);
                        Vector2f interpolated_texcoords = interpolate_pc(alpha, beta, gamma, t.tex_coords[0], t.tex_coords[1], t.tex_coords[2], w0, w1, w2, w_reciprocal);
                        Vector3f interpolated_shadingcoords = interpolate_pc(alpha, beta, gamma, view_pos[0], view_pos[1], view_pos[2], w0, w1, w2, w_reciprocal);

                        fragment_shader_payload payload(interpolated_color, interpolated_normal.normalized(), interpolated_texcoords, view_lights, texture ? &*texture : nullptr); 
                        payload.finish = t.finish;
                        payload.view_pos = interpolated_shadingcoords;
                        if (t.enamel) sampleEnamel(payload,du,dv);

                        if (shadow) {
                            Vector4f view_pos_4f(payload.view_pos.x(), payload.view_pos.y(), payload.view_pos.z(), 1.0f);
                            process_shadows(view_pos_4f, payload);
                        }
                    
                        auto pixel_color = fragment_shader(payload);
                        set_pixel(Vector2i(x, y), pixel_color);
                    }
                }
            }
        }
    }
}

// Model, view and projection are composed when a draw starts, in that order for a column
// vector.
void rst::rasterizer::set_model(const Eigen::Matrix4f &m) {
    model = m;
}

void rst::rasterizer::set_view(const Eigen::Matrix4f &v) {
    view = v;
}

void rst::rasterizer::set_projection(const Eigen::Matrix4f &p) {
    projection = p;
}

void rst::rasterizer::set_lights(const std::vector<light> &l) {
    lights = l;
}

void rst::rasterizer::set_shadow_view(const Eigen::Matrix4f &v) {
    shadow_view = v;
}

void rst::rasterizer::set_shadow_buffer(const std::vector<float> &shadow_buffer) {
    std::copy(shadow_buffer.begin(), shadow_buffer.end(), this->shadow_buf.begin());
}

// For multiple shadows
// The multi-light shadow path indexes the two arrays in lockstep.
void rst::rasterizer::set_shadow_views(const std::vector<Eigen::Matrix4f> &v) {
    shadow_views = v;
}

void rst::rasterizer::set_shadow_buffers(const std::vector<std::vector<float>> &shadow_buffers) {
    shadow_bufs = shadow_buffers;
}

// Clear regular and supersampled storage together so old depth cannot occlude the next frame.
void rst::rasterizer::clear(rst::Buffers buff) {
    if ((buff & rst::Buffers::Color) == rst::Buffers::Color) {
        std::fill(frame_buf.begin(), frame_buf.end(), Eigen::Vector3f{0, 0, 0});
        std::fill(ssaa_frame_buf.begin(), ssaa_frame_buf.end(), Eigen::Vector3f{0, 0, 0});
    }
    if ((buff & rst::Buffers::Depth) == rst::Buffers::Depth) {
        std::fill(depth_buf.begin(), depth_buf.end(), std::numeric_limits<float>::infinity());
        std::fill(ssaa_depth_buf.begin(), ssaa_depth_buf.end(), std::numeric_limits<float>::infinity());
    }
}

// Only the indexed path can request supersampling.
rst::rasterizer::rasterizer(int w, int h) : width(w), height(h) {
    frame_buf.resize(w * h);
    depth_buf.resize(w * h);
    shadow_buf.resize(w * h);
    texture = std::nullopt;
}

// Screen y increases upward. Row zero in the contiguous output buffer is the top row.
int rst::rasterizer::get_index(int x, int y) {
    return (height - y - 1) * width + x;
}

void rst::rasterizer::set_pixel(const Vector2i &point, const Eigen::Vector3f &color) {
    // old index: auto ind = point.y() + point.x() * width;
    int ind = (height - point.y() - 1) * width + point.x();
    frame_buf[ind] = color;
}

// Store callbacks for later draws. Captured references must survive until the last draw.
void rst::rasterizer::set_vertex_shader(std::function<Eigen::Vector3f(vertex_shader_payload)> vert_shader) {
    vertex_shader = vert_shader;
}

void rst::rasterizer::set_fragment_shader(std::function<Eigen::Vector3f(const fragment_shader_payload&)> frag_shader) {
    fragment_shader = frag_shader;
}
