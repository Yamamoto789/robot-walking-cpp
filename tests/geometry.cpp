#include "Model.hpp"
#include "rasterizer.hpp"
#include <stdexcept>

// Use runtime checks so the default Release build exercises every assertion.
static void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

static void sphere() {
    for (int stacks : {2, 3, 10}) {
        const auto mesh = createUnitSphere(Matrix4f::Identity(), Vector3f::Ones(), stacks, 16);
        check(mesh.size() == 32u * (stacks - 1), "incorrect pole fans");
        for (const auto& t : mesh) {
            Vector3f n = (t.v[1] - t.v[0]).head<3>().cross((t.v[2] - t.v[0]).head<3>());
            check(n.norm() > 1e-6f, "degenerate face");
            for (int i = 0; i < 3; ++i) {
                check(n.dot(t.v[i].head<3>()) > 0, "inward face");
                check(t.normal[i].isApprox(t.v[i].head<3>()), "mismatched corner normal");
            }
        }
    }
}

static void edges() {
    rst::rasterizer r(4, 4);
    r.set_model(Matrix4f::Identity());
    r.set_view(Matrix4f::Identity());
    r.set_projection(Matrix4f::Identity());
    auto v = r.load_positions({{-1,-1,0}, {1,-1,0}, {1,1,0}, {-1,1,0}});
    auto colors = r.load_colors(std::vector<Vector3f>(4, Vector3f::Constant(255)));
    auto draw = [&](const std::vector<Vector3i>& faces, bool aa) {
        r.clear(rst::Buffers::Color | rst::Buffers::Depth);
        r.draw(v, r.load_indices(faces), colors, rst::Primitive::Triangle, false, aa);
        return r.frame_buffer();
    };
    for (int diagonal : {0, 1}) {
        for (int mask = 0; mask < 4; ++mask) {
            Vector3i a(diagonal, diagonal + 1, diagonal + 2);
            Vector3i b(diagonal, diagonal + 2, (diagonal + 3) % 4);
            if (mask & 1) std::swap(a[1], a[2]);
            if (mask & 2) std::swap(b[1], b[2]);
            for (bool aa : {false, true}) {
                auto left = draw({a}, aa), right = draw({b}, aa);
                auto both = draw({a, b}, aa), reversed = draw({b, a}, aa);
                for (int i = 0; i < 16; ++i) {
                    check(std::abs(left[i].x() + right[i].x() - 255) < .001f, "edge ownership");
                    check(std::abs(both[i].x() - 255) < .001f, "missing pixel");
                    check(both[i].isApprox(reversed[i]), "order dependence");
                }
            }
        }
    }
}

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    if (std::string(argv[1]) == "sphere") sphere();
    else if (std::string(argv[1]) == "edges") edges();
    else return 2;
}
