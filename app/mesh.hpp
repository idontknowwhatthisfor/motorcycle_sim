// procedural meshes: everything drawn is built here from code, no model or texture files.
// Axes are the physics' own: z up, and on the bike x forward, y left.
#pragma once
#include "app/gl.hpp"
#include "src/engsim.hpp"
#include "src/math3.hpp"

namespace moto {

using fvec = ::vec3;
using fmat = ::mat4;
inline fvec fv(const v3 &a) { return {float(a.x), float(a.y), float(a.z)}; }
inline fvec operator-(fvec a) { return {-a.x, -a.y, -a.z}; }
inline fvec mixv(fvec a, fvec b, float t) { return a + (b - a) * t; }
inline fvec safeNorm(fvec a) { float l = length(a); return l > 1e-9f ? a * (1.f / l) : fvec{0, 0, 1}; }
inline fmat rotateAboutY(float a) {
    fmat r = identity();
    float c = std::cos(a), s = std::sin(a);
    r.at(0, 0) = c; r.at(0, 2) = s; r.at(2, 0) = -s; r.at(2, 2) = c;
    return r;
}
inline fmat axesMatrix(fvec x, fvec y, fvec z, fvec o) {
    fmat r = identity();
    fvec c[4] = {x, y, z, o};
    for (int k = 0; k < 4; k++) { r.at(0, k) = c[k].x; r.at(1, k) = c[k].y; r.at(2, k) = c[k].z; }
    return r;
}
inline fmat scaling(fvec s) { fmat r = identity(); r.at(0, 0) = s.x; r.at(1, 1) = s.y; r.at(2, 2) = s.z; return r; }
inline fvec dirBy(const fmat &m, fvec d) {
    return {m.at(0, 0) * d.x + m.at(0, 1) * d.y + m.at(0, 2) * d.z, m.at(1, 0) * d.x + m.at(1, 1) * d.y + m.at(1, 2) * d.z,
            m.at(2, 0) * d.x + m.at(2, 1) * d.y + m.at(2, 2) * d.z};
}

// what the surface shader does with a fragment (app/shaders.hpp)
enum matId : std::uint8_t {
    M_PLAIN = 0, M_PAINT = 1, M_METAL = 2, M_CARBON = 3, M_TYRE = 4, M_ROAD = 5, M_GRASS = 6, M_KERB = 7, M_GLASS = 8, M_LIGHT = 9,
    M_LEATHER = 10, M_LEAF = 11, M_GRAVEL = 12, M_DISC = 13, M_SCREEN = 14, M_TEXT = 15, M_RUNOFF = 16, M_LAND = 17, M_CROWD = 18, M_HOT = 19
};

struct paint {
    fvec c{0.5f, 0.5f, 0.5f};   // albedo, sRGB
    float rough = 0.5f, metal = 0.f;
    matId id = M_PLAIN;
};

struct vtx {
    fvec p, n;
    std::uint8_t c[4];
    std::uint8_t m[4];          // roughness, metalness, matId, ambient occlusion
    float u = 0.f, v = 0.f;
};

struct meshData {
    std::vector<vtx> v;
    std::vector<std::uint32_t> i;
    paint now;                  // material of what is added next
    float ao = 1.f;
    fmat at = identity();       // transform applied to what is added

    static std::uint8_t b8(float x) { return static_cast<std::uint8_t>(std::clamp(x, 0.f, 1.f) * 255.f + 0.5f); }
    std::uint32_t add(fvec p, fvec n, float u = 0.f, float w = 0.f) {
        vtx x;
        x.p = transformPoint(at, p);
        x.n = safeNorm(dirBy(at, n));
        x.c[0] = b8(now.c.x); x.c[1] = b8(now.c.y); x.c[2] = b8(now.c.z); x.c[3] = 255;
        x.m[0] = b8(now.rough); x.m[1] = b8(now.metal); x.m[2] = now.id; x.m[3] = b8(ao);
        x.u = u; x.v = w;
        v.push_back(x);
        return static_cast<std::uint32_t>(v.size() - 1);
    }
    void tri(std::uint32_t a, std::uint32_t b, std::uint32_t c) { i.push_back(a); i.push_back(b); i.push_back(c); }
    void quad(std::uint32_t a, std::uint32_t b, std::uint32_t c, std::uint32_t d) { tri(a, b, c); tri(a, c, d); }
    // flat quad a b c d, counter-clockwise from the side it faces
    void face(fvec a, fvec b, fvec c, fvec d) {
        fvec n = safeNorm(cross(b - a, d - a));
        std::uint32_t k = add(a, n, 0, 0);
        add(b, n, 1, 0); add(c, n, 1, 1); add(d, n, 0, 1);
        quad(k, k + 1, k + 2, k + 3);
    }
    void box(fvec lo, fvec hi) {
        fvec p[8];
        for (int k = 0; k < 8; k++) p[k] = {k & 1 ? hi.x : lo.x, k & 2 ? hi.y : lo.y, k & 4 ? hi.z : lo.z};
        face(p[0], p[4], p[6], p[2]); face(p[1], p[3], p[7], p[5]);
        face(p[0], p[1], p[5], p[4]); face(p[2], p[6], p[7], p[3]);
        face(p[0], p[2], p[3], p[1]); face(p[4], p[5], p[7], p[6]);
    }
    // a box between two points, w wide (along side) and h tall
    void beam(fvec a, fvec b, float w, float h, fvec side) {
        fvec d = safeNorm(b - a), s = safeNorm(side - d * dot(side, d)), u = cross(d, s);
        fmat keep = at;
        at = at * axesMatrix(d, s, u, a);
        box({0, -0.5f * w, -0.5f * h}, {length(b - a), 0.5f * w, 0.5f * h});
        at = keep;
    }

    // a grid of points, rows x cols, smooth normals; ring: the columns close on themselves
    std::uint32_t grid(const std::vector<fvec> &p, int rows, int cols, bool ring, bool flip = false) {
        auto P = [&](int r, int c) { return p[static_cast<std::size_t>(std::clamp(r, 0, rows - 1)) * cols + (ring ? (c + cols) % cols : std::clamp(c, 0, cols - 1))]; };
        std::uint32_t base = static_cast<std::uint32_t>(v.size());
        int cc = ring ? cols + 1 : cols;
        float lv = 0.f;
        for (int r = 0; r < rows; r++) {
            if (r > 0) lv += length(P(r, 0) - P(r - 1, 0));
            for (int c = 0; c < cc; c++) {
                fvec du = P(r + 1, c) - P(r - 1, c), dv = P(r, c + 1) - P(r, c - 1);
                fvec n = cross(du, dv);
                if (length(n) < 1e-10f) {  // a pole: lean on the neighbours
                    int rr = r == 0 ? 1 : rows - 2;
                    n = P(r, c) - (P(rr, 0) + P(rr, cols / 2)) * 0.5f;
                }
                add(P(r, c), flip ? -safeNorm(n) : safeNorm(n), static_cast<float>(c) / (cc - 1), lv);
            }
        }
        for (int r = 0; r + 1 < rows; r++)
            for (int c = 0; c + 1 < cc; c++) {
                std::uint32_t a = base + r * cc + c, b = a + 1, d = a + cc, e = d + 1;
                if (flip) quad(a, b, e, d); else quad(a, d, e, b);
            }
        return base;
    }

    // turned on a lathe about the y axis (the wheels' axle): profile points are {radius, y}
    void lathe(const std::vector<std::pair<float, float>> &prof, int segs, bool smooth = true) {
        for (std::size_t k = 0; k + 1 < prof.size(); k++) {
            auto [r0, y0] = prof[k];
            auto [r1, y1] = prof[k + 1];
            auto nrm = [&](std::size_t a, std::size_t b) { float dr = prof[b].first - prof[a].first, dy = prof[b].second - prof[a].second, l = std::hypot(dr, dy) + 1e-9f; return std::pair<float, float>{dy / l, -dr / l}; };
            auto n0 = nrm(k, k + 1), n1 = n0;
            if (smooth && k > 0) { auto q = nrm(k - 1, k); if (q.first * n0.first + q.second * n0.second > 0.6f) n0 = {q.first + n0.first, q.second + n0.second}; }
            if (smooth && k + 2 < prof.size()) { auto q = nrm(k + 1, k + 2), e = nrm(k, k + 1); if (q.first * e.first + q.second * e.second > 0.6f) n1 = {q.first + e.first, q.second + e.second}; }
            std::uint32_t base = static_cast<std::uint32_t>(v.size());
            for (int s = 0; s <= segs; s++) {
                float a = 2.f * PI * s / segs, c = std::cos(a), n = std::sin(a);
                add({r0 * c, y0, r0 * n}, {n0.first * c, n0.second, n0.first * n}, static_cast<float>(s) / segs, y0);
                add({r1 * c, y1, r1 * n}, {n1.first * c, n1.second, n1.first * n}, static_cast<float>(s) / segs, y1);
            }
            for (int s = 0; s < segs; s++) { std::uint32_t a = base + 2 * s; quad(a, a + 1, a + 3, a + 2); }
        }
    }
    // a cylinder between two points
    void rod(fvec a, fvec b, float r0, float r1, int sides = 16, bool caps = true) { tube({a, b}, {r0, r1}, sides, caps); }
    void rod(fvec a, fvec b, float r, int sides = 16, bool caps = true) { rod(a, b, r, r, sides, caps); }

    // a tube through points (straight between them), a radius at each
    void tube(const std::vector<fvec> &p, const std::vector<float> &r, int sides = 16, bool caps = true) {
        std::vector<fvec> g;
        fvec nor{};
        for (std::size_t k = 0; k < p.size(); k++) {
            fvec t = safeNorm(p[std::min(k + 1, p.size() - 1)] - p[k > 0 ? k - 1 : 0]);
            if (k == 0) nor = safeNorm(cross(cross(t, std::fabs(t.z) < 0.9f ? fvec{0, 0, 1} : fvec{1, 0, 0}), t));
            else nor = safeNorm(nor - t * dot(nor, t));
            fvec bin = cross(t, nor);
            for (int s = 0; s < sides; s++) {
                float a = 2.f * PI * s / sides;
                g.push_back(p[k] + (nor * std::cos(a) + bin * std::sin(a)) * r[k]);
            }
        }
        grid(g, static_cast<int>(p.size()), sides, true);
        if (caps) {
            cap(g.data(), sides, false);
            cap(g.data() + g.size() - sides, sides, true);
        }
    }
    void cap(const fvec *ring, int n, bool forward) {
        fvec c{};
        for (int k = 0; k < n; k++) c = c + ring[k];
        c = c * (1.f / n);
        fvec nn = safeNorm(cross(ring[0] - c, ring[n / 4] - c));
        if (!forward) nn = -nn;
        std::uint32_t mid = add(c, nn);
        std::uint32_t f = 0;
        for (int k = 0; k < n; k++) { std::uint32_t id = add(ring[k], nn); if (k == 0) f = id; }
        for (int k = 0; k < n; k++) { if (forward) tri(mid, f + k, f + (k + 1) % n); else tri(mid, f + (k + 1) % n, f + k); }
    }
    void ellipsoid(fvec c, fvec r, int rings = 12, int sides = 18) {
        std::uint32_t base = static_cast<std::uint32_t>(v.size());
        for (int j = 0; j <= rings; j++)
            for (int s = 0; s <= sides; s++) {
                float a = PI * j / rings, b = 2.f * PI * s / sides;
                fvec d{std::sin(a) * std::cos(b), std::sin(a) * std::sin(b), std::cos(a)};
                add({c.x + d.x * r.x, c.y + d.y * r.y, c.z + d.z * r.z}, {d.x / r.x, d.y / r.y, d.z / r.z}, static_cast<float>(s) / sides, static_cast<float>(j) / rings);
            }
        int cc = sides + 1;
        for (int j = 0; j < rings; j++)
            for (int s = 0; s < sides; s++) { std::uint32_t a = base + j * cc + s; quad(a, a + cc, a + cc + 1, a + 1); }
    }
    // a flat outline in the x-z plane given thickness along y, edges rounded a little by shading
    void plate(const std::vector<std::pair<float, float>> &o, float y0, float y1) {
        const int n = static_cast<int>(o.size());
        float area = 0.f;
        for (int k = 0; k < n; k++) area += o[k].first * o[(k + 1) % n].second - o[(k + 1) % n].first * o[k].second;
        std::vector<int> idx(n);
        for (int k = 0; k < n; k++) idx[k] = area > 0 ? k : n - 1 - k;   // counter-clockwise in x-z
        // ear clipping
        std::vector<std::array<int, 3>> t;
        std::vector<int> r = idx;
        auto X = [&](int a, int b, int c) { return (o[b].first - o[a].first) * (o[c].second - o[a].second) - (o[b].second - o[a].second) * (o[c].first - o[a].first); };
        for (int guard = 0; r.size() > 3 && guard < 4000; guard++) {
            bool cut = false;
            for (std::size_t k = 0; k < r.size(); k++) {
                int a = r[(k + r.size() - 1) % r.size()], b = r[k], c = r[(k + 1) % r.size()];
                if (X(a, b, c) <= 0.f) continue;
                bool in = false;
                for (int q : r) if (q != a && q != b && q != c && X(a, b, q) >= 0 && X(b, c, q) >= 0 && X(c, a, q) >= 0) { in = true; break; }
                if (in) continue;
                t.push_back({a, b, c});
                r.erase(r.begin() + static_cast<long>(k));
                cut = true;
                break;
            }
            if (!cut) break;
        }
        if (r.size() == 3) t.push_back({r[0], r[1], r[2]});
        std::uint32_t b0 = static_cast<std::uint32_t>(v.size());
        for (int k = 0; k < n; k++) add({o[k].first, y0, o[k].second}, {0, -1, 0}, o[k].first, o[k].second);
        std::uint32_t b1 = static_cast<std::uint32_t>(v.size());
        for (int k = 0; k < n; k++) add({o[k].first, y1, o[k].second}, {0, 1, 0}, o[k].first, o[k].second);
        for (auto &q : t) { tri(b0 + q[0], b0 + q[1], b0 + q[2]); tri(b1 + q[0], b1 + q[2], b1 + q[1]); }
        for (int k = 0; k < n; k++) {
            int a = idx[k], b = idx[(k + 1) % n];
            fvec A{o[a].first, 0, o[a].second}, B{o[b].first, 0, o[b].second}, d = safeNorm(B - A), nn{d.z, 0, -d.x};
            std::uint32_t q = add({A.x, y0, A.z}, nn);
            add({B.x, y0, B.z}, nn); add({B.x, y1, B.z}, nn); add({A.x, y1, A.z}, nn);
            quad(q, q + 3, q + 2, q + 1);
        }
    }
    void append(const meshData &o) {
        std::uint32_t b = static_cast<std::uint32_t>(v.size());
        v.insert(v.end(), o.v.begin(), o.v.end());
        for (std::uint32_t k : o.i) i.push_back(b + k);
    }
    // the same again on the other side of the bike (y -> -y), from vertex and index `fromV`, `fromI` on
    void mirrorFrom(std::size_t fromV, std::size_t fromI) {
        std::size_t nv = v.size(), ni = i.size();
        std::uint32_t shift = static_cast<std::uint32_t>(nv - fromV);
        for (std::size_t k = fromV; k < nv; k++) { vtx x = v[k]; x.p.y = -x.p.y; x.n.y = -x.n.y; v.push_back(x); }
        for (std::size_t k = fromI; k < ni; k += 3) { i.push_back(i[k] + shift); i.push_back(i[k + 2] + shift); i.push_back(i[k + 1] + shift); }
    }
};

// a smooth curve through points, n samples per span
inline std::vector<fvec> curve(const std::vector<fvec> &p, int n) {
    std::vector<fvec> o;
    for (std::size_t k = 0; k + 1 < p.size(); k++) {
        fvec p0 = k > 0 ? p[k - 1] : p[0] * 2.f - p[1], p1 = p[k], p2 = p[k + 1], p3 = k + 2 < p.size() ? p[k + 2] : p[k + 1] * 2.f - p[k];
        for (int j = 0; j < n; j++) {
            float t = static_cast<float>(j) / n, t2 = t * t, t3 = t2 * t;
            o.push_back((p1 * 2.f + (p2 - p0) * t + (p0 * 2.f - p1 * 5.f + p2 * 4.f - p3) * t2 + (p1 * 3.f - p0 - p2 * 3.f + p3) * t3) * 0.5f);
        }
    }
    o.push_back(p.back());
    return o;
}
// a smooth function through (x, y) pairs in rising x
inline float table(const std::vector<std::pair<float, float>> &t, float x) {
    if (x <= t.front().first) return t.front().second;
    if (x >= t.back().first) return t.back().second;
    std::size_t k = 0;
    while (t[k + 1].first < x) k++;
    auto slope = [&](std::size_t i) {  // monotone-ish tangents
        if (i == 0) return (t[1].second - t[0].second) / (t[1].first - t[0].first);
        if (i + 1 == t.size()) return (t[i].second - t[i - 1].second) / (t[i].first - t[i - 1].first);
        float a = (t[i].second - t[i - 1].second) / (t[i].first - t[i - 1].first), b = (t[i + 1].second - t[i].second) / (t[i + 1].first - t[i].first);
        return a * b <= 0.f ? 0.f : 2.f * a * b / (a + b);
    };
    float h = t[k + 1].first - t[k].first, s = (x - t[k].first) / h, m0 = slope(k) * h, m1 = slope(k + 1) * h;
    float s2 = s * s, s3 = s2 * s;
    return (2 * s3 - 3 * s2 + 1) * t[k].second + (s3 - 2 * s2 + s) * m0 + (-2 * s3 + 3 * s2) * t[k + 1].second + (s3 - s2) * m1;
}

class gpuMesh {
public:
    gpuMesh() = default;
    gpuMesh(const gpuMesh &) = delete;
    gpuMesh &operator=(const gpuMesh &) = delete;
    gpuMesh(gpuMesh &&o) noexcept { *this = std::move(o); }
    gpuMesh &operator=(gpuMesh &&o) noexcept { std::swap(vao, o.vao); std::swap(vbo, o.vbo); std::swap(ibo, o.ibo); std::swap(count, o.count); std::swap(inst, o.inst); return *this; }
    GLuint vao = 0, vbo = 0, ibo = 0, inst = 0;
    GLsizei count = 0;

    void upload(const meshData &d, GLenum usage = GL_STATIC_DRAW) {
        if (!vao) {
            glGenVertexArrays(1, &vao);
            glGenBuffers(1, &vbo);
            glGenBuffers(1, &ibo);
        }
        glBindVertexArray(vao);
        glBindBuffer(GL_ARRAY_BUFFER, vbo);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(d.v.size() * sizeof(vtx)), d.v.data(), usage);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ibo);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, static_cast<GLsizeiptr>(d.i.size() * 4), d.i.data(), usage);
        const GLsizei st = sizeof(vtx);
        auto off = [](std::size_t o) { return reinterpret_cast<void *>(o); };
        glEnableVertexAttribArray(0); glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, st, off(0));
        glEnableVertexAttribArray(1); glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, st, off(12));
        glEnableVertexAttribArray(2); glVertexAttribPointer(2, 4, GL_UNSIGNED_BYTE, GL_TRUE, st, off(24));
        glEnableVertexAttribArray(3); glVertexAttribPointer(3, 4, GL_UNSIGNED_BYTE, GL_FALSE, st, off(28));
        glEnableVertexAttribArray(4); glVertexAttribPointer(4, 2, GL_FLOAT, GL_FALSE, st, off(32));
        glBindVertexArray(0);
        count = static_cast<GLsizei>(d.i.size());
    }
    // per-instance: x y z and a turn about z, then scale and a random number
    struct instance { float x, y, z, turn, scale, rnd, tall, pad; };
    void instances(const std::vector<instance> &d) {
        if (!inst) glGenBuffers(1, &inst);
        glBindVertexArray(vao);
        glBindBuffer(GL_ARRAY_BUFFER, inst);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(d.size() * sizeof(instance)), d.data(), GL_STATIC_DRAW);
        for (int k = 0; k < 2; k++) {
            glEnableVertexAttribArray(5 + k);
            glVertexAttribPointer(5 + k, 4, GL_FLOAT, GL_FALSE, sizeof(instance), reinterpret_cast<void *>(static_cast<std::size_t>(16 * k)));
            glVertexAttribDivisor(5 + k, 1);
        }
        glBindVertexArray(0);
    }
    void draw() const { glBindVertexArray(vao); glDrawElements(GL_TRIANGLES, count, GL_UNSIGNED_INT, nullptr); }
    // instances first .. first + n of the buffer
    void drawInstances(int first, int n) const {
        glBindVertexArray(vao);
        glBindBuffer(GL_ARRAY_BUFFER, inst);
        for (int k = 0; k < 2; k++)
            glVertexAttribPointer(5 + k, 4, GL_FLOAT, GL_FALSE, sizeof(instance), reinterpret_cast<void *>(static_cast<std::size_t>(16 * k) + static_cast<std::size_t>(first) * sizeof(instance)));
        glDrawElementsInstanced(GL_TRIANGLES, count, GL_UNSIGNED_INT, nullptr, n);
    }
};

}  // namespace moto
