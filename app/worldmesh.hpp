// the circuit and the land as meshes, built from the same heights the tyres feel (src/track.hpp)
#pragma once
#include "app/renderer.hpp"
#include "app/text.hpp"
#include "src/track.hpp"

namespace moto {

class worldMesh {
public:
    struct chunk { gpuMesh mesh; v3 c; double r = 0; bool shadow = true; double far = 1e9; };
    std::vector<chunk> chunks;
    enum { CYPRESS, PINE, BROAD, KINDS };
    gpuMesh tree[KINDS][2];
    struct tile { v3 c; double r; int first[KINDS], n[KINDS]; };
    std::vector<tile> tiles;
    std::size_t triangles = 0, trees = 0;

    void build(const track &t, const fontAtlas &font) {
        road(t);
        terrain(t);
        barriers(t, font);
        buildings(t, font);
        forest(t);
        mountains(t);
    }

    void draw(renderer3d &r) const {
        for (const chunk &c : chunks) {
            if (r.shadowPass && (!c.shadow || r.cascade == 0)) continue;
            if (!r.wants(c.c, c.r) || norm(c.c - r.cam.eye) - c.r > c.far) continue;
            r.drawWorld(c.mesh);
        }
        for (const tile &q : tiles) {
            if (r.shadowPass && r.cascade == 0) continue;
            if (!r.wants(q.c, q.r)) continue;
            double d = norm(q.c - r.cam.eye) - q.r;
            int lod = d < 130.0 ? 0 : 1;
            if (r.shadowPass) lod = 1;
            for (int k = 0; k < KINDS; k++) if (q.n[k] > 0) r.drawWorldInstances(tree[k][lod], q.first[k], q.n[k]);
        }
    }

private:
    void push(meshData &m, bool shadow, double far = 1e9) {
        if (m.i.empty()) return;
        fvec lo{1e9f, 1e9f, 1e9f}, hi{-1e9f, -1e9f, -1e9f};
        for (const vtx &v : m.v) { lo = {std::min(lo.x, v.p.x), std::min(lo.y, v.p.y), std::min(lo.z, v.p.z)}; hi = {std::max(hi.x, v.p.x), std::max(hi.y, v.p.y), std::max(hi.z, v.p.z)}; }
        chunk c;
        c.c = {0.5 * (lo.x + hi.x), 0.5 * (lo.y + hi.y), 0.5 * (lo.z + hi.z)};
        c.r = 0.5 * length(hi - lo);
        c.shadow = shadow;
        c.far = far;
        c.mesh.upload(m);
        triangles += m.i.size() / 3;
        chunks.push_back(std::move(c));
        m = meshData{};
    }
    static paint grassPaint(bool near) { return near ? paint{{0.345f, 0.405f, 0.225f}, 0.95f, 0.f, M_GRASS} : paint{{0.365f, 0.405f, 0.245f}, 0.95f, 0.f, M_LAND}; }

    void road(const track &t) {
        const int every = 2, rows = static_cast<int>(t.samples.size()) / every, SIDE = 9, COLS = 7 + 2 * SIDE;
        std::vector<float> lat(static_cast<std::size_t>(rows) * COLS);
        std::vector<fvec> pos(lat.size()), nor(lat.size());
        auto W = [&](int r, int c) -> std::size_t { return static_cast<std::size_t>(((r % rows) + rows) % rows) * COLS + c; };
        for (int r = 0; r < rows; r++) {
            const trackSample &a = t.samples[static_cast<std::size_t>(r) * every];
            double h = a.half, K = track::KERB;
            double off[SIDE] = {0.02, 0.35, 0.65, K, K + 0.5, 4.0, 0, 0, 0};
            for (int c = 0; c < COLS; c++) {
                int side = c < SIDE ? -1 : c >= COLS - SIDE ? 1 : 0;
                double l;
                if (side == 0) l = h * (c - SIDE - 3) / 3.0;
                else {
                    int k = side < 0 ? SIDE - 1 - c : c - (COLS - SIDE);
                    double wall = (side < 0 ? a.wallL : a.wallR) - h;
                    double o = k < 6 ? off[k] : k == 6 ? lerpd(4.0, wall - 3.5, 0.5) : k == 7 ? wall - 3.5 : wall + 2.0;
                    l = side * (h + o);
                }
                lat[W(r, c)] = float(l);
                double x = a.x + a.ty * l, y = a.y - a.tx * l;
                int hint = r * every;
                pos[W(r, c)] = {float(x), float(y), float(t.height(x, y, hint))};
            }
        }
        for (int r = 0; r < rows; r++)
            for (int c = 0; c < COLS; c++) {
                fvec du = pos[W(r + 1, c)] - pos[W(r - 1, c)], dv = pos[W(r, std::min(c + 1, COLS - 1))] - pos[W(r, std::max(c - 1, 0))];
                nor[W(r, c)] = safeNorm(cross(dv, du));
                if (nor[W(r, c)].z < 0) nor[W(r, c)] = -nor[W(r, c)];
            }
        meshData m;
        for (int r = 0; r < rows; r++) {
            const trackSample &a = t.samples[static_cast<std::size_t>(r) * every], &b = t.sample((r + 1) * every);
            float s0 = float(a.s), s1 = float(a.s + every * t.step);
            for (int c = 0; c + 1 < COLS; c++) {
                int side = c < SIDE ? -1 : c + 1 >= COLS - SIDE ? 1 : 0;
                double mid = 0.5 * (lat[W(r, c)] + lat[W(r, c + 1)]);
                surface sf = track::surfaceOf(a, mid);
                if (side == 0 || std::fabs(mid) < a.half + 0.02) sf = surface::asphalt;
                paint p;
                switch (sf) {
                case surface::asphalt: p = {{0.292f, 0.288f, 0.286f}, 0.f, 0.f, M_ROAD}; break;
                case surface::kerb: p = {{1, 1, 1}, 0.6f, 0.f, M_KERB}; break;
                case surface::runoff: p = {{0.37f, 0.37f, 0.38f}, 0.85f, 0.f, M_RUNOFF}; break;
                case surface::gravel: p = {{0.70f, 0.63f, 0.52f}, 0.95f, 0.f, M_GRAVEL}; break;
                default: p = grassPaint(true);
                }
                m.now = p;
                auto put = [&](int rr, int cc, const trackSample &q, float s) {
                    if (sf == surface::asphalt) {  // the shader reads the racing line and the width from these
                        m.now.rough = float(q.line / 16.0 + 0.5);
                        m.now.metal = float(q.half / 16.0);
                        m.ao = float(clampd(0.35 + 1.2 * smooth01(std::fabs(q.k) * 90.0) + (q.vLine < 60 ? 0.2 : 0.0), 0.0, 1.0));
                    } else m.ao = 1.f;
                    return m.add(pos[W(rr, cc)], nor[W(rr, cc)], lat[W(rr, cc)], s);
                };
                std::uint32_t k = put(r, c, a, s0);
                put(r, c + 1, a, s0);
                put(r + 1, c + 1, b, s1);
                put(r + 1, c, b, s1);
                m.quad(k, k + 1, k + 2, k + 3);
            }
            if (r % 48 == 47 || r + 1 == rows) push(m, false);
        }
    }

    void terrain(const track &t) {
        const double C = 128.0;
        int nx = static_cast<int>((t.x1 - t.x0) / C), ny = static_cast<int>((t.y1 - t.y0) / C);
        for (int cy = 0; cy < ny; cy++)
            for (int cx = 0; cx < nx; cx++) {
                double bx = t.x0 + cx * C, by = t.y0 + cy * C;
                track::place mid = t.locate(bx + C / 2, by + C / 2, -1);
                const trackSample &ms = t.samples[mid.i];
                double d = std::hypot(ms.x - bx - C / 2, ms.y - by - C / 2);
                int n = d < 170.0 ? 32 : d < 600.0 ? 12 : 8;
                double q = C / n;
                auto H = [&](double x, double y) {
                    int h = -1;
                    track::place p = t.locate(x, y, h);
                    const trackSample &a = t.samples[p.i];
                    double z = t.height(x, y, h);
                    if (std::hypot(a.x - x, a.y - y) < 80.0) {  // out of sight under the road's own mesh
                        double in = std::min(p.lat + a.wallL, a.wallR - p.lat) - 0.5;
                        z -= 0.9 * smooth01(in / 4.0);
                    }
                    return z;
                };
                meshData m;
                m.now = grassPaint(false);
                for (int j = 0; j <= n; j++)
                    for (int i = 0; i <= n; i++) {
                        double x = bx + i * q, y = by + j * q, e = std::min(q, 8.0);
                        double z = H(x, y);
                        int h = -1;
                        double gx = (t.height(x + e, y, h) - t.height(x - e, y, h)) / (2 * e), gy = (t.height(x, y + e, h) - t.height(x, y - e, h)) / (2 * e);
                        m.add({float(x), float(y), float(z)}, {float(-gx), float(-gy), 1.f}, float(x), float(y));
                    }
                for (int j = 0; j < n; j++)
                    for (int i = 0; i < n; i++) {
                        std::uint32_t a = static_cast<std::uint32_t>(j * (n + 1) + i), w = static_cast<std::uint32_t>(n + 1);
                        m.quad(a, a + 1, a + w + 1, a + w);
                    }
                // skirts hide the seams between fine and coarse squares
                auto skirt = [&](int i0, int j0, int di, int dj) {
                    for (int k = 0; k < n; k++) {
                        std::uint32_t a = static_cast<std::uint32_t>((j0 + dj * k) * (n + 1) + i0 + di * k), b = static_cast<std::uint32_t>((j0 + dj * (k + 1)) * (n + 1) + i0 + di * (k + 1));
                        vtx va = m.v[a], vb = m.v[b];
                        va.p.z -= 3.f; vb.p.z -= 3.f;
                        m.v.push_back(va); m.v.push_back(vb);
                        std::uint32_t c = static_cast<std::uint32_t>(m.v.size() - 2);
                        m.quad(a, b, c + 1, c);
                    }
                };
                skirt(0, 0, 1, 0); skirt(0, n, 1, 0); skirt(0, 0, 0, 1); skirt(n, 0, 0, 1);
                push(m, d < 600.0);
            }
    }

    // the land's far edge, rising into hazy ranges
    void mountains(const track &t) {
        meshData m;
        m.now = {{0.33f, 0.39f, 0.25f}, 0.95f, 0.f, M_LAND};
        const int A = 160, R = 14;
        double cx = 0.5 * (t.x0 + t.x1), cy = 0.5 * (t.y0 + t.y1);
        std::vector<fvec> g;
        for (int r = 0; r < R; r++)
            for (int a = 0; a < A; a++) {
                double th = 2 * PI_D * a / A, f = static_cast<double>(r) / (R - 1), rad = 2150.0 + 5600.0 * f;
                double x = cx + rad * std::cos(th) * 1.05, y = cy + rad * std::sin(th);
                double n = 0.5 + 0.28 * std::sin(th * 5 + 1.1) + 0.2 * std::sin(th * 11 + 2.3 + f * 2) + 0.16 * std::sin(th * 23 + f * 5) + 0.1 * std::sin(th * 47 + f * 9);
                double edge = t.landHeight(clampd(x, t.x0 + 20, t.x1 - 20), clampd(y, t.y0 + 20, t.y1 - 20));
                double z = r == 0 ? edge - 40.0 : lerpd(edge - 10.0, 90.0 + 620.0 * std::max(0.0, n) * std::sin(std::min(1.0, f * 1.15) * 1.9), smooth01(f * 1.6));
                g.push_back({float(x), float(y), float(z)});
            }
        m.grid(g, R, A, true);
        for (vtx &v : m.v) if (v.n.z < 0) v.n = -v.n;
        push(m, false);
    }

    void barriers(const track &t, const fontAtlas &font) {
        static const char *ADS[] = {"TWIN PULSE", "90\xB0 V4", "ENGINE SIMULATOR", "VALLE ROSSA", "14000 RPM", "1103 cc", "DESMO", "40 kHz"};
        static const fvec BG[] = {{0.72f, 0.05f, 0.05f}, {0.93f, 0.93f, 0.91f}, {0.07f, 0.08f, 0.10f}, {0.93f, 0.74f, 0.08f}, {0.08f, 0.22f, 0.48f}};
        const int m = static_cast<int>(t.samples.size());
        auto at = [&](double s, double lat, double up) { trackSample a = t.at(s); double x = a.x + a.ty * lat, y = a.y - a.tx * lat; int h = static_cast<int>(a.s / t.step); return fvec{float(x), float(y), float(t.height(x, y, h) + up)}; };
        for (int side : {-1, 1}) {
            meshData g;
            for (int i = 0; i < m; i += 4) {
                double s = i * t.step, s2 = s + 4 * t.step;
                trackSample a = t.at(s), b = t.at(s2);
                double l0 = side * ((side < 0 ? a.wallL : a.wallR) + 0.35), l1 = side * ((side < 0 ? b.wallL : b.wallR) + 0.35);
                bool trap = (side < 0 ? a.gravelL : a.gravelR) > 0.5, pit = side > 0 && a.s > 330 && a.s < 830;
                fvec p0 = at(s, l0, 0), p1 = at(s2, l1, 0), up{0, 0, 1}, dir = safeNorm(p1 - p0), in = safeNorm(cross(dir, up)) * float(-side);
                if (side > 0) in = safeNorm(cross(up, dir)); else in = safeNorm(cross(dir, up));
                if (pit) {          // the pit wall: concrete with a fence on it
                    g.now = {{0.66f, 0.66f, 0.64f}, 0.85f, 0.f, M_PLAIN};
                    g.beam(p0 + up * 0.50f, p1 + up * 0.50f, 0.28f, 1.10f, in);
                    if ((i / 4) % 1 == 0) { g.now = {{0.35f, 0.36f, 0.38f}, 0.5f, 0.6f, M_PLAIN}; g.beam(p0 + up * 1.0f, p0 + up * 2.6f, 0.05f, 0.05f, in); g.beam(p0 + up * 2.6f, p1 + up * 2.6f, 0.04f, 0.04f, in); g.beam(p0 + up * 1.8f, p1 + up * 1.8f, 0.03f, 0.03f, in); }
                } else if (trap) {  // air fence on the outside of the corners
                    g.now = {(i / 4) % 2 ? fvec{0.80f, 0.80f, 0.78f} : fvec{0.70f, 0.07f, 0.06f}, 0.55f, 0.f, M_PLAIN};
                    g.beam(p0 + up * 0.55f, p1 + up * 0.55f - dir * 0.06f, 0.70f, 1.15f, in);
                } else {            // two-wave steel rail on posts
                    g.now = {{0.62f, 0.64f, 0.66f}, 0.42f, 0.85f, M_METAL};
                    const float Z[7] = {0.30f, 0.36f, 0.44f, 0.50f, 0.56f, 0.64f, 0.70f}, D[7] = {0.02f, 0.09f, 0.09f, 0.02f, 0.09f, 0.09f, 0.02f};
                    for (int k = 0; k < 6; k++) g.face(p0 + up * Z[k] + in * D[k], p1 + up * Z[k] + in * D[k], p1 + up * Z[k + 1] + in * D[k + 1], p0 + up * Z[k + 1] + in * D[k + 1]);
                    g.now = {{0.40f, 0.41f, 0.42f}, 0.6f, 0.6f, M_METAL};
                    g.beam(p0 - up * 0.2f - in * 0.04f, p0 + up * 0.72f - in * 0.04f, 0.10f, 0.06f, dir);
                }
                // hoardings here and there
                if (i % 12 == 0 && !trap && std::sin(s * 0.0083 + side) > 0.15 && std::fabs(a.k) < 0.012) {
                    int ad = (i / 12 + (side > 0 ? 3 : 0)) % 8, bg = (i / 12 * 7 + side + 1) % 5;
                    fvec q0 = at(s + 0.4, l0 + side * 0.55, 0.25), q1 = at(s + 11.4, side * ((side < 0 ? t.at(s + 11.4).wallL : t.at(s + 11.4).wallR) + 0.9), 0.25);
                    if (side > 0) std::swap(q0, q1);   // read from the road: left to right
                    fvec r = safeNorm(q1 - q0), n = safeNorm(cross(r, up));
                    if (pit) { q0 = q0 + n * 0.80f + up * 0.0f; q1 = q1 + n * 0.80f; }
                    g.now = {BG[bg], 0.6f, 0.f, M_PLAIN};
                    g.face(q0, q1, q1 + up * 0.95f, q0 + up * 0.95f);
                    g.now = {bg == 1 || bg == 3 ? fvec{0.05f, 0.05f, 0.06f} : fvec{0.94f, 0.94f, 0.92f}, 0.6f, 0.f, M_TEXT};
                    font.write(g, ADS[ad], (q0 + q1) * 0.5f + n * 0.02f + up * 0.24f, r, up, 0.50f, 0.5f, 5);
                }
                if (i % 160 == 156 || i + 4 >= m) push(g, true, 900.0);
            }
        }
        // braking boards before the corners that need them
        meshData g;
        for (const corner &c : t.corners) {
            if (c.radius > 110.0) continue;
            for (int d : {300, 200, 100}) {
                double s = c.s0 - d * 0.5;       // in half-hundreds: a bike's braking zones
                trackSample a = t.at(s);
                if (std::fabs(a.k) > 0.004) continue;
                int side = c.right ? -1 : 1;
                fvec p = at(s, side * (a.half + 4.5), 0), up{0, 0, 1}, dir{float(a.tx), float(a.ty), 0}, r{float(a.ty), float(-a.tx), 0};
                g.now = {{0.93f, 0.93f, 0.91f}, 0.6f, 0.f, M_PLAIN};
                g.beam(p, p + up * 0.5f, 0.05f, 0.05f, r);
                g.beam(p + up * 0.9f - dir * 0.02f - r * 0.55f, p + up * 0.9f - dir * 0.02f + r * 0.55f, 0.04f, 0.8f, dir);
                g.now = {{0.04f, 0.04f, 0.05f}, 0.6f, 0.f, M_TEXT};
                font.write(g, std::to_string(d / 2), p + up * 0.68f - dir * 0.045f, r, up, 0.44f, 0.5f, 5);
            }
        }
        push(g, true, 700.0);
    }

    void buildings(const track &t, const fontAtlas &font) {
        auto frame = [&](double s, double lat) {  // x along the track, y to its left, z up
            trackSample a = t.at(s);
            double x = a.x + a.ty * lat, y = a.y - a.tx * lat;
            int h = static_cast<int>(a.s / t.step);
            return axesMatrix({float(a.tx), float(a.ty), 0}, {float(-a.ty), float(a.tx), 0}, {0, 0, 1}, {float(x), float(y), float(t.height(x, y, h))});
        };
        const paint WHITE{{0.84f, 0.84f, 0.82f}, 0.7f, 0.f, M_PLAIN}, DARK{{0.10f, 0.11f, 0.13f}, 0.4f, 0.f, M_PLAIN}, RED{{0.70f, 0.05f, 0.04f}, 0.45f, 0.f, M_PLAIN},
            GLASS{{0.06f, 0.09f, 0.12f}, 0.06f, 0.f, M_PAINT}, STEEL{{0.55f, 0.57f, 0.60f}, 0.4f, 0.8f, M_METAL}, CONC{{0.60f, 0.59f, 0.56f}, 0.9f, 0.f, M_PLAIN};
        // the pits: garages, a glazed floor above, a roof that oversails
        for (int part = 0; part < 4; part++) {
            meshData g;
            g.at = frame(400.0 + part * 88.0, 36.0);
            g.now = CONC;  g.box({-42, -12, -2}, {42, 15, 0.12f});
            g.now = WHITE; g.box({-42, -12, 0.12f}, {42, 0, 9.0f});
            g.now = DARK;  for (int k = 0; k < 10; k++) g.box({-40.0f + k * 8.2f, -0.2f, 0.12f}, {-34.4f + k * 8.2f, 0.06f, 3.6f});
            g.now = RED;   g.box({-42, 0.0f, 3.9f}, {42, 0.25f, 4.7f});
            g.now = GLASS; g.box({-41.5f, 0.0f, 5.2f}, {41.5f, 0.10f, 7.9f});
            g.now = STEEL; for (int k = 0; k <= 20; k++) g.box({-41.6f + k * 4.15f, 0.05f, 5.1f}, {-41.5f + k * 4.15f, 0.2f, 8.0f});
            g.now = WHITE; g.box({-43, -13, 9.0f}, {43, 4.5f, 9.5f});
            g.now = {{0.95f, 0.95f, 0.93f}, 0.6f, 0.f, M_TEXT};
            font.write(g, part % 2 ? "VALLE ROSSA" : "CIRCUITO", {0, 0.27f, 4.02f}, {-1, 0, 0}, {0, 0, 1}, 0.52f, 0.5f, 5);
            push(g, true, 2500.0);
        }
        // grandstands
        auto stand = [&](double s, double lat, float len, int rows) {
            meshData g;
            g.at = frame(s, lat);
            float d = lat > 0 ? -1.f : 1.f;       // facing the road: +y toward it for a stand on the right
            g.at = g.at * (d > 0 ? rotateZ(PI) : identity());
            g.now = CONC;
            for (int r = 0; r < rows; r++) {
                float y = -r * 0.9f, z = 1.4f + r * 0.48f;
                g.now = CONC; g.box({-len / 2, y - 0.9f, -2}, {len / 2, y, z});
                g.now = {{0.30f, 0.32f, 0.36f}, 0.9f, 0.f, M_CROWD};
                std::uint32_t k = g.add({-len / 2, y - 0.35f, z}, {0, 1, 0.2f}, 0, float(r * 3));
                g.add({len / 2, y - 0.35f, z}, {0, 1, 0.2f}, len / 0.62f, float(r * 3));
                g.add({len / 2, y - 0.45f, z + 1.15f}, {0, 1, 0.2f}, len / 0.62f, float(r * 3 + 1));
                g.add({-len / 2, y - 0.45f, z + 1.15f}, {0, 1, 0.2f}, 0, float(r * 3 + 1));
                g.quad(k, k + 1, k + 2, k + 3);
            }
            float back = -rows * 0.9f, top = 1.4f + rows * 0.48f + 4.2f;
            g.now = STEEL;
            for (float x = -len / 2 + 1; x < len / 2; x += 9.5f) {
                g.rod({x, back, 0}, {x, back, top}, 0.16f, 8, false);
                g.rod({x, back, top - 0.2f}, {x, 0.5f, top + 1.1f}, 0.10f, 8, false);
            }
            g.now = WHITE;
            g.face({-len / 2, 1.6f, top + 1.3f}, {len / 2, 1.6f, top + 1.3f}, {len / 2, back - 1, top}, {-len / 2, back - 1, top});
            g.now = RED; g.box({-len / 2, 1.5f, top + 0.7f}, {len / 2, 1.62f, top + 1.5f});
            g.now = RED; g.box({-len / 2, 0.02f, 0.0f}, {len / 2, 0.12f, 1.35f});
            g.now = {{0.95f, 0.95f, 0.93f}, 0.6f, 0.f, M_TEXT};
            for (float x = -len / 2 + 12; x < len / 2 - 6; x += 24) font.write(g, "VALLE ROSSA", {x, 0.15f, 0.42f}, {-1, 0, 0}, {0, 0, 1}, 0.5f, 0.5f, 5);
            push(g, true, 2500.0);
        };
        stand(480, -34, 110, 18);
        stand(620, -34, 110, 18);
        stand(1105, -62, 70, 14);
        stand(1700, -62, 80, 16);
        stand(2655, 62, 70, 14);
        stand(5110, -60, 80, 14);
        // the gantry over the line
        {
            meshData g;
            g.at = frame(t.startS + 6.0, 0);
            g.now = STEEL;
            for (float y : {-11.5f, 11.5f}) for (float x : {-0.5f, 0.5f}) g.rod({x, y, -1}, {x, y, 7.6f}, 0.14f, 10, true);
            g.now = DARK; g.box({-0.55f, -12.2f, 6.1f}, {0.55f, 12.2f, 7.7f});
            g.now = {{0.95f, 0.95f, 0.93f}, 0.6f, 0.f, M_TEXT};
            font.write(g, "CIRCUITO VALLE ROSSA", {-0.57f, 0, 6.55f}, {0, -1, 0}, {0, 0, 1}, 0.72f, 0.5f, 5);
            g.now = {{0.9f, 0.04f, 0.02f}, 0.4f, 0.f, M_LIGHT};
            for (int k = 0; k < 5; k++) g.box({-0.60f, 2.0f - k * 1.0f - 0.18f, 5.60f}, {-0.50f, 2.0f - k * 1.0f + 0.18f, 5.95f});
            push(g, true, 2500.0);
        }
        // a footbridge on the climb to the hairpin
        {
            meshData g;
            g.at = frame(2160, 0);
            g.now = {{0.90f, 0.74f, 0.08f}, 0.5f, 0.f, M_PLAIN};
            g.box({-1.6f, -24, 6.4f}, {1.6f, 24, 8.4f});
            g.now = CONC; for (float y : {-24.f, 24.f}) g.box({-2.0f, y - 1.2f, -4}, {2.0f, y + 1.2f, 8.2f});
            g.now = {{0.05f, 0.05f, 0.06f}, 0.6f, 0.f, M_TEXT};
            font.write(g, "DESMOSEDICI  STRADALE", {-1.62f, 0, 6.95f}, {0, -1, 0}, {0, 0, 1}, 0.95f, 0.5f, 5);
            push(g, true, 2500.0);
        }
        // marshals' posts
        meshData g;
        for (const corner &c : t.corners) {
            g.at = frame(c.s0 - 12.0, (c.right ? -1 : 1) * ((c.right ? t.at(c.s0 - 12).wallL : t.at(c.s0 - 12).wallR) + 3.0));
            g.now = {{0.90f, 0.42f, 0.06f}, 0.6f, 0.f, M_PLAIN}; g.box({-1.2f, -1.2f, -0.5f}, {1.2f, 1.2f, 1.3f});
            g.now = WHITE; g.box({-1.4f, -1.4f, 2.5f}, {1.4f, 1.4f, 2.65f});
            for (float x : {-1.1f, 1.1f}) for (float y : {-1.1f, 1.1f}) g.box({x - 0.05f, y - 0.05f, 1.3f}, {x + 0.05f, y + 0.05f, 2.5f});
        }
        g.at = identity();
        push(g, true, 900.0);
    }

    static void blob(meshData &m, fvec c, fvec r, int rings, int sides, unsigned seed) {
        std::uint32_t base = static_cast<std::uint32_t>(m.v.size());
        std::mt19937 rng(seed);
        std::uniform_real_distribution<float> U(0.80f, 1.14f);
        int cc = sides + 1;
        std::vector<float> k(static_cast<std::size_t>(rings + 1) * cc);
        for (int j = 0; j <= rings; j++) { for (int s = 0; s < sides; s++) k[static_cast<std::size_t>(j) * cc + s] = U(rng); k[static_cast<std::size_t>(j) * cc + sides] = k[static_cast<std::size_t>(j) * cc]; }
        for (int j = 0; j <= rings; j++)
            for (int s = 0; s <= sides; s++) {
                float a = PI * j / rings, b = 2.f * PI * s / sides, w = j == 0 || j == rings ? 1.f : k[static_cast<std::size_t>(j) * cc + s];
                fvec d{std::sin(a) * std::cos(b), std::sin(a) * std::sin(b), std::cos(a)};
                m.ao = 0.45f + 0.55f * std::clamp(0.5f + 0.5f * d.z, 0.f, 1.f);
                m.add({c.x + d.x * r.x * w, c.y + d.y * r.y * w, c.z + d.z * r.z * w}, d, d.x, d.z);
            }
        m.ao = 1.f;
        for (int j = 0; j < rings; j++)
            for (int s = 0; s < sides; s++) { std::uint32_t a = base + j * cc + s; m.quad(a, a + cc, a + cc + 1, a + 1); }
    }

    void forest(const track &t) {
        const paint BARK{{0.30f, 0.23f, 0.17f}, 0.95f, 0.f, M_PLAIN};
        for (int lod = 0; lod < 2; lod++) {
            meshData c, p, b;
            int R = lod ? 4 : 9, S = lod ? 6 : 12;
            c.now = BARK; c.rod({0, 0, -0.5f}, {0, 0, 1.6f}, 0.16f, 0.13f, 5, false);
            c.now = {{0.17f, 0.25f, 0.13f}, 0.9f, 0.f, M_LEAF};
            blob(c, {0, 0, 5.6f}, {1.05f, 1.05f, 5.0f}, R + 3, S, 3);
            p.now = BARK; p.tube({{0, 0, -0.5f}, {0.15f, 0, 3.0f}, {0.0f, 0.1f, 7.2f}}, {0.28f, 0.22f, 0.15f}, lod ? 4 : 7, false);
            p.now = {{0.20f, 0.30f, 0.14f}, 0.9f, 0.f, M_LEAF};
            const float P[6][5] = {{0, 0, 8.4f, 3.4f, 1.5f}, {1.9f, 0.8f, 7.9f, 2.2f, 1.1f}, {-1.7f, 1.2f, 8.1f, 2.2f, 1.1f}, {0.3f, -2.1f, 7.8f, 2.2f, 1.1f}, {-1.3f, -1.4f, 8.7f, 1.8f, 1.1f}, {0.9f, 1.5f, 9.1f, 1.9f, 1.0f}};
            for (int k = 0; k < (lod ? 2 : 6); k++) blob(p, {P[k][0], P[k][1], P[k][2]}, {P[k][3] * (lod ? 1.15f : 1.f), P[k][3] * (lod ? 1.15f : 1.f), P[k][4]}, R - 1, S, 20u + k);
            b.now = BARK; b.tube({{0, 0, -0.5f}, {0.1f, 0.05f, 2.2f}, {0, 0, 4.2f}}, {0.26f, 0.20f, 0.12f}, lod ? 4 : 7, false);
            b.now = {{0.26f, 0.37f, 0.15f}, 0.9f, 0.f, M_LEAF};
            const float B[7][4] = {{0, 0, 5.6f, 2.5f}, {1.5f, 0.5f, 4.8f, 1.8f}, {-1.4f, 0.9f, 4.9f, 1.8f}, {0.2f, -1.6f, 4.7f, 1.8f}, {0.7f, 0.9f, 6.9f, 1.6f}, {-0.9f, -0.6f, 6.7f, 1.7f}, {0.4f, 1.5f, 5.2f, 1.6f}};
            for (int k = 0; k < (lod ? 2 : 7); k++) blob(b, {B[k][0], B[k][1], B[k][2]}, {B[k][3] * (lod ? 1.12f : 1.f), B[k][3] * (lod ? 1.12f : 1.f), B[k][3] * 0.86f}, R - 1, S, 40u + k);
            tree[CYPRESS][lod].upload(c);
            tree[PINE][lod].upload(p);
            tree[BROAD][lod].upload(b);
        }
        const double C = 160.0;
        int nx = static_cast<int>((t.x1 - t.x0) / C), ny = static_cast<int>((t.y1 - t.y0) / C);
        std::mt19937 rng(11);
        std::uniform_real_distribution<double> U(0.0, 1.0);
        auto wood = [](double x, double y) { return std::sin(x * 0.0061 + 1.3) * std::sin(y * 0.0073 + 0.4) + 0.6 * std::sin(x * 0.017 + y * 0.011) * std::sin(y * 0.019 - x * 0.007 + 2.0); };
        std::vector<gpuMesh::instance> all;
        for (int cy = 0; cy < ny; cy++)
            for (int cx = 0; cx < nx; cx++) {
                std::vector<gpuMesh::instance> kind[KINDS];
                double zSum = 0;
                int n = 0;
                for (int k = 0; k < 64; k++) {
                    double x = t.x0 + (cx + U(rng)) * C, y = t.y0 + (cy + U(rng)) * C, r1 = U(rng), r2 = U(rng), r3 = U(rng);
                    track::place p = t.locate(x, y, -1);
                    const trackSample &a = t.samples[p.i];
                    double d = std::hypot(a.x - x, a.y - y), clear = std::min(p.lat + a.wallL, a.wallR - p.lat);
                    if (d < 90.0 && clear > -7.0) continue;
                    if (a.s > 300 && a.s < 900 && p.lat > 0 && p.lat < 95) continue;    // the pits
                    if (d < 100.0 && (a.s < 800 || a.s > 5000) && a.s > 380 && p.lat < 0 && p.lat > -62) continue;  // the stands
                    double w = wood(x, y);
                    if (r1 > clampd(0.10 + 0.75 * w, 0.02, 0.95)) continue;
                    if (d > 900.0 && r2 > 0.55) continue;
                    int h = -1;
                    double z = t.height(x, y, h);
                    int type = w > 0.55 ? (r3 < 0.75 ? PINE : BROAD) : r3 < 0.30 ? CYPRESS : r3 < 0.45 ? PINE : BROAD;
                    double sc = 0.75 + 0.6 * U(rng);
                    kind[type].push_back({float(x), float(y), float(z - 0.1), float(U(rng) * 6.28), float(sc), float(U(rng)), float(0.85 + 0.35 * U(rng)), 0.f});
                    zSum += z;
                    n++;
                }
                if (n == 0) continue;
                tile q;
                q.c = {t.x0 + (cx + 0.5) * C, t.y0 + (cy + 0.5) * C, zSum / n + 5.0};
                q.r = 0.75 * C + 30.0;
                for (int k = 0; k < KINDS; k++) { q.first[k] = static_cast<int>(all.size()); q.n[k] = static_cast<int>(kind[k].size()); all.insert(all.end(), kind[k].begin(), kind[k].end()); }
                tiles.push_back(q);
            }
        // avenues of cypresses along the straights, the land's signature
        for (auto [s0, s1, lat] : {std::array<double, 3>{1180, 1290, 34}, {1900, 2480, -27}, {3420, 4060, 28}, {3420, 4060, -29}, {2780, 3040, -27}}) {
            tile q;
            q.first[0] = static_cast<int>(all.size());
            v3 lo{1e9, 1e9, 1e9}, hi{-1e9, -1e9, -1e9};
            for (double s = s0; s < s1; s += 13.0) {
                trackSample a = t.at(s);
                double l = lat, x = a.x + a.ty * l, y = a.y - a.tx * l;
                int h = -1;
                double z = t.height(x, y, h);
                all.push_back({float(x), float(y), float(z - 0.1), float(U(rng) * 6.28), float(0.95 + 0.2 * U(rng)), float(U(rng)), 1.05f, 0.f});
                lo = {std::min(lo.x, x), std::min(lo.y, y), std::min(lo.z, z)};
                hi = {std::max(hi.x, x), std::max(hi.y, y), std::max(hi.z, z)};
            }
            q.n[0] = static_cast<int>(all.size()) - q.first[0];
            for (int k = 1; k < KINDS; k++) { q.first[k] = 0; q.n[k] = 0; }
            q.c = (lo + hi) * 0.5;
            q.r = 0.5 * norm(hi - lo) + 12.0;
            tiles.push_back(q);
        }
        trees = all.size();
        for (auto &k : tree) for (gpuMesh &m : k) m.instances(all);
    }
};

}  // namespace moto
