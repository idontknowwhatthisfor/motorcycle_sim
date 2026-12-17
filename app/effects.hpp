// what riding leaves behind: rubber on the road, smoke, dust, sparks, flames from the tailpipes, and
// the racing line painted ahead
#pragma once
#include "app/simulation.hpp"

namespace moto {

class effects {
public:
    std::vector<particle> live;

    void clear() { live.clear(); cut[0] = cut[1] = true; lastPops = -1; }

    void update(const snapshot &s, const fmat &chassisWorld, const std::vector<fvec> &outlets, const v3 &eye, double dt) {
        if (dt <= 0.0) return;
        auto U = [&] { return std::uniform_real_distribution<double>(-1.0, 1.0)(rng); };
        for (particle &p : live) {
            p.age += float(dt);
            p.v *= std::max(0.0, 1.0 - p.drag * dt);
            p.v.z -= p.fall * dt;
            p.p += p.v * dt;
        }
        live.erase(std::remove_if(live.begin(), live.end(), [](const particle &p) { return p.age >= p.life; }), live.end());
        const double v = norm(s.bike.vel);
        struct W { v3 at; double slide, load, lean; bool ground; surface surf; double half; } w[2] = {
            {s.contactF, s.slideF, s.loadF, s.leanF, s.groundF, s.surfF, 0.030}, {s.contactR, s.slideR, s.loadR, s.leanR, s.groundR, s.surfR, 0.048}};
        for (int k = 0; k < 2; k++) {
            bool hardGround = w[k].surf == surface::asphalt || w[k].surf == surface::kerb || w[k].surf == surface::runoff;
            // rubber
            bool mark = w[k].ground && hardGround && w[k].slide > 1.1 && w[k].load > 150.0 && !s.dollOn;
            if (mark && !cut[k]) {
                if (norm(w[k].at - lastAt[k]) > 0.10) { skid(lastAt[k], w[k].at, w[k].half, clampd(w[k].slide / 7.0, 0.15, 0.85)); lastAt[k] = w[k].at; }
            } else lastAt[k] = w[k].at;
            cut[k] = !mark;
            if (mark) {
                smoke[k] += dt * clampd((w[k].slide - 3.0) * 8.0, 0.0, 60.0);
                while (smoke[k] > 1.0) { smoke[k] -= 1.0; if (live.size() < 500) live.push_back({w[k].at + v3{0, 0, 0.05}, s.bike.vel * 0.25 + v3{U() * 0.6, U() * 0.6, 0.7 + 0.4 * U()}, 0.12f, 1.1f, 1.1f, 0.f, {0.75f, 0.75f, 0.77f}, 0.20f, 1.5f, -0.4f}); }
            }
            if (w[k].ground && !hardGround && v > 4.0) {
                bool gravel = w[k].surf == surface::gravel;
                dust[k] += dt * std::min(90.0, v * (gravel ? 3.0 : 1.1));
                while (dust[k] > 1.0) {
                    dust[k] -= 1.0;
                    if (live.size() > 500) continue;
                    live.push_back({w[k].at + v3{U() * 0.1, U() * 0.1, 0.06}, s.bike.vel * 0.35 + v3{U(), U(), 1.2 + U()}, 0.10f, gravel ? 1.6f : 0.8f, gravel ? 1.5f : 0.7f, 0.f, gravel ? fvec{0.62f, 0.54f, 0.42f} : fvec{0.30f, 0.27f, 0.17f}, gravel ? 0.30f : 0.16f, 1.8f, 0.2f});
                }
            }
        }
        // metal on the road
        if (s.scrape > 40.0 && v > 3.0 && (s.surfR == surface::asphalt || s.surfR == surface::kerb || s.surfR == surface::runoff)) {
            int n = static_cast<int>(std::min(9.0, 1.0 + v * 0.18));
            for (int k = 0; k < n && live.size() < 700; k++)
                live.push_back({s.scrapeAt + v3{U() * 0.05, U() * 0.05, 0.02}, s.bike.vel * (0.55 + 0.25 * U()) + v3{U() * 2.0, U() * 2.0, 1.6 + 1.4 * U()}, 0.010f, 0.f, float(0.28 + 0.2 * std::fabs(U())), 0.f, {1.0f, 0.55f, 0.16f}, -16.f, 0.8f, 9.0f});
        }
        // crackle
        if (lastPops >= 0 && s.pops > lastPops)
            for (const fvec &o : outlets)
                for (int k = 0; k < 7; k++) {
                    fvec q = transformPoint(chassisWorld, o);
                    v3 back = s.bike.q.matrix().x * -1.0;
                    live.push_back({v3{q.x, q.y, q.z} + eye + back * (0.03 * k), s.bike.vel + back * (1.5 + k * 0.9) + v3{U() * 0.2, U() * 0.2, U() * 0.2}, float((0.022 + 0.006 * k) * (0.7 + 0.5 * s.popAmp)), 0.25f, float(0.05 + 0.012 * k), 0.f, {1.0f, 0.42f - 0.03f * k, 0.12f}, float(-9.0 * s.popAmp), 0.f, 0.f});
                }
        lastPops = s.pops;
    }

    // the marks on the road, then the line ahead; drawn blended, right after the road
    void drawGround(renderer3d &r, const track &t, const snapshot &s, bool line) {
        if (dirty) { marks.upload(rubber, GL_DYNAMIC_DRAW); dirty = false; }
        r.blending(true);
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(-2.f, -4.f);
        if (marks.count) { r.surface.set("uAlpha", 0.55f); r.drawWorld(marks); }
        if (line && s.hint >= 0) {
            meshData m;
            double v = std::max(3.0, s.dash.speed), s0 = s.dash.s;
            for (int k = 0; k < 75; k++) {
                double a = s0 + 5.0 + k * 3.0, b = a + 1.9;
                trackSample A = t.at(a), B = t.at(b);
                // could a good rider still be at the line's speed there, braking from here?
                double d = std::max(0.5, a - s0), could = std::sqrt(std::max(0.0, v * v - 2.0 * 8.6 * d)), over = std::max(0.0, could - A.vLine * 0.97), soon = std::max(0.0, std::sqrt(std::max(0.0, v * v - 2.0 * 5.0 * d)) - A.vLine * 0.97);
                fvec col = over > 0.3 ? fvec{1.0f, 0.10f, 0.06f} : soon > 0.3 ? fvec{1.0f, 0.66f, 0.10f} : fvec{0.16f, 0.82f, 0.42f};
                m.now = {col, 0.9f, 0.f, M_PLAIN};
                auto P = [&](const trackSample &q, double sAt, double off) { v3 p = t.point(sAt, q.line + off); return fv(p + v3{0, 0, 0.012}); };
                std::uint32_t q = m.add(P(A, a, -0.10), {0, 0, 1});
                m.add(P(A, a, 0.10), {0, 0, 1}); m.add(P(B, b, 0.10), {0, 0, 1}); m.add(P(B, b, -0.10), {0, 0, 1});
                m.quad(q, q + 1, q + 2, q + 3);
            }
            guide.upload(m, GL_STREAM_DRAW);
            r.surface.set("uAlpha", 0.42f);
            r.drawWorld(guide);
        }
        r.surface.set("uAlpha", 1.f);
        glDisable(GL_POLYGON_OFFSET_FILL);
        r.blending(false);
    }

private:
    std::mt19937 rng{7};
    meshData rubber;
    gpuMesh marks, guide;
    bool dirty = false, cut[2] = {true, true};
    v3 lastAt[2];
    double smoke[2] = {}, dust[2] = {};
    int lastPops = -1;
    std::size_t oldest = 0;
    static constexpr std::size_t MOST = 5000;

    void skid(const v3 &a, const v3 &b, double half, double dark) {
        v3 d = unit(b - a), n = unit(cross(d, {0, 0, 1})) * half, up{0, 0, 0.004};
        paint p{{0.045f, 0.045f, 0.047f}, 0.8f, 0.f, M_PLAIN};
        p.c = p.c * float(1.35 - dark * 0.5);
        vtx q[4];
        v3 at[4] = {a - n + up, a + n + up, b + n + up, b - n + up};
        rubber.now = p;
        meshData one;
        one.now = p;
        for (int k = 0; k < 4; k++) one.add(fv(at[k]), {0, 0, 1});
        for (int k = 0; k < 4; k++) q[k] = one.v[k];
        if (rubber.v.size() / 4 < MOST) {
            std::uint32_t base = static_cast<std::uint32_t>(rubber.v.size());
            for (const vtx &x : q) rubber.v.push_back(x);
            rubber.quad(base, base + 1, base + 2, base + 3);
        } else {
            for (int k = 0; k < 4; k++) rubber.v[oldest * 4 + k] = q[k];
            oldest = (oldest + 1) % MOST;
        }
        dirty = true;
    }
};

}  // namespace moto
