// the Panigale V4 as drawn: lofted bodywork, forks, wheels, swingarm and chain, built from code in the
// physics' design frame (origin on the ground under the rear axle, x forward, y left, z up, metres),
// with engine_simulator's own V4 mesh and drawn exhaust sitting in the frame, its crank, rods and
// pistons moving as the simulation has them.
#pragma once
#include "app/renderer.hpp"
#include "app/text.hpp"
#include "src/bike.hpp"

namespace moto {

// what the drawing needs of a bike, copied out of the simulation
struct bikePose {
    v3 pos;                     // CG
    quat q;
    v3 vel, shift;
    double steer = 0, travelF = 0, travelR = 0, angleF = 0, angleR = 0, omegaF = 0, omegaR = 0;
    double theta = 0, rpm = 0;  // crank
    std::array<float, 4> flame{};   // each cylinder's glow
    double heat = 0;            // exhaust, 0..1
    double discF = 0, discR = 0;    // disc heat 0..1
    double throttle = 0, brakeF = 0, brakeR = 0, lever = 1;
    double flap = 0;
};

class bikeModel {
public:
    bool xray = false;
    static constexpr fvec CRANK{0.775f, 0.f, 0.475f};   // where the crank's middle sits, design frame
    static constexpr float TILT = 0.10f;                // the V leans back this much, rad
    const bikeParams *P = nullptr;

    void build(const bike &b, const fontAtlas &font) {
        P = &b.P;
        sB = {-std::sin(float(P->rake)), 0.f, std::cos(float(P->rake))};
        bodywork(font);
        frame();
        steering();
        wheels();
        swingarm();
        engine(*b.engine);
    }

    // design frame -> camera-relative world
    fmat chassis(const renderer3d &r, const bikePose &s) const {
        m3 M = s.q.matrix();
        v3 o = s.pos + M * (v3{-P->cgX, 0, -P->cgH} - s.shift);
        return r.placed(o, M);
    }
    fmat steered(const bikePose &s) const {  // in the design frame: turned about the steering axis
        fvec g{float(P->wheelbase + P->trail), 0, 0};
        return translate(g) * about(sB, float(-s.steer)) * translate(-g);
    }

    void draw(renderer3d &r, const bikePose &s, bool insideHelmet) {
        fmat C = chassis(r, s), S = C * steered(s), L = S * translate(sB * float(s.travelF));
        gl::program &p = r.prog();
        if (!r.shadowPass) {
            p.set("uWorldMask", 0.f);
            p.set("uBrakeLight", float(std::max(s.brakeF, s.brakeR) > 0.03 ? 1.0 : 0.0));
            p.set("uHeat", float(s.heat));
        }
        r.draw(frameM, C);
        r.draw(headM, S);
        r.draw(lowerM, L);
        // wheels
        auto wheel = [&](const gpuMesh &m, const gpuMesh &discs, const fmat &at, double angle, double om, double heat) {
            fmat W = at * rotateAboutY(float(std::fmod(angle, 2 * PI_D)));
            if (!r.shadowPass) { p.set("uSpin", float(smooth01((std::fabs(om) - 14.0) / 40.0))); p.set("uHeat", float(heat)); }
            r.draw(m, W);
            r.draw(discs, W);
        };
        fvec axF{float(P->wheelbase), 0, float(P->front.radius - P->frontLoad() / P->front.kz)};
        wheel(wheelF, discF, L * translate(axF), s.angleF, s.omegaF, s.discF);
        float rz = float(P->rear.radius - P->rearLoad() / P->rear.kz), swing = swingAngle(float(s.travelR));
        fvec piv{float(P->swingPivotX), 0, float(P->swingPivotZ)};
        fmat A = C * translate(piv) * rotateAboutY(swing) * translate(-piv);
        wheel(wheelR, discR, A * translate({0, 0, rz}), s.angleR, s.omegaR, s.discR);
        if (!r.shadowPass) { p.set("uSpin", 0.f); p.set("uHeat", float(s.heat)); }
        r.draw(armM, A);
        drawEngine(r, C, s);
        if (xray && !r.shadowPass) { bodyPending = C; return; }
        r.draw(bodyM, C);
        (void)insideHelmet;
    }
    // glass and the see-through bodywork, after everything solid
    void drawClear(renderer3d &r, const bikePose &s) {
        fmat C = chassis(r, s);
        r.surface.set("uWorldMask", 0.f);
        if (xray) {
            r.blending(true);
            glDepthMask(GL_TRUE);
            glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);     // depth first, so only the nearest skin shows
            r.draw(bodyM, C);
            glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
            glDepthMask(GL_FALSE);
            r.surface.set("uAlpha", 0.085f);
            r.draw(bodyM, C);
            r.surface.set("uAlpha", 1.f);
        }
        r.blending(true);
        r.draw(glassM, C);
        r.blending(false);
        r.surface.set("uWorldMask", 1.f);
    }

    // points other things hang on (design frame)
    static fvec dashAt() { return {1.205f, 0.f, 1.005f}; }
    fvec grip(int side, const bikePose &s) const { return transformPoint(steered(s), {1.052f, 0.285f * float(side), 0.935f}); }
    static fvec peg(int side) { return {0.555f, 0.205f * float(side), 0.375f}; }
    std::vector<fvec> outlets() const { return out; }

private:
    gpuMesh bodyM, glassM, frameM, headM, lowerM, wheelF, wheelR, discF, discR, armM, engineM, blockM, exhaustM, flameM;
    struct moving { gpuMesh m; int group; };
    std::vector<moving> parts;
    engineModel eng;
    std::vector<fmat> poseOf;
    std::vector<fvec> out;
    fvec sB{};
    fmat bodyPending = identity();

    static constexpr paint RED{{0.80f, 0.028f, 0.030f}, 0.34f, 0.f, M_PAINT}, BLACKP{{0.035f, 0.035f, 0.040f}, 0.30f, 0.f, M_PAINT}, WHITEP{{0.86f, 0.86f, 0.84f}, 0.34f, 0.f, M_PAINT},
        MATT{{0.075f, 0.075f, 0.08f}, 0.65f, 0.f, M_PLAIN}, CARB{{0.085f, 0.085f, 0.095f}, 0.38f, 0.f, M_CARBON}, ALU{{0.70f, 0.71f, 0.73f}, 0.34f, 1.f, M_METAL},
        DARKMETAL{{0.23f, 0.23f, 0.25f}, 0.42f, 0.9f, M_METAL}, GOLD{{0.86f, 0.62f, 0.24f}, 0.26f, 1.f, M_METAL}, CHROME{{0.83f, 0.74f, 0.56f}, 0.10f, 1.f, M_METAL},
        RUBBER{{0.055f, 0.055f, 0.057f}, 0.85f, 0.f, M_PLAIN}, RIM{{0.085f, 0.08f, 0.078f}, 0.28f, 0.35f, M_PAINT}, STEEL{{0.62f, 0.62f, 0.63f}, 0.30f, 1.f, M_METAL};

    static fmat about(fvec k, float a) {
        auto R = [&](fvec v) { float c = std::cos(a), s = std::sin(a); return v * c + cross(k, v) * s + k * (dot(k, v) * (1.f - c)); };
        return axesMatrix(R({1, 0, 0}), R({0, 1, 0}), R({0, 0, 1}), {0, 0, 0});
    }
    float swingAngle(float travel) const {
        float dx = float(-P->swingPivotX), z0 = float(P->rear.radius - P->rearLoad() / P->rear.kz - P->swingPivotZ), len = std::hypot(dx, z0);
        float a0 = std::asin(z0 / len), a1 = std::asin(std::clamp((z0 + travel) / len, -0.95f, 0.95f));
        return a1 - a0;   // about +y, the rear going up
    }

    using T = std::vector<std::pair<float, float>>;

    // ---- the skin -------------------------------------------------------------------------------
    // the side fairing's outline and width; t runs from its top edge (0) to its bottom edge (1)
    static fvec side(float x, float t) {
        static const T top{{0.46f, 0.40f}, {0.58f, 0.53f}, {0.72f, 0.655f}, {0.88f, 0.765f}, {1.04f, 0.845f}, {1.20f, 0.895f}, {1.34f, 0.915f}, {1.46f, 0.905f}};
        static const T bot{{0.46f, 0.20f}, {0.56f, 0.160f}, {0.78f, 0.135f}, {0.95f, 0.150f}, {1.035f, 0.215f}, {1.085f, 0.36f}, {1.125f, 0.52f}, {1.20f, 0.645f}, {1.32f, 0.715f}, {1.46f, 0.755f}};
        static const T wid{{0.46f, 0.130f}, {0.65f, 0.165f}, {0.85f, 0.205f}, {1.02f, 0.228f}, {1.18f, 0.228f}, {1.32f, 0.205f}, {1.46f, 0.165f}};
        float a = table(top, x), b = table(bot, x), w = table(wid, x), z = a + (b - a) * t;
        float low = float(smooth01((z - 0.10) / 0.36));                      // drawn in toward the belly
        float crease = 0.012f * std::exp(-std::pow((z - (0.60f + 0.20f * (x - 0.9f))) / 0.035f, 2.f));   // the character line
        float waist = 0.014f * float(smooth01((0.98 - x) / 0.35)) * std::exp(-std::pow((z - 0.50f) / 0.10f, 2.f));
        float y = w * (0.44f + 0.56f * low) * (1.f - 0.10f * std::pow(1.f - t, 6.f)) + crease - waist;
        return {x, y, z};
    }
    // the nose: round in plan, a side angle of -90 .. 90 deg at each height
    static fvec nose(float a, float z) {
        static const T front{{0.715f, 1.470f}, {0.76f, 1.560f}, {0.81f, 1.603f}, {0.86f, 1.600f}, {0.92f, 1.548f}, {0.985f, 1.455f}};
        static const T wid{{0.715f, 0.150f}, {0.78f, 0.178f}, {0.85f, 0.190f}, {0.92f, 0.180f}, {0.985f, 0.158f}};
        float f = table(front, z), w = table(wid, z), back = 1.315f;
        return {back + (f - back) * std::pow(std::max(0.f, std::cos(a)), 0.82f), w * std::sin(a), z};
    }
    static fvec screen(float a, float t) {   // t 0 at the nose's edge, 1 at the top
        static const T f{{0.f, 1.455f}, {0.35f, 1.375f}, {0.7f, 1.275f}, {1.f, 1.180f}}, w{{0.f, 0.158f}, {0.5f, 0.150f}, {1.f, 0.112f}}, z{{0.f, 0.985f}, {0.35f, 1.052f}, {0.7f, 1.112f}, {1.f, 1.148f}};
        float back = 1.315f - 0.185f * t, x = table(f, t);
        return {back + (x - back) * std::pow(std::max(0.f, std::cos(a)), 0.82f), table(w, t) * std::sin(a), table(z, t) - 0.03f * std::pow(std::fabs(std::sin(a)), 3.f) * t};
    }
    // closed-over shapes along x: tank, seat, tail
    struct hull { T top, bot, wid; float square; };
    static fvec over(const hull &h, float x, float a) {  // a 0 left edge .. pi right edge, over the top
        float zt = table(h.top, x), zb = table(h.bot, x), w = table(h.wid, x), c = std::cos(a), s = std::sin(a);
        float y = w * (c < 0 ? -1.f : 1.f) * std::pow(std::fabs(c), h.square), z = zb + (zt - zb) * std::pow(std::max(0.f, s), h.square);
        return {x, y * (0.80f + 0.20f * float(smooth01((z - zb) / std::max(0.02f, (zt - zb) * 0.6f)))), z};
    }
    template <class F> static void patch(meshData &m, F f, float u0, float u1, int nu, float v0, float v1, int nv, bool flip, float lift = 0.f) {
        std::vector<fvec> g;
        for (int i = 0; i <= nu; i++)
            for (int j = 0; j <= nv; j++) {
                float u = u0 + (u1 - u0) * i / nu, v = v0 + (v1 - v0) * j / nv;
                fvec p = f(u, v);
                if (lift != 0.f) {
                    float e = 1e-3f;
                    fvec n = safeNorm(cross(f(u + e, v) - f(u - e, v), f(u, v + e) - f(u, v - e)));
                    p = p + n * (flip ? -lift : lift);
                }
                g.push_back(p);
            }
        m.grid(g, nu + 1, nv + 1, false, flip);
    }

    void bodywork(const fontAtlas &font) {
        meshData m;
        // side fairings: red above, black below the sweep, with the vents' shadow gaps
        std::size_t v0 = m.v.size(), i0 = m.i.size();
        auto left = [](float x, float t) { return side(x, t); };
        m.now = RED;
        patch(m, left, 0.46f, 1.46f, 60, 0.f, 0.62f, 18, false);
        m.now = BLACKP;
        patch(m, left, 0.46f, 1.46f, 60, 0.62f, 1.f, 12, false);
        m.now = WHITEP;
        patch(m, left, 0.60f, 1.13f, 40, 0.600f, 0.622f, 1, false, 0.0012f);
        // two long gills behind the front wheel
        m.now = MATT;
        patch(m, [](float u, float t) { return side(1.015f + 0.085f * u - 0.10f * t, 0.16f + 0.34f * t); }, 0.f, 0.42f, 4, 0.f, 1.f, 14, false, 0.0015f);
        patch(m, [](float u, float t) { return side(0.925f + 0.085f * u - 0.10f * t, 0.20f + 0.34f * t); }, 0.f, 0.42f, 4, 0.f, 1.f, 14, false, 0.0015f);
        m.now = RED;
        patch(m, [](float u, float t) { fvec p = side(1.052f + 0.085f * u - 0.10f * t, 0.15f + 0.36f * t); p.y += 0.020f * std::sin(u * PI); return p; }, 0.f, 1.f, 6, 0.f, 1.f, 14, false);
        patch(m, [](float u, float t) { fvec p = side(0.962f + 0.085f * u - 0.10f * t, 0.19f + 0.36f * t); p.y += 0.020f * std::sin(u * PI); return p; }, 0.f, 1.f, 6, 0.f, 1.f, 14, false);
        // winglets: two blades and an end plate
        m.now = CARB;
        auto wing = [&](float z0, float z1, float xr, float span) {
            auto f = [=](float u, float v) {
                float a = v * 2 * PI, chord = 0.125f - 0.030f * u, th = 0.0055f;
                return fvec{xr - 0.030f * u + 0.5f * chord * std::cos(a), 0.195f + span * u, z0 + (z1 - z0) * u + th * std::sin(a) - 0.016f * std::cos(a)};
            };
            patch(m, f, 0.f, 1.f, 8, 0.f, 1.f, 16, true);
        };
        wing(0.858f, 0.845f, 1.385f, 0.100f);
        wing(0.795f, 0.785f, 1.375f, 0.088f);
        m.plate({{1.305f, 0.765f}, {1.43f, 0.775f}, {1.425f, 0.850f}, {1.385f, 0.868f}, {1.290f, 0.862f}}, 0.286f, 0.291f);
        m.mirrorFrom(v0, i0);
        // the number on both flanks
        // the belly pan's floor
        m.now = BLACKP;
        patch(m, [](float x, float u) { fvec e = side(x, 1.f); return fvec{x, e.y * u, e.z - 0.016f * (1.f - u * u)}; }, 0.46f, 1.02f, 20, -1.f, 1.f, 10, true);

        // nose, its ram-air mouths and the lamps
        m.now = RED;
        patch(m, [](float a, float z) { return nose(a, z); }, -PI / 2, PI / 2, 48, 0.715f, 0.985f, 18, false);
        m.now = MATT;
        for (int s : {-1, 1}) {
            auto mouth = [s](float a, float t) { float z0 = 0.752f + 0.020f * a, z1 = 0.822f - 0.012f * a; return nose(s * a, z0 + (z1 - z0) * t); };
            patch(m, mouth, 0.12f, 0.98f, 16, 0.f, 1.f, 5, s < 0, 0.0016f);
            m.now = {{0.95f, 0.97f, 1.0f}, 0.2f, 0.f, M_LIGHT};
            patch(m, [s](float a, float t) { return nose(s * a, 0.838f + 0.018f * (a - 0.16f) + 0.0075f * t); }, 0.14f, 1.02f, 18, 0.f, 1.f, 1, s < 0, 0.0022f);
            m.now = BLACKP;
            patch(m, [s](float a, float t) { return nose(s * a, 0.850f + 0.018f * (a - 0.16f) + 0.030f * t * std::min(1.f, (a - 0.10f) * 3.f)); }, 0.14f, 0.95f, 16, 0.f, 1.f, 3, s < 0, 0.0018f);
            m.now = MATT;
        }
        // white number panel on the nose with the number
        m.now = WHITEP;
        patch(m, [](float a, float z) { return nose(a, z); }, -0.52f, 0.52f, 16, 0.895f, 0.978f, 6, false, 0.0016f);
        {
            fvec c = nose(0.f, 0.936f), dz = nose(0.f, 0.96f) - nose(0.f, 0.912f), up = safeNorm(dz), right{0, 1, 0};
            m.now = {{0.04f, 0.04f, 0.05f}, 0.4f, 0.f, M_TEXT};
            fvec n = cross(right, up);
            font.write(m, "4", c + n * 0.006f - up * 0.028f, right, up, 0.056f, 0.5f, 5);
        }

        // tank
        hull tank{{{0.52f, 0.865f}, {0.60f, 0.892f}, {0.70f, 0.958f}, {0.80f, 1.002f}, {0.92f, 1.012f}, {1.02f, 0.985f}, {1.09f, 0.945f}},
                  {{0.52f, 0.80f}, {0.65f, 0.765f}, {0.85f, 0.745f}, {1.09f, 0.80f}},
                  {{0.52f, 0.095f}, {0.60f, 0.118f}, {0.70f, 0.160f}, {0.82f, 0.196f}, {0.94f, 0.190f}, {1.09f, 0.135f}}, 0.72f};
        m.now = RED;
        patch(m, [&](float x, float a) { return over(tank, x, a); }, 0.52f, 1.09f, 30, 0.f, PI, 36, true);
        m.now = MATT;  // filler and knee grips
        fvec fl = over(tank, 0.93f, PI / 2);
        m.ellipsoid(fl, {0.034f, 0.034f, 0.006f}, 6, 24);
        for (int s : {0, 1}) patch(m, [&](float x, float a) { return over(tank, x, s ? PI - a : a); }, 0.60f, 0.80f, 10, 0.22f, 0.72f, 5, s == 0, 0.002f);
        // seat and tail
        hull seat{{{0.17f, 0.895f}, {0.24f, 0.862f}, {0.36f, 0.842f}, {0.50f, 0.848f}, {0.60f, 0.880f}}, {{0.17f, 0.80f}, {0.40f, 0.765f}, {0.60f, 0.78f}},
                  {{0.17f, 0.120f}, {0.28f, 0.150f}, {0.42f, 0.142f}, {0.60f, 0.098f}}, 0.55f};
        m.now = {{0.060f, 0.060f, 0.064f}, 0.75f, 0.f, M_LEATHER};
        patch(m, [&](float x, float a) { return over(seat, x, a); }, 0.17f, 0.60f, 20, 0.f, PI, 24, true);
        hull tail{{{-0.245f, 0.985f}, {-0.16f, 0.982f}, {-0.02f, 0.962f}, {0.10f, 0.925f}, {0.20f, 0.890f}, {0.34f, 0.835f}}, {{-0.245f, 0.958f}, {-0.16f, 0.925f}, {0.f, 0.865f}, {0.16f, 0.80f}, {0.34f, 0.755f}},
                  {{-0.245f, 0.034f}, {-0.16f, 0.070f}, {0.f, 0.110f}, {0.16f, 0.142f}, {0.34f, 0.152f}}, 0.62f};
        m.now = RED;
        patch(m, [&](float x, float a) { return over(tail, x, a); }, -0.245f, 0.34f, 28, 0.f, PI, 28, true);
        m.now = BLACKP;
        patch(m, [&](float x, float u) { float w = table(tail.wid, x) * 0.8f; return fvec{x, w * u, table(tail.bot, x) + 0.002f}; }, -0.245f, 0.34f, 14, -1.f, 1.f, 6, true);
        m.now = WHITEP;
        patch(m, [&](float x, float a) { return over(tail, x, a); }, -0.13f, 0.10f, 8, 1.10f, PI - 1.10f, 8, true, 0.0015f);
        {
            fvec c = over(tail, -0.01f, PI / 2), up = safeNorm(over(tail, 0.06f, PI / 2) - over(tail, -0.08f, PI / 2)), right{0, -1, 0}, n = cross(right, up);
            m.now = {{0.04f, 0.04f, 0.05f}, 0.4f, 0.f, M_TEXT};
            font.write(m, "4", c + n * 0.005f - up * 0.050f, right, up, 0.095f, 0.5f, 5);
        }
        m.now = {{0.85f, 0.02f, 0.015f}, 0.3f, 0.f, M_LIGHT};
        m.box({-0.252f, -0.030f, 0.962f}, {-0.243f, 0.030f, 0.980f});
        bodyM.upload(m);

        meshData g;
        g.now = {{0.05f, 0.06f, 0.07f}, 0.05f, 0.f, M_GLASS};
        patch(g, [](float a, float t) { return screen(a, t); }, -PI / 2, PI / 2, 36, 0.f, 1.f, 14, false);
        glassM.upload(g);
    }

    // ---- what the bodywork hides and hangs on ---------------------------------------------------
    void frame() {
        meshData m;
        // front frame, the spars either side of the airbox to the steering head
        m.now = DARKMETAL;
        for (float s : {-1.f, 1.f}) {
            m.beam({1.135f, 0.045f * s, 0.865f}, {0.90f, 0.135f * s, 0.70f}, 0.035f, 0.11f, {0, 1, 0});
            m.beam({0.90f, 0.135f * s, 0.72f}, {0.62f, 0.12f * s, 0.46f}, 0.03f, 0.07f, {0, 1, 0});
            m.beam({0.66f, 0.10f * s, 0.74f}, {0.05f, 0.06f * s, 0.90f}, 0.02f, 0.03f, {0, 1, 0});   // seat rails
            m.beam({0.62f, 0.11f * s, 0.52f}, {0.20f, 0.09f * s, 0.84f}, 0.018f, 0.022f, {0, 1, 0});
        }
        fvec hd = sB * 0.07f, hc{1.128f, 0, 0.895f};
        m.rod(hc - hd, hc + hd, 0.036f, 20);
        // radiator, bent round behind the front wheel, and the oil cooler under it
        m.now = {{0.10f, 0.10f, 0.11f}, 0.55f, 0.6f, M_METAL};
        for (int k = 0; k < 7; k++) {
            float y = -0.165f + 0.055f * k, x = 1.085f - 1.1f * (y + 0.0f) * (y + 0.0f);
            m.beam({x, y, 0.40f}, {x + 0.045f, y, 0.69f}, 0.050f, 0.028f, {0, 1, 0});
        }
        m.beam({1.00f, 0, 0.215f}, {1.045f, 0, 0.345f}, 0.20f, 0.022f, {0, 1, 0});
        // the airbox, the rear shock and its gold spring
        m.now = MATT;
        m.ellipsoid({0.86f, 0, 0.80f}, {0.21f, 0.15f, 0.085f}, 10, 18);
        m.now = GOLD;
        m.rod({0.50f, 0.03f, 0.40f}, {0.46f, 0.03f, 0.70f}, 0.022f, 14);
        m.now = {{0.88f, 0.70f, 0.10f}, 0.4f, 0.1f, M_PAINT};
        std::vector<fvec> coil;
        std::vector<float> cr;
        for (int k = 0; k <= 120; k++) { float t = k / 120.f, a = t * 2 * PI * 7; coil.push_back({0.50f - 0.04f * t + 0.034f * std::cos(a), 0.03f + 0.034f * std::sin(a), 0.44f + 0.21f * t}); cr.push_back(0.0055f); }
        m.tube(coil, cr, 6, true);
        // rearsets: plates, pegs, gear lever and brake pedal
        for (float s : {-1.f, 1.f}) {
            m.now = DARKMETAL;
            m.beam({0.60f, 0.135f * s, 0.50f}, {0.545f, 0.150f * s, 0.36f}, 0.010f, 0.045f, {0, 1, 0});
            m.now = ALU;
            m.rod({0.555f, 0.155f * s, 0.365f}, {0.550f, 0.255f * s, 0.370f}, 0.0115f, 12);
            m.rod({0.58f, 0.165f * s, 0.345f}, {0.70f, 0.170f * s, 0.350f}, 0.006f, 8);
            m.rod({0.70f, 0.160f * s, 0.350f}, {0.70f, 0.215f * s, 0.350f}, 0.0075f, 10);
            m.now = CARB;   // heel guards
            m.plate({{0.47f, 0.36f}, {0.545f, 0.345f}, {0.575f, 0.50f}, {0.53f, 0.53f}}, 0.128f * s - 0.0015f, 0.128f * s + 0.0015f);
        }
        // the dash and its hood
        m.now = MATT;
        fvec o = dashAt(), up = safeNorm(fvec{0.50f, 0, 0.87f}), right{0, -1, 0}, n = cross(right, up);
        fmat keep = m.at;
        m.at = axesMatrix(right, up, n, o);
        m.box({-0.088f, -0.056f, -0.018f}, {0.088f, 0.056f, -0.001f});
        m.now = {{0.02f, 0.02f, 0.02f}, 0.2f, 0.f, M_SCREEN};
        std::uint32_t k = m.add({-0.080f, -0.048f, 0}, {0, 0, 1}, 0, 0);
        m.add({0.080f, -0.048f, 0}, {0, 0, 1}, 1, 0); m.add({0.080f, 0.048f, 0}, {0, 0, 1}, 1, 1); m.add({-0.080f, 0.048f, 0}, {0, 0, 1}, 0, 1);
        m.quad(k, k + 1, k + 2, k + 3);
        m.at = keep;
        // the fairing's inner structure behind the screen
        m.now = MATT;
        m.beam({1.18f, 0, 0.93f}, {1.40f, 0, 0.93f}, 0.20f, 0.014f, {0, 1, 0});
        frameM.upload(m);
    }

    void steering() {
        // design frame, straight ahead: the fork legs run beside the steering axis, 33 mm ahead of it
        meshData m, l;
        fvec ax{float(P->wheelbase), 0, float(P->front.radius - P->frontLoad() / P->front.kz)};
        auto leg = [&](float along, float y, float ahead = 0.f) { return ax + sB * along + fvec{0, y, 0} + fvec{std::cos(float(P->rake)), 0, std::sin(float(P->rake))} * ahead; };
        for (float s : {-1.f, 1.f}) {
            float y = 0.106f * s;
            m.now = GOLD;
            m.tube({leg(0.315f, y), leg(0.33f, y), leg(0.50f, y), leg(0.52f, y), leg(0.735f, y)}, {0.0265f, 0.0275f, 0.0275f, 0.0285f, 0.0270f}, 24, true);
            m.now = DARKMETAL;
            m.rod(leg(0.735f, y), leg(0.750f, y), 0.021f, 20);
            m.now = {{0.10f, 0.25f, 0.62f}, 0.3f, 0.8f, M_METAL};
            m.rod(leg(0.750f, y), leg(0.757f, y), 0.012f, 12);
            // clip-ons, grips, levers, reservoirs
            fvec c = leg(0.655f, y), e = fvec{1.035f, 0.345f * s, 0.928f}, a0 = c + (e - c) * 0.02f, g0 = c + (e - c) * 0.46f;
            m.now = MATT;
            m.rod(leg(0.635f, y), leg(0.675f, y), 0.036f, 20);
            m.rod(a0, e, 0.0115f, 14);
            m.now = RUBBER;
            m.rod(g0, e, 0.0168f, 16);
            m.now = DARKMETAL;
            m.rod(e, e + (e - c) * 0.045f, 0.0165f, 14);
            m.now = {{0.16f, 0.16f, 0.17f}, 0.3f, 0.9f, M_METAL};
            fvec lv0 = c + (e - c) * 0.36f + fvec{0.035f, 0, 0.004f}, lv1 = c + (e - c) * 0.60f + fvec{0.062f, 0, -0.004f}, lv2 = e + fvec{0.058f, -0.02f * s, -0.008f};
            m.tube(curve({lv0, lv1, lv2}, 6), std::vector<float>(13, 0.0055f), 8, true);
            m.now = MATT;
            m.box({c.x + 0.015f, 0.185f * s - 0.022f, c.z - 0.016f}, {c.x + 0.060f, 0.185f * s + 0.022f, c.z + 0.014f});
            m.rod({c.x + 0.055f, 0.150f * s, c.z + 0.030f}, {c.x + 0.055f, 0.150f * s, c.z + 0.066f}, 0.016f, 14);
            // ---- below the sliders: inner tubes, axle feet, calipers
            l.now = CHROME;
            l.rod(leg(0.02f, y), leg(0.42f, y), 0.0215f, 22, false);
            l.now = DARKMETAL;
            l.rod(leg(-0.028f, y), leg(0.075f, y), 0.0275f, 18);
            l.rod(ax + fvec{0, 0.072f * s, 0}, ax + fvec{0, 0.142f * s, 0}, 0.018f, 16);
            fvec cal = leg(0.135f, 0.079f * s, -0.058f);
            fmat keep = l.at;
            l.at = axesMatrix(sB, {0, 1, 0}, safeNorm(cross(sB, {0, 1, 0})), cal);
            l.now = {{0.14f, 0.14f, 0.15f}, 0.35f, 0.5f, M_PAINT};
            l.ellipsoid({0, 0.020f * s, 0}, {0.068f, 0.021f, 0.033f}, 10, 16);
            l.box({-0.058f, 0.012f * s - 0.024f, -0.026f}, {0.058f, 0.012f * s + 0.018f, 0.026f});
            l.now = {{0.78f, 0.05f, 0.04f}, 0.4f, 0.f, M_PLAIN};
            l.box({-0.030f, 0.0395f * s - 0.001f, -0.008f}, {0.030f, 0.0395f * s + 0.001f, 0.008f});
            l.at = keep;
            l.now = DARKMETAL;
            l.beam(leg(0.10f, y), leg(0.12f, 0.080f * s, -0.05f), 0.014f, 0.03f, {0, 1, 0});
        }
        // triple clamps
        m.now = ALU;
        for (float a : {0.470f, 0.700f}) m.beam(leg(a, -0.125f, -0.012f), leg(a, 0.125f, -0.012f), 0.075f, 0.026f, sB);
        m.now = DARKMETAL;
        m.rod(leg(0.70f, 0, -0.033f), leg(0.728f, 0, -0.033f), 0.019f, 18);
        headM.upload(m);
        // the mudguard, carbon, hugging the tyre
        l.now = CARB;
        float R = float(P->front.radius) + 0.016f, cr = 0.078f;
        patch(l, [&](float a, float b) {
            float rr = R - cr + cr * std::cos(b);
            return fvec{ax.x - rr * std::sin(a) , cr * std::sin(b) * 0.98f, ax.z + rr * std::cos(a)};
        }, -0.75f, 1.35f, 26, -1.05f, 1.05f, 14, false);
        lowerM.upload(l);
    }

    void wheel(meshData &m, meshData &d, const tyreParams &t, float rimHalf, int spokes, bool rear) {
        const float R = float(t.radius), c = float(t.crown), hw = float(t.halfWidth), rim = 0.2159f;
        // tyre: the same round section the physics rolls on, then the sidewalls down to the rim
        std::vector<std::pair<float, float>> pr;
        const int K = 20;
        float th = std::asin(std::min(0.985f, hw / c));
        pr.push_back({rim + 0.004f, -rimHalf + 0.004f});
        pr.push_back({rim + 0.030f, -rimHalf * 0.5f - hw * 0.5f - 0.004f});
        for (int k = 0; k <= K; k++) { float a = -th + 2 * th * k / K; pr.push_back({R - c + c * std::cos(a), c * std::sin(a)}); }
        pr.push_back({rim + 0.030f, rimHalf * 0.5f + hw * 0.5f + 0.004f});
        pr.push_back({rim + 0.004f, rimHalf - 0.004f});
        m.now = {{0.062f, 0.062f, 0.064f}, 0.78f, 0.f, M_TYRE};
        std::size_t v0 = m.v.size();
        m.lathe(pr, 72);
        for (std::size_t k = v0; k < m.v.size(); k++) m.v[k].v = m.v[k].p.y / hw;
        // rim
        m.now = RIM;
        m.lathe({{rim + 0.009f, -rimHalf}, {rim - 0.002f, -rimHalf + 0.003f}, {rim - 0.012f, -rimHalf + 0.018f}, {rim - 0.022f, -rimHalf * 0.45f}, {rim - 0.026f, 0}, {rim - 0.022f, rimHalf * 0.45f}, {rim - 0.012f, rimHalf - 0.018f}, {rim - 0.002f, rimHalf - 0.003f}, {rim + 0.009f, rimHalf}}, 72);
        m.now = RED;
        for (float s : {-1.f, 1.f}) m.lathe({{rim + 0.0095f, s * (rimHalf - 0.001f)}, {rim + 0.0060f, s * (rimHalf + 0.0008f)}}, 72);
        // spokes: five that split in two
        m.now = RIM;
        float off = rear ? -0.012f : 0.f;
        for (int k = 0; k < spokes; k++) {
            float a = 2 * PI * k / spokes;
            auto at = [&](float r, float b, float y) { return fvec{r * std::cos(a + b), y, r * std::sin(a + b)}; };
            for (float s : {-1.f, 1.f}) {
                std::vector<fvec> p = curve({at(0.040f, s * 0.10f, off), at(0.095f, s * 0.045f, off), at(0.150f, s * 0.13f, off * 0.6f), at(0.199f, s * 0.215f, 0)}, 5);
                std::vector<fvec> g;
                for (std::size_t q = 0; q < p.size(); q++) {
                    float f = float(q) / (p.size() - 1), w = 0.0125f - 0.0045f * f, h = (rear ? 0.026f : 0.020f) - 0.006f * f;
                    fvec dir = safeNorm(p[std::min(q + 1, p.size() - 1)] - p[q > 0 ? q - 1 : 0]), sd = safeNorm(cross(dir, {0, 1, 0}));
                    for (int j = 0; j < 12; j++) { float b = 2 * PI * j / 12, cb = std::cos(b), sb = std::sin(b); g.push_back(p[q] + sd * (w * (cb < 0 ? -1.f : 1.f) * std::sqrt(std::fabs(cb))) + fvec{0, h * (sb < 0 ? -1.f : 1.f) * std::sqrt(std::fabs(sb)), 0}); }
                }
                m.grid(g, static_cast<int>(p.size()), 12, true);
            }
        }
        // hub
        m.now = rear ? DARKMETAL : RIM;
        if (rear) m.lathe({{0.020f, -0.075f}, {0.040f, -0.072f}, {0.052f, -0.050f}, {0.055f, 0.02f}, {0.060f, 0.06f}, {0.060f, 0.085f}, {0.0f, 0.086f}}, 32);
        else m.lathe({{0.022f, -0.062f}, {0.044f, -0.060f}, {0.046f, 0.f}, {0.044f, 0.060f}, {0.022f, 0.062f}}, 32);
        m.now = {{0.72f, 0.09f, 0.06f}, 0.3f, 0.8f, M_METAL};
        if (rear) m.lathe({{0.0f, -0.084f}, {0.020f, -0.083f}, {0.023f, -0.074f}}, 6, false);
        // discs: turned steel bands on alloy carriers
        auto disc = [&](float y, float ro, float ri) {
            d.now = {{0.60f, 0.59f, 0.58f}, 0.26f, 1.f, M_DISC};
            d.lathe({{ri, y - 0.0024f}, {ro, y - 0.0024f}, {ro, y + 0.0024f}, {ri, y + 0.0024f}, {ri, y - 0.0024f}}, 72, false);
            d.now = DARKMETAL;
            for (int k = 0; k < 9; k++) { float a = 2 * PI * k / 9; d.beam({0.045f * std::cos(a), y, 0.045f * std::sin(a)}, {(ri + 0.004f) * std::cos(a + 0.16f), y, (ri + 0.004f) * std::sin(a + 0.16f)}, 0.012f, 0.005f, {-std::sin(a), 0, std::cos(a)}); }
            d.lathe({{0.036f, y - 0.003f}, {0.050f, y - 0.003f}, {0.050f, y + 0.003f}, {0.036f, y + 0.003f}}, 32, false);
        };
        if (rear) disc(-0.088f, 0.1225f, 0.085f);
        else { disc(0.066f, 0.165f, 0.128f); disc(-0.066f, 0.165f, 0.128f); }
    }
    void wheels() {
        meshData f, fd, r, rd;
        wheel(f, fd, P->front, 0.047f, 5, false);
        wheel(r, rd, P->rear, 0.078f, 5, true);
        // the rear sprocket on the left
        r.now = GOLD;
        r.lathe({{0.050f, 0.113f}, {0.098f, 0.113f}, {0.098f, 0.119f}, {0.050f, 0.119f}, {0.050f, 0.113f}}, 60, false);
        wheelF.upload(f); discF.upload(fd); wheelR.upload(r); discR.upload(rd);
    }

    void swingarm() {
        meshData m;
        fvec hub{0, 0, float(P->rear.radius - P->rearLoad() / P->rear.kz)}, piv{float(P->swingPivotX), 0, float(P->swingPivotZ)};
        m.now = ALU;
        m.now.rough = 0.45f;
        // one-sided: a hollow casting down the left of the tyre, to the big eccentric hub
        std::vector<fvec> g;
        const int K = 18, S = 20;
        for (int k = 0; k <= K; k++) {
            float t = float(k) / K;
            fvec c = mixv(piv + fvec{0.02f, 0.085f, 0}, hub + fvec{-0.02f, 0.152f, 0.0f}, t) + fvec{0, 0.030f * std::sin(t * PI), 0.052f * std::sin(t * PI)};
            float h = 0.052f + 0.018f * std::sin(t * PI) - 0.004f * t, w = 0.026f - 0.004f * t;
            for (int j = 0; j < S; j++) { float b = 2 * PI * j / S, cb = std::cos(b), sb = std::sin(b); g.push_back(c + fvec{0, w * (cb < 0 ? -1.f : 1.f) * std::pow(std::fabs(cb), 0.6f), h * (sb < 0 ? -1.f : 1.f) * std::pow(std::fabs(sb), 0.6f)}); }
        }
        m.grid(g, K + 1, S, true, true);
        m.rod(piv + fvec{0, -0.12f, 0}, piv + fvec{0, 0.12f, 0}, 0.034f, 20);
        m.beam(piv + fvec{0, 0, 0}, piv + fvec{-0.13f, 0.06f, 0.02f}, 0.10f, 0.06f, {0, 1, 0});
        m.rod(hub + fvec{0, 0.120f, 0}, hub + fvec{0, 0.180f, 0}, 0.064f, 32);
        m.now = DARKMETAL;
        m.rod(hub + fvec{0, 0.180f, 0}, hub + fvec{0, 0.186f, 0}, 0.044f, 28);
        // rear caliper, under the arm's hub on the right
        m.now = {{0.14f, 0.14f, 0.15f}, 0.35f, 0.5f, M_PAINT};
        m.ellipsoid(hub + fvec{0.088f, -0.088f, -0.052f}, {0.040f, 0.026f, 0.026f}, 8, 14);
        m.now = DARKMETAL;
        m.beam(hub + fvec{0, -0.098f, 0}, hub + fvec{0.10f, -0.100f, -0.045f}, 0.008f, 0.030f, {0, 1, 0});
        // the chain: two runs and the turns round both sprockets
        m.now = STEEL;
        const float y = 0.116f, rr = 0.098f, rf = 0.041f;
        fvec fs = piv + fvec{0.065f, 0, 0.035f};
        fvec d = safeNorm(fs - hub), up = safeNorm(cross(d, {0, -1, 0}));
        if (up.z < 0) up = -up;
        for (float s : {-1.f, 1.f}) m.beam(hub + up * (rr * s) + fvec{0, y, 0}, fs + up * (rf * s) + fvec{0, y, 0}, 0.012f, 0.013f, {0, 1, 0});
        for (int k = 0; k < 14; k++) {
            auto on = [&](fvec c, float r, float a) { return c + (up * std::cos(a) - d * std::sin(a)) * r + fvec{0, y, 0}; };
            float a0 = PI * k / 14, a1 = PI * (k + 1) / 14;
            m.beam(on(hub, rr, a0), on(hub, rr, a1), 0.012f, 0.013f, {0, 1, 0});
            m.beam(on(fs, rf, -a0), on(fs, rf, -a1), 0.012f, 0.013f, {0, 1, 0});
        }
        m.now = CARB;   // hugger over the tyre
        float R = float(P->rear.radius) + 0.018f, cr = 0.112f;
        patch(m, [&](float a, float b) { float q = R - cr + cr * std::cos(b); return fvec{hub.x + q * std::sin(a), cr * std::sin(b), hub.z + q * std::cos(a)}; }, 0.15f, 1.35f, 18, -0.95f, 0.95f, 14, true);
        armM.upload(m);
    }

    // ---- engine_simulator's V4 ------------------------------------------------------------------
    // its mesh space (mm, front at -x, up is -y, the right side +z) -> the design frame
    static fmat fromMesh() {
        fmat m;
        const float k = 0.001f;
        m.at(0, 0) = -k; m.at(1, 2) = -k; m.at(2, 1) = -k; m.at(3, 3) = 1.f;
        return translate(CRANK) * rotateAboutY(-TILT) * m;
    }
    void addGroup(meshData &m, const group &g, const fmat &at, const material &mt, float bright = 0.55f) const {
        // its bright alloys are toned down to cast magnesium and grey paint
        auto tone = [bright](float x) { return (bright < 1.f ? 0.80f : 1.f) * std::min(1.f, std::pow(x * bright, 1 / 2.2f)); };
        paint p{{tone(mt.rgba[0]), tone(mt.rgba[1]), tone(mt.rgba[2])}, std::max(0.32f, mt.roughness), mt.metallic, M_METAL};
        m.now = p;
        std::uint32_t b = static_cast<std::uint32_t>(m.v.size());
        fmat keep = m.at;
        m.at = at;
        for (std::size_t v = 0; v < g.verts.size(); v += 6) m.add({g.verts[v], g.verts[v + 1], g.verts[v + 2]}, {g.verts[v + 3], g.verts[v + 4], g.verts[v + 5]});
        for (std::uint32_t k : g.idx) m.i.push_back(b + k);
        m.at = keep;
    }
    void engine(powertrain &e) {
        eng = e.model;
        fmat B = fromMesh();
        meshData fixed, block;
        for (std::size_t k = 0; k < eng.groups.size(); k++) {
            const group &g = eng.groups[k];
            const material &mt = eng.mats[g.mat];
            if (g.kind == STATIC) addGroup(fixed, g, B, mt);
            else if (g.kind == BLOCK) addGroup(block, g, B, mt);
            else {
                meshData m;
                addGroup(m, g, identity(), mt, 1.2f);
                moving q{gpuMesh{}, static_cast<int>(k)};
                q.m.upload(m);
                parts.push_back(std::move(q));
            }
        }
        // cases the bike adds: clutch and generator covers, sump, gearbox behind the crank
        meshData &c = fixed;
        c.now = {{0.20f, 0.20f, 0.21f}, 0.5f, 0.8f, M_METAL};
        c.rod({0.665f, -0.085f, 0.455f}, {0.665f, -0.122f, 0.455f}, 0.070f, 0.062f, 32);
        c.rod(CRANK + fvec{0, 0.10f, 0}, CRANK + fvec{0, 0.145f, 0}, 0.066f, 0.056f, 32);
        c.now = {{0.40f, 0.40f, 0.42f}, 0.5f, 0.85f, M_METAL};
        c.beam({0.80f, 0, 0.395f}, {0.575f, 0, 0.40f}, 0.25f, 0.15f, {0, 1, 0});
        c.beam({0.86f, 0, 0.325f}, {0.60f, 0, 0.325f}, 0.19f, 0.07f, {0, 1, 0});
        engineM.upload(fixed);
        blockM.upload(block);
        // the exhaust, as engine_simulator lays it out (and as its sound runs through it)
        exhaustModel x;
        x.build(e.layout, static_cast<int>(eng.cyls.size()));
        meshData h;
        for (const exhaustModel::pipe &q : x.pipes) {
            const pipeSpec &s = q.spec;
            for (const exhaustModel::segment &sg : q.segs) {
                float far = (s.cyl >= 0 ? 0.f : 600.f) + sg.s;
                h.now = {{s.rgba[0], s.rgba[1], s.rgba[2]}, s.rough, s.metal, s.metal > 0.5f ? M_HOT : M_PLAIN};
                h.ao = std::clamp(1.f - far / 700.f, 0.f, 1.f);
                std::uint32_t b = static_cast<std::uint32_t>(h.v.size());
                h.at = B;
                for (std::size_t v = 0; v < sg.mesh.v.size(); v += 6) h.add({sg.mesh.v[v], sg.mesh.v[v + 1], sg.mesh.v[v + 2]}, {sg.mesh.v[v + 3], sg.mesh.v[v + 4], sg.mesh.v[v + 5]});
                for (auto k : sg.mesh.i) h.i.push_back(b + static_cast<std::uint32_t>(k));
            }
        }
        exhaustM.upload(h);
        for (const outletSpec &o : e.layout.outlets) out.push_back(transformPoint(B, o.at));
        // the burning charge, for the see-through view: a unit cylinder along mesh -y
        meshData f;
        f.now = {{1.f, 0.50f, 0.16f}, 0.5f, 0.f, M_LIGHT};
        f.rod({0, 0, 0}, {0, 1, 0}, 1.f, 20);
        flameM.upload(f);
    }
    void drawEngine(renderer3d &r, const fmat &C, const bikePose &s) {
        r.draw(engineM, C);
        r.draw(exhaustM, C);
        if (!xray) { r.draw(blockM, C); return; }
        fmat B = C * fromMesh();
        float delta = float(s.theta - eng.cyls[0].theta0);
        engineModel &e = eng;
        fmat root = e.root;
        e.root = identity();
        poseEngine(e, delta, poseOf);
        e.root = root;
        for (const moving &q : parts) r.draw(q.m, B * poseOf[q.group]);
        if (r.shadowPass) return;
        // each cylinder's fire, in the space over its piston
        for (std::size_t c = 0; c < e.cyls.size() && c < 4; c++) {
            if (s.flame[c] < 0.04f) continue;
            const cylinderGeom &cg = e.cyls[c];
            cylinderPose now = solveCylinder(e, cg, delta);
            float crown = now.gudgeon.y - 34.f, deck = cg.deckY - 6.f;
            if (crown - deck < 2.f) deck = crown - 2.f;
            fmat F = B * bankMatrix(e, static_cast<int>(c)) * translate({cg.gudgeonX, deck, cg.zCentre}) * scaling({0.46f * cg.bore, crown - deck, 0.46f * cg.bore});
            r.surface.set("uAlpha", std::min(0.95f, s.flame[c]));
            r.draw(flameM, F);
            r.surface.set("uAlpha", 1.f);
        }
        r.blending(true);
        r.surface.set("uAlpha", 0.10f);
        r.draw(blockM, C);
        r.surface.set("uAlpha", 1.f);
        r.blending(false);
    }
};

}  // namespace moto
