// the rider: a skeleton posed on the bike by what the simulated rider is doing (tucked, hung off, on
// the brakes, a foot down), or by the ragdoll after a crash, with leathers swept over it every frame
#pragma once
#include "app/bikemodel.hpp"
#include "src/ragdoll.hpp"

namespace moto {

struct riderPose {
    double tuck = 0, hang = 0, foot = 0, brake = 0, lean = 0, steer = 0, look = 0;  // look: rad, right-positive, where the bend goes
    double gearFoot = 0;                                                         // 0..1 while the left toe shifts
};

class riderModel {
public:
    static constexpr float UPPER = 0.300f, FORE = 0.275f, THIGH = 0.445f, SHIN = 0.440f;

    // joints in the design frame
    static skeleton pose(const riderPose &r, const bikeModel &bm, const bikePose &bp) {
        skeleton k{};
        auto L = [](double a, double b, double t) { return a + (b - a) * t; };
        const double tk = r.tuck, h = r.hang, ha = std::fabs(h), up = clampd(r.brake, 0.0, 1.0) * (1.0 - 0.5 * ha);
        double ang = L(L(40.0, 19.0, tk), 52.0, 0.8 * up) - 9.0 * ha;     // the back, from level
        v3 pel{L(L(0.355, 0.270, tk), 0.375, up), -0.135 * h, L(0.955, 0.945, tk) - 0.035 * ha};
        double ca = std::cos(ang * DEG), sa = std::sin(ang * DEG), spine = 0.500;
        double swing = 0.30 * h;                                           // the shoulders go further in than the hips
        v3 dir = unit({ca, -swing, sa - 0.16 * ha});
        v3 neck = pel + dir * spine;
        k[PELVIS] = pel;
        k[NECK] = neck;
        k[CHEST] = pel + dir * (0.62 * spine) + v3{-0.018, 0, 0.026};
        double roll = -0.42 * h;                                           // shoulders tipped toward the inside
        v3 side = unit(v3{0.16 * h, 1.0, roll} - dir * dot(v3{0.16 * h, 1.0, roll}, dir));
        v3 hipSide = unit({0.20 * h, 1.0, -0.12 * h});
        for (int s : {1, -1}) {
            int o = s > 0 ? 0 : 1;
            int SH = o ? SHOULDER_R : SHOULDER_L, EL = o ? ELBOW_R : ELBOW_L, HA = o ? HAND_R : HAND_L, HI = o ? HIP_R : HIP_L, KN = o ? KNEE_R : KNEE_L, FO = o ? FOOT_R : FOOT_L;
            k[SH] = neck - dir * 0.045 + side * (0.180 * s) - cross(dir, side) * 0.0;
            fvec g = bm.grip(s, bp);
            k[HA] = {g.x - 0.005, g.y, g.z + 0.018};
            bool inside = s * h < 0.0;                                    // left side is +y, hang + is to the right
            v3 pole = unit({-0.35, s * (0.75 + (inside ? 0.9 * ha : 0.0)), L(-0.75, -0.55, tk) - (inside ? 0.5 * ha : 0.0)});
            k[EL] = bend(k[SH], k[HA], UPPER, FORE, pole);
            k[HI] = pel + hipSide * (0.088 * s) - v3{0, 0, 0.012};
            fvec pg = bikeModel::peg(s);
            v3 foot{pg.x - 0.045, pg.y + 0.005 * s, pg.z + 0.078};
            if (s > 0) foot.z += 0.018 * std::sin(PI_D * r.gearFoot);
            v3 ground{0.40, 0.335, 0.095};
            if (s > 0) foot = lerp3(foot, ground, smooth01(r.foot)) + v3{0, 0.05 * std::sin(PI_D * smooth01(r.foot)), 0.0};
            v3 knee = unit({1.0, s * 0.34, 0.42});
            if (inside) knee = unit({lerpd(1.0, 0.62, ha), s * lerpd(0.34, 1.55, ha), lerpd(0.42, -0.28, ha)});
            if (s > 0) knee = unit(lerp3(knee, {1.0, 0.45, 0.10}, smooth01(r.foot)));
            k[FO] = foot;
            k[KN] = bend(k[HI], foot, THIGH, SHIN, knee);
        }
        v3 head = neck + unit({L(0.50, 0.86, tk), -0.22 * h, L(0.86, 0.50, tk)}) * 0.205;
        k[HEAD] = head;
        return k;
    }
    // the middle joint of two bones between a and b, bending toward the pole
    static v3 bend(const v3 &a, v3 b, double l1, double l2, const v3 &pole) {
        v3 d = b - a;
        double L = clampd(norm(d), 0.08, 0.998 * (l1 + l2));
        v3 u = unit(d);
        double x = (l1 * l1 - l2 * l2 + L * L) / (2 * L), h = std::sqrt(std::max(0.0, l1 * l1 - x * x));
        v3 p = pole - u * dot(pole, u);
        return a + u * x + unit(p) * h;
    }

    // joints in camera-relative world; fwd: where the helmet looks, up: its top; leftOf: the bike's left
    void build(const std::array<fvec, JOINTS> &j, fvec look, fvec headUp, fvec leftOf, bool hideHead) {
        meshData m;
        const paint RED{{0.76f, 0.035f, 0.035f}, 0.50f, 0.f, M_LEATHER}, BLK{{0.055f, 0.055f, 0.06f}, 0.55f, 0.f, M_LEATHER}, WHT{{0.84f, 0.84f, 0.82f}, 0.50f, 0.f, M_LEATHER},
            PUCK{{0.12f, 0.12f, 0.13f}, 0.35f, 0.f, M_PLAIN};
        // torso: sections from the seat to the collar
        fvec pel = j[PELVIS], che = j[CHEST], nek = j[NECK];
        fvec hipL = safeNorm(j[HIP_L] - j[HIP_R]), shL = safeNorm(j[SHOULDER_L] - j[SHOULDER_R]);
        std::vector<fvec> sp = curve({pel - safeNorm(che - pel) * 0.10f, pel, mixv(pel, che, 0.5f), che, nek, nek + safeNorm(j[HEAD] - nek) * 0.055f}, 5);
        const std::vector<std::pair<float, float>> wid{{0.f, 0.105f}, {0.12f, 0.160f}, {0.22f, 0.172f}, {0.40f, 0.146f}, {0.62f, 0.178f}, {0.76f, 0.176f}, {0.86f, 0.118f}, {1.f, 0.066f}},
            thk{{0.f, 0.085f}, {0.12f, 0.125f}, {0.22f, 0.130f}, {0.40f, 0.112f}, {0.62f, 0.126f}, {0.76f, 0.112f}, {0.86f, 0.082f}, {1.f, 0.066f}};
        skin(m, sp, [&](float t) { return safeNorm(mixv(hipL, shL, t)); }, [&](float t) { return std::pair<float, float>{table(wid, t), table(thk, t)}; }, 28,
             [&](float t, float a) {   // a: 0 the left flank, a quarter turn is the back
                 float b = std::sin(a), f = std::cos(a);
                 if (t < 0.24f) return BLK;
                 if (std::fabs(f) > 0.86f) return BLK;
                 if (t > 0.66f && t < 0.71f) return WHT;
                 if (b > 0.f && t > 0.71f && t < 0.84f) return RED;
                 if (t >= 0.84f) return BLK;
                 return b > 0.f ? RED : (t > 0.45f ? RED : BLK);
             });
        // the hump between the shoulders
        fvec along = safeNorm(nek - che), back = safeNorm(cross(along, shL));
        if (dot(back, mixv(pel, nek, 0.5f) - j[HAND_L]) < 0.f && false) back = -back;
        fmat keep = m.at;
        m.at = axesMatrix(along, shL, back, nek - along * 0.075f + back * 0.085f);
        m.now = BLK;
        m.ellipsoid({0, 0, 0}, {0.135f, 0.070f, 0.052f}, 10, 16);
        m.at = keep;

        for (int s : {0, 1}) {
            fvec sh = j[s ? SHOULDER_R : SHOULDER_L], el = j[s ? ELBOW_R : ELBOW_L], ha = j[s ? HAND_R : HAND_L], hi = j[s ? HIP_R : HIP_L], kn = j[s ? KNEE_R : KNEE_L], fo = j[s ? FOOT_R : FOOT_L];
            fvec out = s ? -leftOf : leftOf;
            // arm: one sleeve from inside the shoulder to the cuff, bending at the elbow
            fvec in = mixv(sh, nek, 0.45f);
            limb(m, {in, sh, mixv(sh, el, 0.5f), el, mixv(el, ha, 0.5f), mixv(el, ha, 0.93f)}, {0.080f, 0.080f, 0.060f, 0.052f, 0.050f, 0.036f}, out, 16, [&](float t, float a) {
                bool outer = std::cos(a) > 0.45f;
                if (t < 0.22f) return outer ? WHT : RED;
                if (t > 0.54f && t < 0.66f) return BLK;
                return outer ? RED : BLK;
            });
            m.now = PUCK;
            m.ellipsoid(sh + safeNorm(out + (sh - che) * 1.5f) * 0.066f, {0.040f, 0.040f, 0.040f}, 8, 12);
            // glove
            fvec wr = mixv(el, ha, 0.90f), gd = safeNorm(ha - el);
            m.now = BLK;
            m.tube({wr - gd * 0.045f, wr, ha - gd * 0.012f}, {0.043f, 0.039f, 0.036f}, 12, true);
            m.at = axesMatrix(gd, safeNorm(cross(safeNorm(cross(gd, out)), gd)), safeNorm(cross(gd, out)), ha);
            m.ellipsoid({0.008f, 0, 0}, {0.048f, 0.046f, 0.034f}, 10, 14);
            m.now = RED;
            m.ellipsoid({0.0f, 0.0f, s ? -0.026f : 0.026f}, {0.026f, 0.032f, 0.016f}, 8, 12);
            m.at = keep;
            // leg
            fvec hin = mixv(hi, pel, 0.35f);
            limb(m, {hin, hi, mixv(hi, kn, 0.5f), kn, mixv(kn, fo, 0.42f), mixv(kn, fo, 0.82f)}, {0.102f, 0.104f, 0.084f, 0.066f, 0.062f, 0.048f}, out, 18, [&](float t, float a) {
                bool outer = std::cos(a) > 0.35f;
                if (t > 0.50f && t < 0.68f) return BLK;
                if (t < 0.46f) return outer ? RED : BLK;
                return outer ? WHT : BLK;
            });
            m.now = PUCK;   // knee slider
            fvec kOut = safeNorm(out + safeNorm(kn - mixv(hi, fo, 0.5f)) * 0.8f);
            m.at = axesMatrix(safeNorm(fo - kn), safeNorm(cross(kOut, safeNorm(fo - kn))), kOut, kn + kOut * 0.060f + (fo - kn) * 0.10f);
            m.ellipsoid({0, 0, 0}, {0.052f, 0.038f, 0.018f}, 8, 14);
            m.at = keep;
            // boot
            fvec sd = safeNorm(fo - kn);
            m.now = BLK;
            m.tube({mixv(kn, fo, 0.60f), mixv(kn, fo, 0.75f), fo - sd * 0.02f, fo + sd * 0.03f}, {0.057f, 0.056f, 0.045f, 0.044f}, 16, true);
            fvec toe = safeNorm(look - headUp * dot(look, headUp));
            toe = safeNorm(toe - sd * dot(toe, sd) * 0.9f + sd * 0.12f);
            fvec dn = safeNorm(sd - toe * dot(sd, toe)), w = cross(toe, dn);
            m.at = axesMatrix(toe, w, dn, fo + dn * 0.045f + toe * 0.055f);
            m.ellipsoid({0, 0, 0}, {0.128f, 0.044f, 0.036f}, 10, 16);
            m.now = WHT;
            m.ellipsoid({0.020f, 0, -0.012f}, {0.070f, 0.0455f, 0.028f}, 8, 14);
            m.now = BLK;
            m.box({-0.115f, -0.036f, 0.018f}, {0.105f, 0.036f, 0.038f});
            m.at = keep;
        }
        if (!hideHead) helmet(m, j[HEAD], look, headUp);
        mesh.upload(m, GL_STREAM_DRAW);
    }
    void draw(renderer3d &r) const {
        if (!r.shadowPass) r.surface.set("uWorldMask", 0.f);
        r.draw(mesh, identity());
        if (!r.shadowPass) r.surface.set("uWorldMask", 1.f);
    }

private:
    gpuMesh mesh;

    template <class Side, class Size, class Col>
    static void skin(meshData &m, const std::vector<fvec> &c, Side side, Size size, int n, Col colour) {
        const int K = static_cast<int>(c.size());
        std::vector<fvec> g(static_cast<std::size_t>(K) * n);
        for (int k = 0; k < K; k++) {
            float t = float(k) / (K - 1);
            fvec d = safeNorm(c[std::min(k + 1, K - 1)] - c[std::max(k - 1, 0)]), s = side(t);
            s = safeNorm(s - d * dot(s, d));
            fvec b = cross(d, s);
            auto [w, h] = size(t);
            for (int q = 0; q < n; q++) { float a = 2 * PI * q / n; g[static_cast<std::size_t>(k) * n + q] = c[k] + s * (w * std::cos(a)) + b * (h * std::sin(a)); }
        }
        std::uint32_t base = m.grid(g, K, n, true);
        for (int k = 0; k < K; k++)     // colours by panel
            for (int q = 0; q <= n; q++) {
                paint p = colour(float(k) / (K - 1), 2 * PI * q / n);
                vtx &v = m.v[base + static_cast<std::uint32_t>(k * (n + 1) + q)];
                v.c[0] = meshData::b8(p.c.x); v.c[1] = meshData::b8(p.c.y); v.c[2] = meshData::b8(p.c.z);
                v.m[0] = meshData::b8(p.rough); v.m[1] = 0; v.m[2] = p.id;
            }
        std::vector<fvec> e(g.end() - n, g.end());
        m.now = colour(1.f, 0.f);
        m.cap(e.data(), n, true);
    }
    template <class Col>
    static void limb(meshData &m, const std::vector<fvec> &p, const std::vector<float> &r, fvec out, int n, Col colour) {
        const int S = 5;
        std::vector<fvec> c = curve(p, S);
        // round the bend off a little more than the spline does
        std::vector<fvec> q = c;
        for (int it = 0; it < 2; it++) { for (std::size_t k = 1; k + 1 < c.size(); k++) q[k] = (c[k - 1] + c[k] * 2.f + c[k + 1]) * 0.25f; c = q; }
        const float span = float(r.size() - 1);
        skin(m, c, [&](float) { return out; }, [&](float t) {
            float f = t * span;
            int k = std::min(static_cast<int>(f), static_cast<int>(r.size()) - 2);
            float u = f - k, w = r[k] + (r[k + 1] - r[k]) * (u * u * (3 - 2 * u));
            return std::pair<float, float>{w, w};
        }, n, colour);
    }

    static void helmet(meshData &m, fvec at, fvec look, fvec up) {
        fvec f = safeNorm(look), l = safeNorm(cross(up, f)), u = cross(f, l);
        fmat keep = m.at;
        m.at = axesMatrix(f, l, u, at);
        auto shell = [](float a, float b) {   // a round from the front, b from the crown down
            float s = std::sin(b), c = std::cos(b), ca = std::cos(a);
            float lx = ca > 0 ? 0.128f + 0.020f * float(smooth01((-c - 0.05) / 0.5)) : 0.142f;   // the chin bar juts out
            return fvec{lx * s * ca - 0.006f, 0.1135f * s * std::sin(a), 0.134f * c - (c < 0 ? 0.004f * c : 0.f)};
        };
        auto part = [&](paint p, float a0, float a1, int na, float b0, float b1, int nb, float lift) {
            m.now = p;
            std::vector<fvec> g;
            for (int i = 0; i <= nb; i++) for (int k = 0; k <= na; k++) { fvec q = shell(a0 + (a1 - a0) * k / na, b0 + (b1 - b0) * i / nb); g.push_back(q * (1.f + lift)); }
            m.grid(g, nb + 1, na + 1, false);
        };
        const paint RED{{0.80f, 0.030f, 0.030f}, 0.25f, 0.f, M_PAINT}, WHT{{0.88f, 0.88f, 0.86f}, 0.25f, 0.f, M_PAINT}, BLK{{0.03f, 0.03f, 0.035f}, 0.3f, 0.f, M_PAINT}, VIS{{0.020f, 0.028f, 0.045f}, 0.04f, 0.25f, M_PAINT};
        part(WHT, -PI, PI, 40, 0.001f, 2.48f, 24, 0.f);
        part(RED, -PI, PI, 40, 0.05f, 0.62f, 8, 0.004f);
        part(BLK, -PI, PI, 40, 0.62f, 0.70f, 2, 0.005f);
        part(RED, 1.35f, 2 * PI - 1.35f, 26, 1.50f, 2.10f, 8, 0.004f);
        part(BLK, -1.28f, 1.28f, 28, 1.12f, 1.86f, 10, 0.006f);
        part(VIS, -1.20f, 1.20f, 28, 1.16f, 1.80f, 10, 0.022f);
        part(BLK, -0.42f, 0.42f, 10, 2.05f, 2.22f, 3, 0.006f);
        part(BLK, -PI, PI, 40, 2.40f, 2.62f, 3, -0.02f);
        m.now = BLK;   // the spoiler behind the crown
        m.beam({-0.095f, -0.052f, 0.088f}, {-0.165f, -0.040f, 0.070f}, 0.012f, 0.012f, {0, 1, 0});
        m.beam({-0.095f, 0.052f, 0.088f}, {-0.165f, 0.040f, 0.070f}, 0.012f, 0.012f, {0, 1, 0});
        m.beam({-0.135f, -0.048f, 0.082f}, {-0.135f, 0.048f, 0.082f}, 0.060f, 0.007f, {1, 0, 0});
        m.at = keep;
    }
};

}  // namespace moto
