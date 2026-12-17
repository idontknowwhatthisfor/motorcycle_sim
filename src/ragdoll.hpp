// the rider after a crash: a chain of weighted points held together by rods (Verlet), thrown off at the
// bike's speed, sliding and rolling to a stop on whatever is there
#pragma once
#include "ground.hpp"
#include <array>
#include <vector>

namespace moto {

// the rider's joints, also what the drawing (app/ridermodel.hpp) poses
enum joint { PELVIS, CHEST, NECK, HEAD, SHOULDER_L, ELBOW_L, HAND_L, SHOULDER_R, ELBOW_R, HAND_R, HIP_L, KNEE_L, FOOT_L, HIP_R, KNEE_R, FOOT_R, JOINTS };
using skeleton = std::array<v3, JOINTS>;

struct ragdoll {
    bool on = false;
    skeleton p{}, prev{};
    double slideV = 0.0;

    struct rod { int a, b; double len, stiff; bool minOnly; };
    std::vector<rod> rods;
    int hint = -1;

    void start(const skeleton &pose, const v3 &vel, const v3 &omega, const v3 &about, double dt) {
        on = true;
        p = pose;
        hint = -1;
        for (int i = 0; i < JOINTS; i++) {
            v3 v = vel + cross(omega, p[i] - about) * 0.6;
            prev[i] = p[i] - v * dt;
        }
        rods.clear();
        auto tie = [&](int a, int b, double s = 1.0) { rods.push_back({a, b, norm(p[a] - p[b]), s, false}); };
        auto apart = [&](int a, int b, double d) { rods.push_back({a, b, std::min(d, norm(p[a] - p[b])), 1.0, true}); };
        tie(PELVIS, CHEST); tie(CHEST, NECK); tie(NECK, HEAD); tie(PELVIS, NECK, 0.4); tie(CHEST, HEAD, 0.5);
        tie(CHEST, SHOULDER_L); tie(CHEST, SHOULDER_R); tie(NECK, SHOULDER_L); tie(NECK, SHOULDER_R); tie(SHOULDER_L, SHOULDER_R);
        tie(SHOULDER_L, ELBOW_L); tie(ELBOW_L, HAND_L); tie(SHOULDER_R, ELBOW_R); tie(ELBOW_R, HAND_R);
        tie(PELVIS, HIP_L); tie(PELVIS, HIP_R); tie(HIP_L, HIP_R); tie(CHEST, HIP_L, 0.5); tie(CHEST, HIP_R, 0.5);
        tie(HIP_L, KNEE_L); tie(KNEE_L, FOOT_L); tie(HIP_R, KNEE_R); tie(KNEE_R, FOOT_R);
        // joints do not fold flat
        apart(SHOULDER_L, HAND_L, 0.26); apart(SHOULDER_R, HAND_R, 0.26); apart(HIP_L, FOOT_L, 0.40); apart(HIP_R, FOOT_R, 0.40);
        apart(CHEST, KNEE_L, 0.34); apart(CHEST, KNEE_R, 0.34); apart(KNEE_L, KNEE_R, 0.16); apart(HEAD, PELVIS, 0.45);
    }

    void step(const groundModel &gm, double dt) {
        if (!on) return;
        static const double R[JOINTS] = {0.14, 0.15, 0.09, 0.145, 0.09, 0.06, 0.055, 0.09, 0.06, 0.055, 0.11, 0.075, 0.06, 0.11, 0.075, 0.06};
        if (hint < 0) {  // a knee or a shoulder may start inside the road: lift the rider out of it, at rest with it
            double lift = 0.0;
            for (int i = 0; i < JOINTS; i++) lift = std::max(lift, gm.at(p[i].x, p[i].y, hint).z + R[i] - p[i].z);
            for (int i = 0; i < JOINTS; i++) { p[i].z += lift; prev[i].z += lift; }
        }
        for (int i = 0; i < JOINTS; i++) {
            v3 v = (p[i] - prev[i]) * (1.0 - 0.15 * dt);
            prev[i] = p[i];
            p[i] += v;
            p[i].z -= GRAV * dt * dt;
        }
        for (int it = 0; it < 6; it++) {
            for (const rod &r : rods) {
                v3 d = p[r.b] - p[r.a];
                double l = norm(d);
                if (l < 1e-6 || (r.minOnly && l >= r.len)) continue;
                v3 c = d * (0.5 * r.stiff * (l - r.len) / l);
                p[r.a] += c;
                p[r.b] -= c;
            }
        }
        slideV = 0.0;
        for (int i = 0; i < JOINTS; i++) {
            groundHit g = gm.at(p[i].x, p[i].y, hint);
            double pen = g.z + R[i] - p[i].z;
            if (pen > 0.0) {
                v3 v = p[i] - prev[i];              // the speed it came in with, before it is pushed out
                p[i].z += pen;
                double vn = dot(v, g.n);
                v3 t = v - g.n * vn;
                double vt = norm(t), mu = g.surf == surface::gravel ? 1.1 : g.surf == surface::grass ? 0.6 : 0.55;
                // leather on the road: Coulomb friction, and no bounce to speak of
                double cut = std::min(1.0, mu * GRAV * dt * dt * 1.6 / std::max(vt, 1e-9));
                prev[i] = p[i] - t * (1.0 - cut) - g.n * clampd(-vn * 0.15, 0.0, 2.0 * dt);
                slideV = std::max(slideV, vt / dt);
            }
            if (g.wall < 0.1) {
                p[i] += g.wallN * (0.1 - g.wall);
                v3 v = p[i] - prev[i];
                double vn = dot(v, g.wallN);
                if (vn < 0.0) prev[i] = p[i] - (v - g.wallN * (1.25 * vn)) * 0.8;
            }
        }
    }
};

}  // namespace moto
