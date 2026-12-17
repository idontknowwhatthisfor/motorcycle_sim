// where you watch from: chase, close behind, the rider's own eyes, the tail, trackside and an orbit
#pragma once
#include "app/ridermodel.hpp"
#include "src/track.hpp"

namespace moto {

enum class camMode { chase, close, helmet, tail, trackside, orbit, COUNT };
inline const char *nameOf(camMode m) {
    static const char *N[] = {"chase camera", "close camera", "helmet camera", "tail camera", "trackside cameras", "orbit camera"};
    return N[static_cast<int>(m)];
}

struct cameraRig {
    camMode mode = camMode::chase;
    double orbitYaw = 2.5, orbitPitch = 0.16, orbitDist = 4.2;
    double yaw = 0.0, roll = 0.0, sit = 0.0, headYaw = 0.0, headRoll = 0.0, fov = 60.0;
    v3 tvAt;
    int tvIndex = -1;
    bool fresh = true;

    void next() { mode = static_cast<camMode>((static_cast<int>(mode) + 1) % static_cast<int>(camMode::COUNT)); fresh = true; }
    bool firstPerson() const { return mode == camMode::helmet; }

    // p: the bike, head: the rider's head in the world, look: where the bend goes (rad, right-positive)
    void update(cameraView &c, const bikePose &p, const v3 &head, double look, const track &t, int hint, double lean, double gLong, double dt, bool down, double clock) {
        m3 M = p.q.matrix();
        double v = norm(p.vel);
        v3 h = v > 4.0 && !down ? unit({p.vel.x, p.vel.y, 0.0}) : unit({M.x.x, M.x.y, 0.0});
        double want = std::atan2(h.y, h.x);
        if (fresh) { yaw = want; roll = 0; headYaw = look; headRoll = lean; }
        double lagT = down ? 1.2 : lerpd(0.30, 0.16, clampd(v / 60.0, 0, 1));
        yaw += std::remainder(want - yaw, 2 * PI_D) * lag(dt, lagT);
        roll += ((down ? 0.0 : lean) - roll) * lag(dt, down ? 0.6 : 0.18);
        sit += (gLong - sit) * lag(dt, 0.25);
        v3 f{std::cos(yaw), std::sin(yaw), 0.0}, r{f.y, -f.x, 0.0}, up{0, 0, 1};
        double grade = v > 5.0 ? clampd(p.vel.z / v, -0.2, 0.2) : 0.0, shake = sq(clampd(v / 85.0, 0, 1));
        auto wob = [&](double a, double b) { return std::sin(clock * a) * 0.6 + std::sin(clock * b + 1.3) * 0.4; };
        c.nearZ = 0.08f;
        double wantFov = 58.0;
        int h2 = hint;
        auto clear = [&](v3 &e, double least) { e.z = std::max(e.z, t.height(e.x, e.y, h2) + least); };
        if (mode == camMode::chase || mode == camMode::close) {
            bool close = mode == camMode::close;
            double d = (close ? 2.35 : 3.6) + 0.35 * sit, hgt = close ? 0.62 : 0.98;
            v3 at = p.pos + up * (close ? 0.42 : 0.38);
            v3 e = at - f * d + up * (hgt - grade * d) + r * (0.10 * std::sin(roll) * d);
            clear(e, 0.35);
            e += (r * wob(31, 47) + up * wob(37, 53)) * (0.006 * shake);
            v3 to = at + f * 6.0 + up * (grade * 6.0 + (close ? 0.15 : 0.12));
            v3 tilt = up + r * (0.24 * std::sin(roll));
            c.look(e, to, unit(tilt));
            wantFov = lerpd(close ? 60.0 : 54.0, close ? 76.0 : 70.0, shake);
        } else if (mode == camMode::helmet && !down) {
            headYaw += (look - headYaw) * lag(dt, 0.14);
            headRoll += (0.62 * lean - headRoll) * lag(dt, 0.10);   // the rider keeps the horizon half level
            v3 e = head + M.x * 0.02 + M.z * 0.045;
            e += (M.y * wob(61, 83) + M.z * wob(71, 97)) * (0.0016 * (0.25 + shake));
            double a = std::atan2(M.x.y, M.x.x) - 0.75 * headYaw;
            v3 ff = unit(v3{std::cos(a), std::sin(a), 0.0} + up * (0.75 * M.x.z - 0.205)), rr = unit(cross(ff, up));
            c.look(e, e + ff, up * std::cos(headRoll) + rr * std::sin(headRoll));
            wantFov = lerpd(72.0, 80.0, shake);
            c.nearZ = 0.045f;
        } else if (mode == camMode::tail && !down) {
            v3 e = p.pos + M.x * (-1.28) + M.z * 0.66;
            c.look(e, p.pos + M.x * 2.0 + M.z * 0.34, unit(M.z * 0.65 + up * 0.35));
            wantFov = lerpd(68.0, 80.0, shake);
        } else if (mode == camMode::orbit || down) {
            double y = orbitYaw + (mode == camMode::orbit && !down ? yaw : yaw), pi = orbitPitch, d = down ? std::max(5.0, orbitDist) : orbitDist;
            v3 at = p.pos + up * 0.12, e = at + v3{std::cos(y) * std::cos(pi), std::sin(y) * std::cos(pi), std::sin(pi)} * d;
            clear(e, 0.15);
            c.look(e, at);
            wantFov = 42.0;
        } else {  // trackside: the next post along, zooming with the bike
            track::place q = t.locate(p.pos.x, p.pos.y, hint);
            const double every = 230.0;
            int k = static_cast<int>(std::floor((q.s + 70.0) / every));
            if (k != tvIndex || fresh) {
                tvIndex = k;
                double s = k * every + 85.0;
                trackSample a = t.at(s);
                double side = a.k > 0.0015 ? -1 : a.k < -0.0015 ? 1 : (k % 2 ? 1 : -1);
                tvAt = t.point(s, side * ((side < 0 ? a.wallL : a.wallR) + 1.5)) + up * (k % 3 == 0 ? 6.0 : 2.2);
                fresh = true;
            }
            v3 d = p.pos - tvAt;
            c.look(tvAt, p.pos + p.vel * 0.02);
            wantFov = clampd(2.0 * std::atan(3.4 / std::max(5.0, norm(d))) / DEG, 5.0, 60.0);
        }
        fov = fresh || mode == camMode::trackside ? wantFov : fov + (wantFov - fov) * lag(dt, 0.3);
        c.fov = float(fov * DEG);
        fresh = false;
    }
};

}  // namespace moto
