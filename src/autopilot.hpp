// a rider for the demo and the tests: follows the circuit's racing line at its speed, with the same
// hands as the player (src/rider.hpp) and no other means
#pragma once
#include "rider.hpp"
#include "track.hpp"

namespace moto {

struct autopilot {
    double pace = 0.95;             // of the racing line's speed
    double throttle = 0.0, brake = 0.0, leanI = 0.0;

    void reset() { throttle = brake = leanI = 0.0; }

    playerInput drive(const bike &b, rider &r, const track &t, double dt) {
        playerInput p;
        const double v = std::max(3.0, b.speed());
        track::place at = t.locate(b.pos.x, b.pos.y, b.R.hint);
        // the line's own curvature a moment ahead (the rider leans before the bend starts), plus a pull
        // back to the line, no quicker than a bike at this speed can change its lean
        const double preview = lerpd(0.42, 0.62, clampd((v - 20.0) / 50.0, 0.0, 1.0));
        trackSample a = t.at(at.s + v * preview), here = t.at(at.s);
        v3 dir = unit({here.tx, here.ty, 0.0}), right{dir.y, -dir.x, 0.0};
        double slope = (t.at(at.s + 6.0).line - t.at(at.s - 6.0).line) / 12.0;   // the line crosses the road
        double e = at.lat - here.line, eV = dot(b.vel, right) - slope * dot(b.vel, dir);
        double w = lerpd(1.7, 0.95, clampd((v - 15.0) / 45.0, 0.0, 1.0));
        double pull = clampd(w * w * e + 1.9 * w * eV, -0.45 * GRAV, 0.45 * GRAV);
        double latMax = std::tan(50.0 * DEG);
        double lat = clampd(v * v * a.lineK / GRAV - pull / GRAV, -latMax, latMax);
        // as a share of the lean the rider would give a full key
        r.askLean = std::atan(lat);
        r.useAskLean = true;

        // speed: the profile a little ahead, so the brakes have time to bite
        double want = std::min(t.at(at.s + 0.16 * v).vLine, t.at(at.s + 0.35 * v).vLine + 1.5) * pace;
        double off = std::fabs(at.lat - t.at(at.s).line);
        if (off > 2.5) want *= clampd(1.0 - 0.05 * (off - 2.5), 0.45, 1.0);
        double ev = want - v;
        double leanUse = std::fabs(std::tan(rider::balance(b))) / 1.2;
        double room = std::sqrt(std::max(0.04, 1.0 - sq(std::min(0.98, leanUse))));
        double th = clampd(0.10 + 0.22 * ev, 0.0, 1.0) * lerpd(1.0, room, 0.75);
        double br = clampd((-ev - 0.35) * 0.30, 0.0, 1.0) * lerpd(0.25, 1.0, room);
        throttle = approach(throttle, br > 0.0 ? 0.0 : th, 3.5 * dt);
        brake = approach(brake, br, 6.0 * dt);
        p.throttle = throttle;
        p.frontBrake = brake;
        p.rearBrake = 0.25 * brake;
        return p;
    }
};

}  // namespace moto
