// a motorcycle tyre: a torus rolling on the ground.
//
//  - contact: the ground touches the round cross-section wherever the lean puts it, so the contact
//    patch walks sideways over the crown and the rolling radius shrinks as the bike leans. That alone
//    gives the overturning moment and much of the "stands up when you brake in a corner" steer.
//  - forces: a slip curve on the combined normalised slip (slip ratio, slip angle and camber all scaled
//    to the same initial slope over the available friction), so driving or braking uses up cornering
//    grip and the other way round. Camber thrust carries most of the cornering force: a steady 45 deg
//    corner needs only a degree or two of slip angle.
//  - relaxation: the carcass deflects and the force builds up over a rolled distance, which is also
//    what holds the bike still when it stands.
//  - the tread's temperature: slip and flexing heat it, the air cools it, and grip peaks warm.
#pragma once
#include "ground.hpp"
#include "params.hpp"

namespace moto {

struct wheelState {
    // state
    double travel = 0.0, travelV = 0.0;  // suspension, + compression
    double omega = 0.0, angle = 0.0;     // spin, rad/s forward
    double ux = 0.0, uy = 0.0;           // carcass deflection, m: along and to the left
    double temp = 68.0;                  // C, tread
    int hint = -1;
    // this step's results
    bool onGround = false;
    double load = 0.0;                   // N
    double fx = 0.0, fy = 0.0;           // N along the wheel's heading, and to its left
    double kappa = 0.0, alpha = 0.0, camber = 0.0;  // slip ratio, slip angle (rad, + sliding left), lean right-positive
    double use = 0.0;                    // normalised slip over the peak's: 1 is the limit, more is sliding
    double slideV = 0.0;                 // m/s the contact patch slides
    double mu = 1.0;
    double vx = 0.0;                     // m/s, the contact's speed along the heading
    double re = 0.3;                     // m, rolling radius now
    double trailNow = 0.0;
    double brake = 0.0;                  // N m the caliper applied
    v3 axle, contact, h{1, 0, 0}, l{0, 1, 0}, n{0, 0, 1};
    surface surf = surface::asphalt;
    groundHit ground;
};

// grip against tread temperature: cold tyres are treacherous, hot ones go greasy
inline double tempGrip(double t) {
    if (t < 85.0) return 1.0 - 0.22 * sq((85.0 - t) / 70.0);
    return 1.0 - 0.20 * sq((t - 85.0) / 60.0);
}
// what the normalised combined slip is at the curve's peak
inline double peakSlip(const tyreParams &P) { return P.shape * std::tan(0.5 * PI_D / P.shape); }

// contact point and frame from the axle's position and direction (pointing left)
inline void tyreContact(const tyreParams &P, wheelState &w, const v3 &axle, const v3 &axleDir, const groundModel &gm) {
    w.axle = axle;
    groundHit g = gm.at(axle.x, axle.y, w.hint);
    v3 n = g.n, p;
    for (int k = 0; k < 2; k++) {
        double s = dot(n, axleDir);
        v3 down = n - axleDir * s;                 // "up" in the wheel's plane
        down = unit(down) * -1.0;
        p = axle + down * (P.radius - P.crown) - n * P.crown;
        g = gm.at(p.x, p.y, w.hint);
        n = g.n;
    }
    w.ground = g;
    w.surf = g.surf;
    w.n = n;
    w.contact = p;
    w.contact.z = std::min(p.z, g.z);
    double gap = (p.z - (g.z + roughness(g.surf, p.x, p.y))) * n.z;
    w.onGround = gap < 0.0;
    w.load = -gap;                                 // the penetration, until tyreForces turns it into a force
    if (!w.onGround) { w.load = 0.0; w.contact = p; }
    w.h = unit(cross(axleDir, n));
    w.l = cross(n, w.h);
    w.camber = std::asin(clampd(dot(axleDir, n), -1.0, 1.0));
    w.re = P.radius - P.crown + P.crown * std::cos(w.camber) - 0.33 * std::max(0.0, w.load);
}

// forces from the contact's velocity (the wheel's carrier at the contact point, without its spin)
inline void tyreForces(const tyreParams &P, wheelState &w, const v3 &vel, double dt) {
    w.vx = dot(vel, w.h);
    double vy = dot(vel, w.l), vn = dot(vel, w.n);
    if (!w.onGround) {
        w.fx = w.fy = w.kappa = w.alpha = w.use = w.slideV = w.trailNow = 0.0;
        w.ux = w.uy = 0.0;
        return;
    }
    double fz = std::max(0.0, P.kz * w.load - P.cz * vn);
    w.load = fz;
    double speed = std::fabs(w.vx);
    double vsx = w.vx - w.omega * w.re;            // + braking
    // the carcass: pushed by the sliding speeds, recovering as it rolls
    w.ux += (-vsx - speed / P.relaxLong * w.ux) * dt;
    w.uy += (-vy - speed / P.relaxLat * w.uy) * dt;
    w.mu = P.mu * propsOf(w.surf).grip * tempGrip(w.temp) * (1.0 - P.loadSens * (fz / P.load0 - 1.0));
    w.mu = std::max(w.mu, 0.15);
    const double sPk = peakSlip(P);
    // near a standstill the deflection is a spring; a little damping keeps it from ringing
    double low = speed < 2.5 ? 0.5 * (1.0 + std::cos(PI_D * speed / 2.5)) : 0.0;
    double kap = w.ux / P.relaxLong - low * 0.06 * vsx;
    double tanA = w.uy / P.relaxLat - low * 0.06 * vy;
    double sx = P.kKappa * kap / w.mu;
    double sy = (P.kAlpha * tanA - P.kGamma * w.camber) / w.mu;
    double s = std::hypot(sx, sy);
    // a sliding tyre does not wind its carcass up for ever
    double sMax = speed < 3.0 ? 1.6 * sPk : 9.0 * sPk;
    if (s > sMax) {
        double k = sMax / s;
        w.ux *= k;
        w.uy *= k;
        sx *= k;
        sy *= k;
        s = sMax;
    }
    double f = s > 1e-9 ? std::sin(P.shape * std::atan(s / P.shape)) / s : 1.0;
    w.fx = w.mu * fz * f * sx;
    w.fy = w.mu * fz * f * sy;
    w.use = s / sPk;
    w.kappa = kap;
    w.alpha = std::atan(tanA);
    w.trailNow = P.trail * std::max(0.0, 1.0 - w.use);
    // how fast the patch really slides: the creep below the peak is elastic, past it it is sliding
    double slide = std::hypot(vsx, vy);
    w.slideV = slide * smooth01((w.use - 0.55) / 0.8);
}

inline void tyreHeat(const tyreParams &P, wheelState &w, double airSpeed, double dt) {
    // the work the patch does sliding and creeping; a good half of it stays in the tread
    double power = 0.0;
    if (w.onGround) {
        power = 0.55 * (std::fabs(w.fx * w.kappa * w.vx) + std::fabs(w.fy * std::tan(w.alpha) * w.vx));
        power += 0.060 * w.load * std::fabs(w.vx) * (0.35 + std::fabs(w.camber));  // flexing
    }
    power = std::min(power, 60e3);
    double cool = 14.0 + 0.95 * std::fabs(airSpeed);                                     // W/K
    w.temp += (power - cool * (w.temp - 28.0)) / P.heatCap * dt;
    w.temp = clampd(w.temp, 20.0, 160.0);
}

}  // namespace moto
