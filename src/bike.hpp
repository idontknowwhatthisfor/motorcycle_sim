// the motorcycle: a six-degree-of-freedom main body (frame, engine and rider) with a steered front
// assembly, a telescopic fork, a swingarm, two spinning wheels on torus tyres, and engine_simulator's
// V4 driving the rear one. Nothing about balance, countersteering, wheelies, stoppies, highsides or
// tank slappers is scripted: they come out of these equations, and the rider (src/rider.hpp) only
// pushes on the bars, the levers and the pegs.
//
//   body        total momentum: the road's forces at the two contact patches, the air, gravity, and the
//               floor where bodywork touches it. Rotation: those forces' moments about the CG, less
//               the rate of change of the wheels' and the crank's spin momentum (the gyroscopic
//               moments, the squat reaction under power, the nose dropping when you brake in the air;
//               the V4's crank turns backwards and takes some of the wheels' away)
//   steering    the rider's and the damper's torque, the road's force about the raked steering axis
//               (trail, and the contact patch walking off-centre as it leans), the front wheel's
//               gyroscopic precession. Steering into a lean, weave and wobble live here
//   suspension  each unsprung mass on its spring and damper. The fork slides along the steering axis,
//               so braking dives it; the swingarm's squat line decides how much power extends it
//   electronics cornering ABS, traction and wheelie control, engine brake control. The last three act
//               only through the fuel and the throttle the ECU gives the engine
//
// Frames: the design frame (src/params.hpp) has its origin on the ground under the rear axle at rest; the body
// frame is the same one moved to the CG. One step is 0.5 ms with 20 engine steps inside.
#pragma once
#include "powertrain.hpp"

namespace moto {

const double BIKE_DT = 1.0 / 2000.0;
const int ENGINE_STEPS = 20;

// what reaches the bike from the rider's hands, feet and body
struct bikeInputs {
    double steerTorque = 0.0;   // N m on the bars, right-positive
    double throttle = 0.0, frontBrake = 0.0, rearBrake = 0.0;  // 0..1
    double lever = 1.0;         // clutch engagement, 1 home
    v3 bodyShift;               // m, where the rider has moved the whole CG to, body frame
    double bodyRoll = 0.0;      // N m the rider's body (hips, pegs, feet on the ground) puts into roll, right-positive
    double tuck = 0.0;          // 0 sitting up .. 1 behind the screen
    double turning = 0.0;       // 0..1: leaned, or about to be: the ECU keeps weight on the front to steer with
};

// a piece of bodywork that can touch the ground
struct hardPoint {
    v3 at;            // design frame
    double k;         // N/m
    double mu;
    bool crash;       // touching this means the bike is down
    const char *name;
};

struct bike {
    bikeParams P;
    electronics E;
    std::unique_ptr<powertrain> engine;

    // state
    v3 pos, vel;                // CG
    quat q;
    v3 omega;                   // rad/s, world
    double steer = 0.0, steerV = 0.0;  // right-positive
    wheelState F, R;
    v3 shift, shiftV;           // CG offset from its design place, body frame
    double time = 0.0;

    // results of the last step
    v3 accel;                   // m/s^2, CG, smoothed over 20 ms
    v3 accelRaw;
    double gLong = 0.0, gLat = 0.0;       // g along and to the right of the heading, smoothed for readouts
    double brakeF = 0.0, brakeR = 0.0;    // hydraulic pressure 0..1 after the ABS
    double lineF = 0.0, lineR = 0.0;      // what the levers ask for
    double absF = 1.0, absR = 1.0;        // what the ABS lets through
    double liftF = 1.0;                   // ... and what the rear-lift control does
    bool absActive = false, tcActive = false, wcActive = false, launchActive = false;
    double trim = 1.0, tcInt = 0.0, wcInt = 0.0;
    double airSpeed = 0.0;
    double scrape = 0.0;                  // N, bodywork on the ground
    v3 scrapeAt;
    double impact = 0.0;                  // m/s, the hardest hit of bodywork or barrier since it was read
    bool down = false;                    // bodywork that should not touch the ground has
    bool hitWall = false;
    double ebThrottle = 0.0;
    double wallDist = 1e9;
    double steerFeel = 0.0;               // N m, what the front tyre feeds back into the bars
    double brakeSteer = 0.0;              // N m of it from braking or driving on the side of the tyre
    double loadF = 0.0, loadR = 0.0;      // N on the wheels, and
    double driveF = 0.0;                  // N of drive at the rear, smoothed over the firing pulses as the ECU sees them

    std::vector<hardPoint> hard = {
        {{0.60, 0.245, 0.325}, 9e3, 0.35, false, "left peg"},   {{0.60, -0.245, 0.325}, 9e3, 0.35, false, "right peg"},
        {{0.62, 0.150, 0.28}, 45e3, 0.45, true, "left belly"},  {{0.62, -0.150, 0.28}, 45e3, 0.45, true, "right belly"},
        {{1.08, 0.335, 0.90}, 35e3, 0.50, true, "left bar"},    {{1.08, -0.335, 0.90}, 35e3, 0.50, true, "right bar"},
        {{1.02, 0.24, 0.58}, 40e3, 0.42, true, "left fairing"}, {{1.02, -0.24, 0.58}, 40e3, 0.42, true, "right fairing"},
        {{0.30, 0.20, 0.80}, 40e3, 0.45, true, "left seat"},    {{0.30, -0.20, 0.80}, 40e3, 0.45, true, "right seat"},
        {{-0.22, 0.0, 0.93}, 40e3, 0.45, true, "tail"},         {{1.42, 0.0, 0.92}, 40e3, 0.45, true, "nose"},
        {{0.72, 0.0, 1.12}, 40e3, 0.45, true, "tank"},          {{0.0, 0.17, 0.32}, 45e3, 0.40, true, "left axle"},
        {{0.0, -0.17, 0.32}, 45e3, 0.40, true, "right axle"},   {{0.75, 0.0, 0.12}, 45e3, 0.45, false, "belly pan"},
    };

    // ---- geometry -------------------------------------------------------------------------------
    m3 rot() const { return q.matrix(); }
    v3 toBody(const v3 &design) const { return {design.x - P.cgX, design.y, design.z - P.cgH}; }
    v3 pointWorld(const m3 &M, const v3 &design) const { return pos + M * (toBody(design) - shift); }
    v3 steerAxisB() const { return {-std::sin(P.rake), 0.0, std::cos(P.rake)}; }  // up the steering head
    double frontRest() const { return P.front.radius - P.frontLoad() / P.front.kz; }  // axle height at rest
    double rearRest() const { return P.rear.radius - P.rearLoad() / P.rear.kz; }
    v3 frontAxleDesign(double st, double travel) const {
        v3 s = steerAxisB(), g{P.wheelbase + P.trail, 0.0, 0.0}, a{P.wheelbase, 0.0, frontRest()};
        return g + rotateAbout(a - g, s, -st) + s * travel;
    }
    v3 rearAxleDesign(double travel) const {
        // on the swingarm's arc
        v3 piv{P.swingPivotX, 0.0, P.swingPivotZ}, a{0.0, 0.0, rearRest()};
        double len = norm(a - piv), z = a.z - piv.z + travel;
        z = clampd(z, -0.95 * len, 0.95 * len);
        return {piv.x - std::sqrt(len * len - z * z), 0.0, piv.z + z};
    }
    // readouts
    v3 heading() const { m3 M = rot(); v3 h{M.x.x, M.x.y, 0.0}; return norm(h) > 1e-6 ? unit(h) : v3{1, 0, 0}; }
    double yaw() const { v3 h = heading(); return std::atan2(h.y, h.x); }
    double lean() const { return std::asin(clampd(rot().y.z, -1.0, 1.0)); }    // right-positive
    double leanRate() const { v3 y = rot().y; return cross(omega, y).z / std::max(0.2, std::sqrt(1.0 - sq(y.z))); }
    double pitch() const { return std::asin(clampd(rot().x.z, -1.0, 1.0)); }   // nose up positive
    double speed() const { return dot(vel, heading()); }
    bool frontUp() const { return !F.onGround; }
    bool rearUp() const { return !R.onGround; }

    // ---- setting it down ------------------------------------------------------------------------
    // the rear contact at (x, y), heading yaw, moving at v with the wheels turning and a gear to suit
    void place(const groundModel &gm, double x, double y, double yawAt, double v, bool running, int gear = 0) {
        int hint = -1;
        v3 fwd{std::cos(yawAt), std::sin(yawAt), 0.0};
        double zr = gm.at(x, y, hint).z, zf = gm.at(x + fwd.x * P.wheelbase, y + fwd.y * P.wheelbase, hint).z;
        double pit = std::atan2(zf - zr, P.wheelbase);
        q = quat::axisAngle({0, 0, 1}, yawAt) * quat::axisAngle({0, 1, 0}, -pit);
        m3 M = rot();
        pos = v3{x, y, zr} + M * v3{P.cgX, 0.0, P.cgH};
        vel = M.x * v;
        omega = accel = accelRaw = shift = shiftV = v3{};
        steer = steerV = 0.0;
        F = wheelState{};
        R = wheelState{};
        F.omega = v / frontRest();
        R.omega = v / rearRest();
        absF = absR = liftF = trim = 1.0;
        tcInt = wcInt = 0.0;
        brakeF = brakeR = lineF = lineR = gLong = gLat = scrape = impact = ebThrottle = steerFeel = brakeSteer = 0.0;
        loadF = P.frontLoad();
        loadR = P.rearLoad();
        driveF = 0.0;
        down = hitWall = false;
        if (running != engine->running() || !running) engine->reset(running);
        drivetrain &d = engine->sim.drive;
        d.gear = d.targetGear = gear;
        d.qsPhase = 0;
        d.dogsFree = false;
        if (gear > 0 && running) {
            double om = std::max(engine->sim.P.idleRpm * 2.0 * PI_D / 60.0, R.omega * d.P.finalDrive * d.ratio());
            engine->sim.omega = engine->omegaC0 = om;
            engine->sim.rpmFilt = engine->sim.rpm();
            d.omegaIn = om;
        }
    }

    // ---- one step -------------------------------------------------------------------------------
    template <class Sample> void step(const bikeInputs &in, const groundModel &gm, Sample &&sample) {
        const double dt = BIKE_DT;
        time += dt;
        const m3 M = rot();

        // the rider moves about on the bike: the CG goes with them, the bike the other way
        {
            const double w = 7.0;  // rad/s: hanging off takes about half a second
            v3 a = (in.bodyShift - shift) * (w * w) - shiftV * (2.0 * w);
            shiftV += a * dt;
            shift += shiftV * dt;
        }
        auto velAt = [&](const v3 &p) { return vel + cross(omega, p - pos) - M * shiftV; };

        // ---- wheels on the ground
        const v3 sB = steerAxisB(), sW = M * sB;                 // up the steering axis
        const v3 axleFB = frontAxleDesign(steer, F.travel);
        const v3 yF = M * rotateAbout({0, 1, 0}, sB, -steer), yR = M.y;
        const v3 axF = pointWorld(M, axleFB), axR = pointWorld(M, rearAxleDesign(R.travel));
        const v3 upR = M.z;                                       // the rear wheel's travel
        tyreContact(P.front, F, axF, yF, gm);
        tyreContact(P.rear, R, axR, yR, gm);
        const v3 omF = omega - sW * steerV;                       // the front assembly's own rotation
        v3 vAxF = velAt(axF) + sW * F.travelV + cross(-sW * steerV, axF - pointWorld(M, {P.wheelbase + P.trail, 0, 0}));
        v3 vAxR = velAt(axR) + upR * R.travelV;
        auto contactVel = [](const v3 &vAx, const v3 &om, const v3 &axle, const v3 &at, const v3 &y) {
            return vAx + cross(om - y * dot(om, y), at - axle);
        };
        tyreForces(P.front, F, contactVel(vAxF, omF, axF, F.contact, yF), dt);
        tyreForces(P.rear, R, contactVel(vAxR, omega, axR, R.contact, yR), dt);
        auto roadForce = [](const wheelState &w) { return w.n * w.load + w.h * w.fx + w.l * w.fy; };
        v3 fF = roadForce(F), fR = roadForce(R);
        // soft ground ploughs: straight against the wheel's motion
        for (auto [w, f] : {std::pair<wheelState *, v3 *>{&F, &fF}, {&R, &fR}}) {
            double d = propsOf(w->surf).drag * w->load;
            if (d > 0.0) *f -= w->h * (d * std::tanh(w->vx / 1.5));
        }

        // ---- brakes and the ECU
        electronicsStep(in, dt);
        // front wheel: the road turns it, the discs and rolling resistance hold it
        double omegaF0 = F.omega, omegaR0 = R.omega;
        {
            double roll = P.front.crr * F.load * F.re;
            double om = F.omega - F.fx * F.re / P.spinF * dt;
            double stop = (P.frontTorque * brakeF + roll) / P.spinF * dt;
            double br = clampd(om, -stop, stop);
            F.omega = om - br;
            F.brake = std::max(0.0, std::fabs(br) * P.spinF / dt - roll) * signd(br);
            F.angle += F.omega * dt;
        }
        engine->sim.pedalTarget = std::max(in.throttle, ebThrottle);
        engine->sim.hostTrim = trim;
        engine->lever = in.lever;
        double rollR = P.rear.crr * R.load * R.re;
        engine->advance(ENGINE_STEPS, R, P.spinR, R.fx * R.re, P.rearTorque * brakeR + rollR, speed(), sample);
        R.brake = std::max(0.0, std::fabs(R.brake) - rollR) * signd(R.brake);
        R.angle += R.omega * dt;

        // ---- suspension
        const v3 gA = v3{0, 0, -GRAV} - accel;                   // what the unsprung masses feel besides the road
        double aTravF, aTravR;
        {
            double rest = P.frontLoad() * std::cos(P.rake) - P.unsprungF * GRAV * std::cos(P.rake);
            double s = springForce(F.travel, F.travelV, rest, P.forkK, P.forkK3, P.forkComp, P.forkReb, P.forkSag, P.forkTravel);
            aTravF = (dot(fF, sW) + P.unsprungF * dot(gA, sW) - s) / P.unsprungF;
        }
        {
            double rest = P.rearLoad() - P.unsprungR * GRAV;
            double s = springForce(R.travel, R.travelV, rest, P.shockK, P.shockK3, P.shockComp, P.shockReb, P.shockSag, P.shockTravel);
            // the squat line: the chain's and the caliper's torque push the swingarm down or pull it up
            double drive = engine->wheelTorque / std::max(0.2, R.re), brk = -R.brake / std::max(0.2, R.re);
            double q_ = dot(fR, upR) - P.antiSquat * drive - P.antiLift * brk;
            aTravR = (q_ + P.unsprungR * dot(gA, upR) - s) / P.unsprungR;
        }

        // ---- forces on the whole bike
        v3 force = fF + fR - sW * (P.unsprungF * aTravF) - upR * (P.unsprungR * aTravR);
        v3 moment = cross(F.contact - pos, fF) + cross(R.contact - pos, fR);
        moment -= cross(axF - pos, sW * (P.unsprungF * aTravF)) + cross(axR - pos, upR * (P.unsprungR * aTravR));
        // aligning moments: pneumatic trail, and the camber's twist into the turn
        v3 mzF = F.n * (-F.trailNow * F.fy - P.front.twist * F.load * F.camber);
        v3 mzR = R.n * (-R.trailNow * R.fy - P.rear.twist * R.load * R.camber);
        moment += mzF + mzR;

        // the spinning parts' momentum: front wheel, rear wheel, and the crank turning backwards
        v3 hF = yF * (P.spinF * F.omega), hR = yR * (P.spinR * R.omega), hC = M.y * (-P.crankInertia * engine->sim.omega);
        v3 dHF = yF * (P.spinF * (F.omega - omegaF0) / dt) + cross(omF, hF);
        v3 dHR = yR * (P.spinR * (R.omega - omegaR0) / dt) + cross(omega, hR);
        v3 dHC = M.y * (-P.crankInertia * engine->crankAlpha) + cross(omega, hC);
        moment -= dHF + dHR + dHC;

        // the air
        v3 air = vel;
        double va = norm(air);
        airSpeed = dot(air, M.x);
        if (va > 0.1) {
            double cda = lerpd(P.cdaUp, P.cdaTuck, in.tuck);
            v3 drag = air * (-0.5 * P.airDensity * cda * va);
            double side = std::asin(clampd(dot(air, M.y) / va, -1.0, 1.0));
            v3 lateral = M.y * (-0.5 * P.airDensity * P.cya * va * va * side);
            v3 press = M.z * (-0.5 * P.airDensity * P.claFront * airSpeed * std::fabs(airSpeed));
            v3 cp = pointWorld(M, {P.cgX + 0.06, 0.0, P.cpH}), nose = pointWorld(M, {P.wheelbase - 0.12, 0.0, 0.75});
            force += drag + lateral + press;
            moment += cross(cp - pos, drag + lateral) + cross(nose - pos, press);
            // rotating against the air
            moment -= omega * (0.012 * va) + M.x * (dot(omega, M.x) * 0.10 * va);
        }

        // the rider's body: hips and knees against the tank, feet on the pegs (or the ground)
        moment += heading() * in.bodyRoll;

        // bodywork on the floor, and the barriers
        scrape = 0.0;
        for (const hardPoint &hp : hard) {
            v3 p = pointWorld(M, hp.at);
            if (p.z > pos.z + 0.8) continue;
            int hint = R.hint;
            groundHit g = gm.at(p.x, p.y, hint);
            double pen = g.z - p.z;
            if (pen <= 0.0) continue;
            v3 v = velAt(p);
            double vn = dot(v, g.n);
            double fn = std::max(0.0, hp.k * pen * g.n.z - 0.03 * hp.k * vn);
            v3 vt = v - g.n * vn;
            double vtm = norm(vt);
            v3 f = g.n * fn - vt * (hp.mu * (g.surf == surface::gravel ? 1.5 : 1.0) * fn / std::max(vtm, 0.25));
            force += f;
            moment += cross(p - pos, f);
            if (fn > scrape) { scrape = fn; scrapeAt = p; }
            if (hp.crash) { down = true; impact = std::max(impact, -vn); }
        }
        wallDist = 1e9;
        for (const v3 &d : {v3{P.wheelbase + 0.25, 0.0, 0.5}, v3{-0.2, 0.0, 0.6}, v3{0.8, 0.0, 0.6}}) {
            v3 p = pointWorld(M, d);
            int hint = R.hint;
            groundHit g = gm.at(p.x, p.y, hint);
            wallDist = std::min(wallDist, g.wall);
            if (g.wall >= 0.0) continue;
            v3 v = velAt(p);
            double vn = dot(v, g.wallN);
            double fn = std::max(0.0, -60e3 * g.wall - 2500.0 * vn);
            v3 vt = v - g.wallN * vn;
            v3 f = g.wallN * fn - vt * (0.35 * fn / std::max(norm(vt), 0.5));
            force += f;
            moment += cross(p - pos, f);
            impact = std::max(impact, -vn);
            if (vn < -5.0) down = true;
            hitWall = true;
        }

        // ---- steering: torques about the axis, right-positive (that is, about -sW)
        {
            v3 g0 = pointWorld(M, {P.wheelbase + P.trail, 0.0, 0.0});
            v3 road = cross(F.contact - g0, fF) + mzF - cross(axF - g0, sW * (P.unsprungF * aTravF));
            steerFeel = -dot(road, sW);
            brakeSteer = -dot(cross(F.contact - g0, F.h * F.fx), sW);
            double damp = P.steerDamp + P.steerDampV * std::fabs(airSpeed);
            double t = in.steerTorque - damp * steerV + steerFeel + dot(cross(omF, hF), sW);
            double over = std::fabs(steer) - P.steerStop;
            if (over > 0.0) t -= signd(steer) * (over * 9000.0) + steerV * 60.0;
            // the body's yawing and rolling carries the steering inertia with it
            double aS = t / P.steerInertia;
            steerV += aS * dt;
            steer += steerV * dt;
            moment += sW * (P.steerInertia * aS);  // the rest of the bike takes the remainder
        }

        // ---- move
        force.z -= P.mass * GRAV;
        accelRaw = force * (1.0 / P.mass);
        accel += (accelRaw - accel) * lag(dt, 0.02);
        vel += accelRaw * dt;
        {
            v3 wb = M.inv(omega), tb = M.inv(moment);
            v3 Iw{P.Ixx * wb.x, P.Iyy * wb.y, P.Izz * wb.z};
            v3 t = tb - cross(wb, Iw);
            wb += v3{t.x / P.Ixx, t.y / P.Iyy, t.z / P.Izz} * dt;
            if (down) wb *= 1.0 - 0.6 * dt;  // loose parts and soft bodywork soak some of a tumble up
            omega = M * wb;
        }
        pos += vel * dt;
        q.integrate(omega, dt);
        F.travelV += aTravF * dt;
        F.travel += F.travelV * dt;
        R.travelV += aTravR * dt;
        R.travel += R.travelV * dt;

        tyreHeat(P.front, F, airSpeed, dt);
        tyreHeat(P.rear, R, airSpeed, dt);

        v3 hd = heading();
        double k = lag(dt, 0.06);
        gLong += (dot(accelRaw, hd) / GRAV - gLong) * k;
        gLat += (dot(accelRaw, v3{hd.y, -hd.x, 0.0}) / GRAV - gLat) * k;
    }
    void step(const bikeInputs &in, const groundModel &gm) { step(in, gm, [](powertrain &) {}); }

    bool finite() const { return finite3(pos) && finite3(vel) && finite3(omega) && std::isfinite(steer) && std::isfinite(F.travel) && std::isfinite(R.travel); }

private:
    // spring, trapped air, damper and the stops at both ends of the travel
    static double springForce(double x, double v, double rest, double k, double k3, double comp, double reb, double sag, double travel) {
        double f = rest + k * x + k3 * x * x * x * (x > 0.0 ? 1.0 : 0.0) + (v > 0.0 ? comp : reb) * v;
        double bump = x - (travel - sag) + 0.012, top = -sag + 0.004 - x;
        if (bump > 0.0) f += 2.2e5 * bump + 1500.0 * v;
        if (top > 0.0) f -= 1.6e5 * top - 1200.0 * v;
        return f;
    }

    // the ABS's pressure, the traction, wheelie and engine brake controllers
    void electronicsStep(const bikeInputs &in, double dt) {
        lineF = approach(lineF, in.frontBrake, P.brakeRise * dt);
        lineR = approach(lineR, in.rearBrake, P.brakeRise * dt);
        const double v = std::fabs(speed()), leanAbs = std::fabs(lean());
        absActive = tcActive = wcActive = false;
        loadF += (F.load - loadF) * lag(dt, 0.035);
        loadR += (R.load - loadR) * lag(dt, 0.035);
        driveF += (engine->wheelTorque / std::max(0.2, R.re) - driveF) * lag(dt, 0.045);

        // ABS: holds each wheel near the slip where it brakes best, less of it the further the bike
        // leans (the rest of the tyre is busy cornering). Pressure falls fast and comes back slower
        auto absWheel = [&](wheelState &w, double line, double &let, double target, bool on) {
            if (!on || v < 1.8) { let = approach(let, 1.0, 4.0 * dt); return; }
            double over = -w.kappa - target;                      // + too much braking slip
            double useOver = w.use - 0.95;                        // the same, seen across the whole friction circle
            double err = std::max(over / target, w.kappa < -0.015 ? 1.3 * useOver : -1.0);
            double rate = err > 0.0 ? -clampd(14.0 * err, 0.5, 26.0) : clampd(-7.0 * err, 0.0, 5.0);
            let = clampd(let + rate * dt, 0.04, 1.0);
            if (line > 0.02 && let < 0.97 && w.kappa < -0.02) absActive = true;
        };
        const double cosL = std::cos(leanAbs);
        // the share of a tyre's grip the cornering leaves over, as the ECU reckons it from the lean
        const double spare = std::sqrt(std::max(0.015, 1.0 - sq(std::min(1.0, std::tan(std::min(leanAbs, 1.2)) / 1.30))));
        absWheel(F, lineF, absF, 0.095 * (E.abs >= 2 ? 0.35 + 0.65 * cosL * cosL : 1.0), E.abs >= 1);
        absWheel(R, lineR, absR, 0.085 * (0.4 + 0.6 * cosL), E.abs >= 2);
        // rear lift: with the road ABS the front pressure eases off as the rear goes light, and lets go
        // quickly once it leaves the road
        if (E.abs >= 2 && lineF > 0.05) {
            double light = R.load / P.rearLoad(), nose = cross(omega, rot().x).z;  // pitch rate, nose up +
            double err = R.onGround ? light - 0.09 : -0.25 - (R.axle.z - R.ground.z - rearRest()) / 0.06;
            err += std::min(0.0, nose + 0.12) * 0.9;
            liftF = clampd(liftF + (err > 0.0 ? 5.0 : 16.0) * err * dt, 0.0, 1.0);
            double cut = clampd(liftF + 0.6 * std::min(0.0, err), 0.0, 1.0);
            if (cut < 0.9 && v > 1.0) absActive = true;
            brakeF = lineF * std::min(absF, cut);
        } else {
            liftF = 1.0;
            brakeF = lineF * absF;
        }
        if (E.abs >= 2 && v > 1.8) {  // cornering ABS: no more pressure than the lean leaves grip for
            double upright = 1.0 - smooth01((leanAbs - 6.0 * DEG) / (14.0 * DEG));
            double most = std::max(0.03, 1.20 * propsOf(F.surf).grip * loadF * spare * 0.88 * F.re / P.frontTorque) + 2.0 * upright;
            if (brakeF > most) { brakeF = most; absActive = true; }
        }
        brakeR = lineR * absR;

        // traction control: the rear's slip over what the setting allows at this lean trims the fuel
        double want = 1.0;
        if (E.tc > 0 && v > 2.0) {
            double limit = lerpd(0.150, 0.045, (E.tc - 1) / 7.0) * (0.45 + 0.55 * cosL);
            double err = (R.kappa - limit) / limit;
            double useErr = R.kappa > 0.02 ? (R.use - lerpd(1.10, 0.82, (E.tc - 1) / 7.0)) : -1.0;
            err = std::max(err, 1.6 * useErr);
            // leaned over it looks ahead: no more drive than the cornering leaves grip for
            double can = 1.22 * propsOf(R.surf).grip * std::max(300.0, loadR) * spare * lerpd(1.02, 0.80, (E.tc - 1) / 7.0);
            if (leanAbs > 12.0 * DEG) err = std::max(err, 2.5 * (driveF / can - 1.0));
            tcInt = clampd(tcInt + (err > 0.0 ? 9.0 : 2.2) * err * dt, 0.0, 0.95);
            double cut = clampd(tcInt + 0.5 * std::max(0.0, err), 0.0, 0.97);
            want = std::min(want, 1.0 - cut);
            if (cut > 0.04 && in.throttle > 0.1) tcActive = true;
        } else tcInt = 0.0;
        // wheelie control: holds the nose to the height the setting allows
        if (E.wheelie > 0 && v > 1.0) {
            v3 nf = R.onGround ? R.n : v3{0, 0, 1};
            m3 M = rot();
            double nose = std::asin(clampd(dot(M.x, nf), -1.0, 1.0));  // over the road's own slope
            double rate = dot(cross(omega, M.x), nf);
            double allow = lerpd(9.0, 0.6, (E.wheelie - 1) / 7.0) * DEG * (1.0 - in.turning);
            double light = 1.0 - clampd(F.load / (0.10 * P.frontLoad()), 0.0, 1.0);
            double err = light * ((nose - allow) / (6.0 * DEG) + rate / 0.9);
            if (in.turning > 0.0) err = std::max(err, in.turning * 3.5 * (0.24 - F.load / P.frontLoad()));
            wcInt = clampd(wcInt + (err > 0.0 ? 7.0 : 2.5) * (light > 0.0 ? err : -0.6) * dt, 0.0, 0.95);
            double cut = clampd(wcInt + std::max(0.0, err), 0.0, 1.0);
            if (in.lever < 0.9 && nose < 4.0 * DEG && in.turning < 0.2) { cut = std::min(cut, 0.35); wcInt = std::min(wcInt, 0.3); }  // launching: the clutch hand does it
            want = std::min(want, 1.0 - cut);
            if (cut > 0.04 && in.throttle > 0.1) wcActive = true;
        } else wcInt = 0.0;
        trim = clampd(want, 0.0, 1.0);

        // engine brake control: with the throttle shut and the rear dragging, crack the throttle open
        ebThrottle = 0.0;
        if (E.engineBrake > 0 && in.throttle < 0.02 && v > 8.0 && engine->gear() > 0 && in.lever > 0.9) {
            double limit = lerpd(0.045, 0.015, (E.engineBrake - 1) / 2.0);
            ebThrottle = clampd((-R.kappa - limit) * 2.5, 0.0, 0.10);
        }
    }
};

}  // namespace moto
