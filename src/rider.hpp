// the rider: turns the player's wishes (lean this much, this much throttle) into what a body on a bike
// can do, push on the bars, squeeze, slip the clutch, hang off, put a foot down.
//
// Steering. A motorcycle is steered by its lean, and leaned by steering the wrong way first. The rider
// here is the optimal-control rider of the motorcycle dynamics literature (Sharp, "Motorcycle steering
// control by road preview", 2007): for each speed a linear model of this very bike (its masses,
// tyres, gyroscopes, trail) is put through a linear-quadratic regulator, which says how much torque a
// practised rider would put into the bars for a given error in lean, roll rate, yaw rate, steer angle
// and tyre force. Ask for a right turn and it pushes the right bar: the wheel flicks left, the bike
// falls right, and the bars come round into the turn. Nobody wrote that sequence down; it is what
// the regulator finds.
//
// Below about 5 m/s no steering torque can hold a bike up, so the hips, and then a foot on the ground,
// take over (bikeInputs::bodyRoll): that is the one helping hand in the simulation.
//
// Hands and feet. The clutch hand slips the clutch to hold the revs while the bike pulls away, and
// pulls it before the engine would stall; the automatic mode also changes gear with the quickshifter.
#pragma once
#include "bike.hpp"
#include "lqr.hpp"

namespace moto {

enum class gearMode { automatic, quickshift, manual };  // all by itself / you shift, the clutch hand helps / all yours
enum class steerMode { lean, torque };                  // ask for a lean / push the bars yourself

// what the player asks for
struct playerInput {
    double steer = 0.0;                                      // -1 left .. 1 right
    double throttle = 0.0, frontBrake = 0.0, rearBrake = 0.0;  // 0..1
    double clutch = 0.0;                                     // the lever: 0 out, 1 pulled
    bool starter = false;
};

struct rider {
    gearMode gears = gearMode::quickshift;
    steerMode steering = steerMode::lean;
    bool gripSense = true;          // asks for no more lean than the tyres have left

    double askLean = 0.0;           // rad: a lean asked for directly (src/autopilot.hpp), when
    bool useAskLean = false;        // ... this is set; the player's keys otherwise

    double leanRef = 0.0, leanRefV = 0.0;   // rad, right-positive: where the rider is taking the bike
    double leanWant = 0.0, integral = 0.0;
    double torque = 0.0;                    // N m on the bars now
    double lever = 1.0;                     // clutch engagement
    double tuck = 0.0, hang = 0.0, footDown = 1.0;
    double frontFeel = 1.0;                 // 0..1: how much the front tyre has been there lately
    double curvature = 0.0;                 // 1/m asked for at low speed
    int pendingShift = 0;                   // a gear waiting for the clutch
    bool pendingNeutral = false;
    double shiftClock = 0.0, brakeHold = 0.0;
    double sinceShift = 1.0;                // s, for the rider's foot
    int lastShiftDir = 0;

    static constexpr int N = 9;
    static constexpr double V0 = 3.0, DV = 3.0;
    static constexpr int SPEEDS = 32;       // 3 .. 96 m/s
    static constexpr int LEANS = 7;
    static constexpr double LEAN[LEANS] = {0.0, 15.0, 28.0, 38.0, 45.0, 50.0, 54.0};  // deg
    std::array<std::array<matrix<1, N>, LEANS>, SPEEDS> gain;

    explicit rider(const bikeParams &P) { design(P); }

    // the normalised slip a tyre needs for a side force of `ratio` times its load, and the slope of
    // its curve there (both from src/tyre.hpp's curve)
    static double slipFor(const tyreParams &T, double ratio, double mu) {
        return T.shape * std::tan(std::asin(clampd(ratio / mu, 0.0, 0.985)) / T.shape);
    }
    static double slopeAt(const tyreParams &T, double s) {
        return std::cos(T.shape * std::atan(s / T.shape)) / (1.0 + sq(s / T.shape));
    }

    // the bike's sideways motion about a steady corner at speed v and lean phi, linearised.
    // States: 0 sideways speed of the ground under the CG, 1 yaw rate, 2 lean, 3 roll rate, 4 steer,
    // 5 steer rate, 6 front and 7 rear side force, 8 the lean error's integral; all right-positive,
    // as deviations from the corner
    static void linearModel(const bikeParams &P, double v, double phi, matrix<N, N> &A, matrix<N, 1> &B) {
        A = {};
        B = {};
        const double af = P.wheelbase - P.cgX, b = P.cgX, h = P.cgH, m = P.mass, mu = 1.32;
        const double Nf = P.frontLoad(), Nr = P.rearLoad(), ce = std::cos(P.rake), se = std::sin(P.rake);
        const double c = std::cos(phi), s = std::sin(phi);
        const double Hf = P.spinF * v / P.front.radius;
        const double H = Hf + P.spinR * v / P.rear.radius - P.crankInertia * std::min(900.0, 250.0 + 14.0 * v);
        const double tm = P.trail * ce;
        const double sf = slipFor(P.front, s / c, mu), sr = slipFor(P.rear, s / c, mu);
        const double gf = std::max(0.08, slopeAt(P.front, sf)), gr = std::max(0.08, slopeAt(P.rear, sr));
        // roll about the CG: load and side force both act at the ground, h along the leaned bike away
        const double Ix = P.Ixx + 0.5 * m * sq(h * s), Iz = P.Izz * c * c + P.Iyy * s * s;
        A(3, 2) = m * GRAV * h / c / Ix;
        A(3, 6) = A(3, 7) = -h * c / Ix;
        A(3, 1) = -H * c / Ix;
        A(3, 5) = -Hf * ce / Ix;
        for (int k = 0; k < N; k++) A(0, k) = -h * c * A(3, k);
        A(0, 6) += 1.0 / m;
        A(0, 7) += 1.0 / m;
        A(0, 1) -= v;
        A(1, 6) = af / Iz;
        A(1, 7) = -b / Iz;
        A(1, 3) = H * c / Iz;
        A(2, 3) = 1.0;
        A(4, 5) = 1.0;
        // steering: the road's push square to the wheel, at the trail
        const double I = P.steerInertia, tp = P.front.trail * std::max(0.0, 1.0 - sf / peakSlip(P.front));
        A(5, 5) = -(P.steerDamp + P.steerDampV * v) / I;
        A(5, 6) = -(tm + tp) * c / I;
        A(5, 3) = Hf * ce / I;
        A(5, 1) = -Hf * se * c / I;
        A(5, 2) = Nf * tm / c / I;
        A(5, 4) = Nf * tm * se / c / I;
        B(5, 0) = 1.0 / I;
        // tyres, building up over their relaxation length
        const double kf = v / P.front.relaxLat, kr = v / P.rear.relaxLat;
        const double Cf = gf * P.front.kAlpha * Nf, Cr = gr * P.rear.kAlpha * Nr;
        A(6, 6) = -kf;
        A(6, 4) = kf * (Cf * ce / c + gf * P.front.kGamma * Nf * se);
        A(6, 0) = -kf * Cf / v;
        A(6, 1) = -kf * Cf * af / v;
        A(6, 2) = kf * gf * P.front.kGamma * Nf;
        A(7, 7) = -kr;
        A(7, 0) = -kr * Cr / v;
        A(7, 1) = kr * Cr * b / v;
        A(7, 2) = kr * gr * P.rear.kGamma * Nr;
        A(8, 2) = 1.0;
    }

    void design(const bikeParams &P) {
        const double dt = 0.002;
        for (int i = 0; i < SPEEDS; i++)
            for (int j = 0; j < LEANS; j++) {
                double v = V0 + DV * i;
                matrix<N, N> A, Q;
                matrix<N, 1> B;
                linearModel(P, v, LEAN[j] * DEG, A, B);
                // discretise: e^(A dt) by its series
                matrix<N, N> Ad = matrix<N, N>::eye(), term = matrix<N, N>::eye(), S = matrix<N, N>::eye() * dt;
                for (int k = 1; k < 14; k++) {
                    term = (term * A) * (dt / k);
                    Ad = Ad + term;
                    S = S + term * (dt / (k + 1));
                }
                matrix<N, 1> Bd = S * B;
                Q(2, 2) = 1.0 / sq(1.6 * DEG);
                Q(3, 3) = 1.0 / sq(28.0 * DEG);
                Q(8, 8) = 1.0 / sq(1.4 * DEG);
                Q(1, 1) = 1.0 / sq(60.0 * DEG);
                Q(5, 5) = 1.0 / sq(90.0 * DEG);
                for (double &x : Q.a) x *= dt;
                double R = dt / sq(13.0 + 0.16 * v);
                gain[i][j] = dlqr<N>(Ad, Bd, Q, R);
            }
    }

    void reset(const bike &b) {
        leanRef = leanRefV = leanWant = integral = torque = hang = curvature = 0.0;
        lever = b.engine->gear() > 0 && b.speed() > 5.0 ? 1.0 : 0.0;
        if (b.engine->gear() == 0) lever = 1.0;
        tuck = 0.0;
        footDown = b.speed() < 1.0 ? 1.0 : 0.0;
        pendingShift = 0;
        pendingNeutral = false;
        sinceShift = 1.0;
        spirit = b.speed() > 15.0 ? 0.8 : 0.0;
        slipping = b.speed() < 5.0;
        useAskLean = false;
    }

    void askShift(int dir) { pendingShift = dir; shiftClock = 0.0; }
    void askNeutral() { pendingNeutral = true; shiftClock = 0.0; }

    // the balance angle: how far the CG is to the right of the line between the two contact patches, as
    // an angle. It counts the tyres' width and the rider hanging off, so tan of it is the cornering g
    static double balance(const bike &b) {
        if (!b.R.onGround && !b.F.onGround) return b.lean();
        v3 hd = b.heading(), right{hd.y, -hd.x, 0.0};
        v3 base;
        if (b.R.onGround && b.F.onGround) {
            v3 d = b.F.contact - b.R.contact;
            double L = std::max(0.3, dot(d, hd));
            base = b.R.contact + d * clampd(dot(b.pos - b.R.contact, hd) / L, 0.0, 1.0);
        } else base = b.R.onGround ? b.R.contact : b.F.contact;
        v3 r = b.pos - base;
        return std::atan2(dot(r, right), std::max(0.15, r.z));
    }

    bikeInputs step(bike &b, const playerInput &p, double dt) {
        bikeInputs out;
        const bikeParams &P = b.P;
        const double v = b.speed(), vAbs = std::fabs(v);
        steerBars(b, p, out, v, dt);
        levers(b, p, out, v, dt);

        // the body: hung off to the inside, tucked in on the straights, sitting up and back on the brakes
        double hangWant = clampd(leanRef / (42.0 * DEG), -1.0, 1.0) * smooth01((vAbs - 6.0) / 10.0);
        hang += clampd(hangWant - hang, -2.6 * dt, 2.6 * dt);
        double tuckWant = smooth01((vAbs - 22.0) / 25.0) * smooth01((p.throttle - 0.35) / 0.4) * (1.0 - 0.7 * std::fabs(hang));
        if (p.frontBrake > 0.1 || p.rearBrake > 0.3) tuckWant = 0.0;
        tuck += clampd(tuckWant - tuck, -3.5 * dt, 1.6 * dt);
        double back = 0.030 * clampd(b.lineF * 1.5, 0.0, 1.0) * smooth01(vAbs / 8.0);
        double fwd = 0.030 * clampd(b.gLong, 0.0, 1.0);
        out.bodyShift = {fwd - back, -P.hangOff * hang, -0.022 * tuck - 0.015 * std::fabs(hang)};
        out.tuck = tuck;
        out.turning = smooth01((std::max(std::fabs(leanWant), std::fabs(b.lean())) - 2.0 * DEG) / (9.0 * DEG));
        turningNow = out.turning;
        footDown += clampd((vAbs < 1.1 && !b.down ? 1.0 : 0.0) - footDown, -5.0 * dt, 4.0 * dt);
        return out;
    }

private:
    void steerBars(bike &b, const playerInput &p, bikeInputs &out, double v, double dt) {
        const bikeParams &P = b.P;
        const double vs = std::max(0.5, v);
        // how much lean the tyres (and the pegs) allow now
        double mu = 0.5 * (b.F.mu + b.R.mu);
        if (!b.F.onGround) mu = b.R.onGround ? b.R.mu : 1.0;
        double latMax = std::tan(P.maxLean);
        // nobody hangs a superbike at 45 degrees round a hairpin at 25 km/h
        latMax = std::min(latMax, std::tan(lerpd(12.0, 55.0, smooth01((v - 2.5) / 10.0)) * DEG));
        if (gripSense) {
            double ax = std::fabs(b.gLong) / std::max(0.2, mu * 0.97);
            latMax = std::min(latMax, 0.88 * mu * std::sqrt(std::max(0.05, 1.0 - sq(std::min(ax, 0.97)))));
        }
        const double kLock = std::tan(22.0 * DEG) / P.wheelbase;   // the tightest the bars turn it
        if (gripSense && b.gLong < -0.05) {   // braking toward a standstill: be upright by the time it gets there
            double soon = std::max(0.8, v + b.gLong * GRAV * 0.60);
            latMax = std::min(latMax, std::max(0.03, 1.15 * soon * soon * kLock / GRAV));
        }
        double kMax = std::min(kLock, GRAV * latMax / (vs * vs));
        double kRate = v < 6.0 ? 1.6 * kMax * dt : 40.0 * kMax * dt;   // bars at walking pace are turned, not flicked
        curvature = clampd(approach(curvature, p.steer * kMax, kRate), -kMax, kMax);
        if (useAskLean && v > 3.0) curvature = clampd(GRAV * std::tan(askLean) / (vs * vs), -kMax, kMax);
        leanWant = std::atan(vs * vs * curvature / GRAV);
        frontFeel += ((b.F.load > 0.08 * P.frontLoad() ? 1.0 : 0.0) - frontFeel) * lag(dt, b.F.onGround ? 0.10 : 0.16);
        if (gripSense && v > 3.0) leanWant *= lerpd(0.25, 1.0, smooth01(frontFeel * 1.4));   // no front, no new lean

        // the rider takes the bike there at a rate an arm can manage against the wheels' gyroscopes
        double rate = lerpd(78.0, 34.0, clampd((v - 22.0) / 58.0, 0.0, 1.0)) * DEG;
        // ... and eases the last of it in as the tyres near their limit
        const double w = std::fabs(leanWant) > std::fabs(leanRef) ? lerpd(4.6, 2.9, smooth01(std::fabs(leanRef) / (45.0 * DEG))) : 4.6;
        double a = w * w * (leanWant - leanRef) - 2.0 * w * leanRefV;
        const double aMax = lerpd(5.2, 2.4, clampd((v - 25.0) / 50.0, 0.0, 1.0));
        a = clampd(a, -aMax, aMax);
        leanRefV = clampd(leanRefV + a * dt, -rate, rate);
        const double phi = balance(b), rollV = b.leanRate();
        // ... and no faster than it follows: against the gyroscopes at 250 km/h it takes its time
        double ahead = (leanRef - phi) * signd(leanRefV);
        leanRef += leanRefV * dt * (1.0 - smooth01((ahead - 3.0 * DEG) / (3.5 * DEG)));

        const double low = 1.0 - smooth01((v - 3.0) / 2.5);        // walking pace
        const bool front = b.F.onGround && b.F.load > 60.0;

        double tq = 0.0;
        // bar torque: the player's own hands. A push on the right bar (steer > 0) turns the wheel left and
        // the bike falls right for as long as it lasts; the arms then hold the lean it got to
        const bool hands = steering == steerMode::torque && v > 5.5 && !useAskLean;
        double push = 0.0;
        if (hands) {
            const double most = std::atan(latMax);
            if (std::fabs(p.steer) > 0.03) { leanRef = clampd(phi, -most, most); integral = 0.0; }
            else if (std::fabs(leanRef) < 2.0 * DEG) leanRef = 0.0;
            leanRefV = 0.0;
            if (std::fabs(phi) < most || p.steer * phi < 0.0) push = -p.steer * lerpd(34.0, 80.0, clampd((v - 8.0) / 60.0, 0.0, 1.0));
        }
        {
            // the regulator, interpolated between the nearest speeds and leans it was designed for
            double fi = clampd((v - V0) / DV, 0.0, SPEEDS - 1.001), leanAbs = std::fabs(phi) / DEG;
            int i = static_cast<int>(fi), j = 0;
            while (j < LEANS - 2 && leanAbs > LEAN[j + 1]) j++;
            double t = fi - i, u = clampd((leanAbs - LEAN[j]) / (LEAN[j + 1] - LEAN[j]), 0.0, 1.0);
            v3 hd = b.heading(), right{hd.y, -hd.x, 0.0};
            v3 ground = b.pos;
            ground.z = b.R.contact.z;
            double vy = dot(b.vel + cross(b.omega, ground - b.pos), right);
            auto lateral = [&](const wheelState &s) { return dot(s.h * s.fx + s.l * s.fy + s.n * s.load, right); };
            double x[N] = {vy, -b.omega.z, phi, rollV, b.steer, b.steerV, lateral(b.F), lateral(b.R), 0.0};
            // the steady corner at the lean the rider is taking it to
            double sg = signd(leanRef), tanR = std::tan(std::fabs(leanRef)), yawR = GRAV * tanR / vs;
            auto slipAngle = [&](const tyreParams &T, double m) {
                return (slipFor(T, tanR, m) * m - T.kGamma * std::fabs(leanRef)) / T.kAlpha;
            };
            double aF = slipAngle(P.front, std::max(0.4, b.F.onGround ? b.F.mu : 1.3)), aR = slipAngle(P.rear, std::max(0.4, b.R.onGround ? b.R.mu : 1.3));
            double vyR = P.cgX * yawR - vs * aR;
            double stR = (aF + (vyR + (P.wheelbase - P.cgX) * yawR) / vs) * std::cos(leanRef) / std::cos(P.rake);
            double ref[N] = {sg * vyR, sg * yawR, leanRef, leanRefV, sg * stR, 0.0, sg * P.frontLoad() * tanR, sg * P.rearLoad() * tanR, 0.0};
            double loadF = clampd(b.F.load / P.frontLoad(), 0.0, 2.0);
            // (the slow part of the correction settles only once the bike has)
            double calm = 1.0 - smooth01(std::fabs(leanRefV) / (14.0 * DEG));
            integral = clampd(integral + (phi - leanRef) * calm * dt, -0.10, 0.10);
            if (calm < 1.0) integral *= 1.0 - 1.5 * (1.0 - calm) * dt;
            if (!front || low > 0.0) integral *= 1.0 - std::min(1.0, 4.0 * dt);
            x[8] = integral;
            // an arm pushes only so hard on a bike that is behind where it should be, but its grip
            // stays stiff and damped however hard it pushes: the steering's own terms are never cut
            x[2] = ref[2] + clampd(x[2] - ref[2], -6.0 * DEG, 6.0 * DEG);
            x[3] = ref[3] + clampd(x[3] - ref[3], -50.0 * DEG, 50.0 * DEG);
            double grip = 0.0;
            for (int c = 0; c < N; c++) {
                double k = lerpd(lerpd(gain[i][j](0, c), gain[i + 1][j](0, c), t), lerpd(gain[i][j + 1](0, c), gain[i + 1][j + 1](0, c), t), u);
                (c == 4 || c == 5 ? grip : tq) -= k * (x[c] - ref[c]);
            }
            // steering further into a front tyre that is past its best only folds it under
            if (tq * signd(phi) > 0.0 && std::fabs(phi) > 8.0 * DEG) tq *= 1.0 - smooth01((b.F.use - 0.80) / 0.55);
            tq = clampd(tq, -110.0, 110.0) + clampd(grip, -160.0, 160.0);
            tq -= clampd(0.9 * b.brakeSteer, -70.0, 70.0);      // braced against the bars on the brakes
            tq += push;
            if (!front) tq = -9.0 * b.steerV - 60.0 * b.steer;     // nothing to push against: hold the bars straight
            else tq *= lerpd(0.45, 1.0, clampd(loadF, 0.0, 1.0));
        }
        // walking pace: point the bars where you want to go
        // plus a steer into the fall, the way every cyclist learns
        double save = (2.2 * (phi - leanRef) + 0.7 * (rollV - leanRefV)) * GRAV / (vs * vs + 5.0);
        double steerWant = std::atan(clampd(curvature + save, -kLock, kLock) * P.wheelbase) * std::cos(phi) / std::cos(P.rake);
        double direct = clampd(110.0 * (steerWant - b.steer) - 14.0 * b.steerV, -90.0, 90.0);
        torque = lerpd(tq, direct, low);
        if (b.down) torque = -6.0 * b.steerV;
        out.steerTorque = torque;

        // the body: hips and knees all the time, a little; a foot on the ground at a standstill
        double err = leanRef - phi, errV = leanRefV - rollV;
        double It = P.Ixx + P.mass * sq(P.cgH);
        double hold = It * (30.0 * err + 9.0 * errV);
        double limit = lerpd(45.0, 700.0, low);
        if (v < 1.6) limit = lerpd(2200.0, 700.0, smooth01((std::fabs(v) - 0.8) / 0.8));
        if (!front && b.R.onGround) limit = std::max(limit, 110.0);   // a wheelie is balanced with the hips
        if (low > 0.0) hold -= (P.mass * GRAV * P.cgH * std::sin(phi) - P.mass * P.cgH * v * -b.omega.z) * low;
        if (b.down || std::fabs(phi) > 62.0 * DEG) limit = 0.0;
        out.bodyRoll = clampd(hold, -limit, limit);
    }

    void levers(bike &b, const playerInput &p, bikeInputs &out, double v, double dt) {
        powertrain &e = *b.engine;
        drivetrain &d = e.sim.drive;
        const double vAbs = std::fabs(v), rpm = e.rpm();
        out.throttle = p.throttle;
        out.frontBrake = p.frontBrake;
        out.rearBrake = p.rearBrake;
        // stopped with nothing held: a foot on the rear brake so it does not roll away
        bool idle = p.throttle < 0.02 && vAbs < 0.7 && !b.down;
        brakeHold = approach(brakeHold, idle ? 0.35 : 0.0, 4.0 * dt);
        out.rearBrake = std::max(out.rearBrake, brakeHold);
        e.sim.starter = p.starter && !b.down;
        if (b.down && std::fabs(b.lean()) > 65.0 * DEG) e.sim.ignition = false;  // the tip-over sensor

        const double wheelRpm = e.rpmIn(e.gear(), b.R.omega);
        const bool hand = gears != gearMode::manual;
        sinceShift += dt;

        // automatic: changes up before the limiter, or early when ridden gently, and down on the brakes
        if (gears == gearMode::automatic && e.running() && !b.down) autoShift(b, p, v, rpm);

        // a gear the player asked for
        if (pendingNeutral) {
            e.neutral();
            pendingNeutral = false;
        }
        if (pendingShift != 0) {
            shiftClock += dt;
            bool needsClutch = (e.gear() == 0 || vAbs < 1.0) && lever > 0.28 && hand;
            if (!needsClutch && !e.shifting()) {
                int g = e.gear();
                // from neutral the box's 1st is down and 2nd is up; the first click here is always 1st
                // unless it is rolling
                if (g == 0) {
                    d.bikeShift(vAbs < 1.0 ? -1 : 0, e.sim.time, vAbs >= 1.0);
                } else e.shift(pendingShift);
                if (e.gear() != g || e.shifting()) {
                    lastShiftDir = pendingShift;
                    sinceShift = 0.0;
                }
                pendingShift = 0;
            } else if (shiftClock > 0.6) pendingShift = 0;
        }

        if (!hand) {
            lever = 1.0 - p.clutch;
            out.lever = lever;
            return;
        }
        // the clutch hand
        double want = 1.0;
        const int g = e.gear();
        bool waiting = pendingShift != 0 && (g == 0 || vAbs < 1.0);
        double rate = 9.0;
        if (waiting || (!e.running() && g != 0)) want = 0.0;
        else if (g == 0) want = 1.0;
        else if (wheelRpm > 2600.0 || (wheelRpm > 1750.0 && rpm < wheelRpm + 250.0)) {
            want = 1.0;
            rate = rpm > wheelRpm + 600.0 ? 5.0 : 9.0;
            if (slipping && rpm > wheelRpm + 250.0 && p.throttle > 0.3) want = std::max(slipTarget(b, p, rpm), lever);
            else slipping = false;
        } else if (p.throttle < 0.02) {
            want = wheelRpm > 1650.0 && lever > 0.5 ? 1.0 : 0.0;
            slipping = want < 1.0;
        } else {
            // pulling away: slip it so the engine carries its torque at the revs the throttle asks for
            slipping = true;
            want = slipTarget(b, p, rpm);
            rate = want > lever ? 3.5 : 8.0;
        }
        if (slipping && g > 0) {
            // ... and the throttle hand keeps the revs from running away while the clutch slips
            double hold = std::max(launchRpm(p.throttle), wheelRpm) + 250.0;
            out.throttle = std::min(p.throttle, clampd(1.0 - (rpm - hold) / 900.0, 0.0, 1.0));
        }
        want = std::min(want, 1.0 - p.clutch);
        if (p.clutch > 0.0) rate = 12.0;
        lever = approach(lever, want, rate * dt);
        out.lever = lever;
    }
    bool slipping = true;
    double turningNow = 0.0;

    static double launchRpm(double throttle) { return lerpd(1900.0, 8600.0, std::pow(clampd(throttle, 0.0, 1.0), 1.4)); }

    // clutch engagement that lets the engine hold its launch revs
    double slipTarget(const bike &b, const playerInput &p, double rpm) const {
        const powertrain &e = *b.engine;
        double hold = launchRpm(p.throttle);
        double tq = std::max(8.0, e.sim.firingTorque) * b.trim;
        double want = tq / e.sim.drive.P.clutchCapacity + (rpm - hold) / 5200.0;
        if (rpm < 1500.0) want = std::min(want, (rpm - 1150.0) / 4000.0);
        // no more than lifts the front: the push that just balances the bike on its rear wheel, eased
        // off as the nose comes up
        if (b.E.wheelie > 0 && e.totalRatio() > 0.0) {
            double balanceF = b.P.mass * GRAV * b.P.cgX / b.P.cgH;
            double cap = balanceF * b.R.re / (e.totalRatio() * e.sim.drive.P.efficiency) / e.sim.drive.P.clutchCapacity;
            double nose = b.pitch() - std::asin(clampd(b.R.n.x * -b.heading().x - b.R.n.y * b.heading().y, -1.0, 1.0));
            double rate = cross(b.omega, b.rot().x).z;
            // ... with something left on the front when the bars are to do anything
            cap *= 1.0 - 0.24 * turningNow - 0.5 * turningNow * clampd(1.0 - b.F.load / (0.15 * b.P.frontLoad()), 0.0, 1.0);
            want = std::min(want, cap * clampd(1.06 - 3.5 * std::max(0.0, nose - 1.5 * DEG) - 0.45 * std::max(0.0, rate), 0.0, 1.1));
        }
        if (b.E.tc > 0 && b.R.kappa > 0.0) want *= clampd(1.0 - 2.5 * (b.R.use - 0.75), 0.15, 1.0);   // and feels for wheelspin
        return clampd(want, 0.0, 1.0);
    }

    double lastAuto = -10.0, spirit = 0.0;
    void autoShift(bike &b, const playerInput &p, double v, double rpm) {
        powertrain &e = *b.engine;
        const double now = b.time;
        double push = std::max(p.throttle, std::max(b.lineF, b.lineR)) * smooth01((v - 4.0) / 10.0);
        spirit += (push - spirit) * (push > spirit ? BIKE_DT / 0.8 : BIKE_DT / 7.0);
        const int g = e.gear(), top = e.sim.drive.P.gears;
        if (now < lastAuto) lastAuto = -10.0;
        if (pendingShift != 0 || e.shifting() || now - lastAuto < 0.22) return;
        auto go = [&](int dir) { askShift(dir); lastAuto = now; };
        if (g == 0) { if (p.throttle > 0.02 && v < 1.0) go(1); return; }
        if (v < 1.2) { if (g > 1 && now - lastAuto > 0.35) go(-1); return; }
        if (lever < 0.95) return;
        // how hard the bike is being ridden, over the last few seconds: it decides how high the gears are held
        const double lim = e.limiter(), thr = p.throttle, braking = std::max(b.lineF, 0.7 * b.lineR);
        const double wheel = e.rpmIn(g, b.R.omega), lower = g > 1 ? e.rpmIn(g - 1, b.R.omega) : 1e9;
        double up = lerpd(5200.0, lim - 350.0, smooth01(std::max(1.1 * thr, 0.95 * spirit)));
        double downAt = lerpd(3600.0, 8300.0, smooth01(std::max({thr, spirit, 2.4 * braking})));
        if (rpm > up && wheel > 0.9 * up && g < top && thr > 0.01 && now - lastAuto > 0.45) go(1);
        else if (g > 1 && wheel < downAt && lower < (braking > 0.05 ? 12600.0 : std::min(12200.0, up - 700.0)) && b.R.onGround) go(-1);
    }
};

}  // namespace moto
