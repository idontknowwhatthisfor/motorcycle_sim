// headless checks of the physics (./motorcycle_sim --test all): the bike against published figures of
// the Panigale V4, and against what any motorcycle must do. Each prints what it measured, the range it
// should be in, and ok or OFF; the exit code is 1 if anything is off.
//
// Where the figures come from:
//   MOTORRAD    its 2018 comparison test of the Panigale V4 S (measured: 0-100 3.4 s, 0-140 4.9 s,
//               0-200 7.1 s; 201 kg, 53.5 % on the front without a rider)
//   Ducati      299 km/h, 1469 mm, 24.5 deg, 100 mm
//   RideApart   a Panigale V4 R's quarter mile, 10.05 s
// Ranges without a source named are what the physics or the class allows, not a measurement: no
// instrumented braking distance for the V4 S was found.
#pragma once
#include "session.hpp"
#include <random>

namespace moto {

struct testBench {
    std::string root;
    bool tuned = false;
    int bad = 0, count = 0;
    flatGround flat;
    bike b;
    std::unique_ptr<rider> r;

    testBench(const std::string &engineRoot, bool t) : root(engineRoot), tuned(t) {
        b.engine = std::make_unique<powertrain>(root, t);
        r = std::make_unique<rider>(b.P);
    }
    void head(const char *s) { std::printf("\n%s\n", s); }
    void check(const char *what, double v, double lo, double hi, const char *unit, const char *ref = "") {
        bool ok = v >= lo && v <= hi;
        count++;
        bad += !ok;
        std::printf("  %-52s %9.2f %-6s %s  [%g .. %g] %s\n", what, v, unit, ok ? "ok " : "OFF", lo, hi, ref);
    }
    int gearFor(double v) const { for (int g = 1; g <= 6; g++) if (b.engine->rpmIn(g, v / 0.325) < 9500) return g; return 6; }
    void set(const groundModel &g, double v, int gear, gearMode m = gearMode::quickshift) {
        b.E = electronics{};
        b.place(g, 0, 0, 0, v, true, gear);
        b.F.temp = b.R.temp = 78.0;
        r->reset(b);
        r->gears = m;
        r->lever = v > 3.0 ? 1.0 : 0.0;
    }
    void go(const playerInput &p, const groundModel &g) { b.step(r->step(b, p, BIKE_DT), g); }

    // ---------------------------------------------------------------------------------------------
    void rest() {
        head("standing still, engine idling, a foot down");
        set(flat, 0, 0);
        playerInput p;
        double rpm = 0, most = 0;
        for (int k = 0; k < 8000; k++) { go(p, flat); if (k > 4000) rpm += b.engine->rpm() / 4000; most = std::max(most, std::fabs(b.lean())); }
        check("weight on the front", 100 * b.F.load / (b.F.load + b.R.load), 46, 53, "%", "(MOTORRAD 53.5 without a rider)");
        check("weight", (b.F.load + b.R.load) / GRAV, 270, 286, "kg", "(198 wet + 80 rider)");
        check("idle", rpm, 1100, 1450, "rpm");
        check("lean", most / DEG, 0, 1.5, "deg");
        check("it stays where it is", std::hypot(b.pos.x - b.P.cgX, b.pos.y), 0, 0.05, "m");
    }
    void launch() {
        head("full throttle from a standstill, electronics on");
        set(flat, 0, 1, gearMode::automatic);
        playerInput p;
        double t0 = 0.3, t100 = -1, t140 = -1, t200 = -1, tq = -1, vq = 0, nose = 0, x0 = b.pos.x;
        for (int k = 0; k < 2000 * 45; k++) {
            double t = k * BIKE_DT - t0, v = b.speed();
            p.throttle = t > 0 ? 1 : 0;
            go(p, flat);
            nose = std::max(nose, b.pitch());
            if (t100 < 0 && v > 100 / 3.6) t100 = t;
            if (t140 < 0 && v > 140 / 3.6) t140 = t;
            if (t200 < 0 && v > 200 / 3.6) t200 = t;
            if (tq < 0 && b.pos.x - x0 > 402.3) { tq = t; vq = v * 3.6; }
        }
        check("0-100 km/h", t100, 3.0, 3.7, "s", "(MOTORRAD 3.4)");
        check("0-140 km/h", t140, 4.4, 5.3, "s", "(MOTORRAD 4.9)");
        check("0-200 km/h", t200, 6.5, 7.6, "s", "(MOTORRAD 7.1)");
        check("quarter mile", tq, 9.7, 10.6, "s", "(a V4 R: 10.05, RideApart)");
        check("  crossing it at", vq, 225, 260, "km/h");
        check("top speed", b.speed() * 3.6, 283, 312, "km/h", "(Ducati 299)");
        check("wheelie control holds the nose under", nose / DEG, 1, 14, "deg");
    }
    void wheelie() {
        head("full throttle in 1st at 40 km/h with everything off");
        set(flat, 40 / 3.6, 1);
        b.E.tc = b.E.wheelie = 0;
        playerInput p;
        double nose = 0;
        for (int k = 0; k < 2000 * 4; k++) { p.throttle = 1; go(p, flat); nose = std::max(nose, b.pitch()); if (b.down) break; }
        check("it goes up past the balance point", nose / DEG, 40, 180, "deg");
    }
    void braking() {
        head("full front brake, upright");
        for (auto [v0, lo, hi, ref] : {std::tuple<double, double, double, const char *>{100, 33, 43, "(1.17 g, the stoppie limit: 33)"}, {200, 125, 150, ""}}) {
            set(flat, v0 / 3.6, gearFor(v0 / 3.6), gearMode::automatic);
            playerInput p;
            for (int k = 0; k < 1000; k++) go(p, flat);          // settle
            double scale = sq(v0 / 3.6 / b.speed()), x0 = b.pos.x, lift = 0;   // to the speed asked for
            for (int k = 0; k < 2000 * 12 && b.speed() > 0.3 && !b.down; k++) { p.frontBrake = 1; p.rearBrake = 0.3; go(p, flat); lift = std::max(lift, b.R.axle.z - b.rearRest()); }
            char n[64];
            std::snprintf(n, sizeof n, "%.0f-0 km/h, road ABS", v0);
            check(n, b.down ? 1e3 : (b.pos.x - x0) * scale, lo, hi, "m", ref);
            check("  the rear wheel leaves the road by", lift, 0, 0.12, "m");
        }
        set(flat, 120 / 3.6, 3);
        b.E.abs = 0;
        playerInput p;
        double nose = 0;
        for (int k = 0; k < 2000 * 3 && !b.down; k++) { p.frontBrake = 1; go(p, flat); nose = std::min(nose, b.pitch()); }
        check("with the ABS off a fistful throws it over the front", -nose / DEG, 45, 180, "deg");
    }
    void cornering() {
        head("leaning: hold a lean, then throw it to the other side");
        for (double v : {20.0, 40.0, 70.0}) {
            set(flat, v, gearFor(v));
            playerInput p;
            double ei = 0.1, first = 0, latWant = 0, lat = 0, wob = 0;
            int n = 0;
            bool fell = false;
            for (int k = 0; k < 2000 * 9; k++) {
                double t = k * BIKE_DT, e = v - b.speed();
                ei = clampd(ei + e * BIKE_DT * 0.3, 0, 1);
                p.throttle = clampd(0.2 * e + ei, 0, 1);
                p.steer = t < 0.5 ? 0 : t < 4.5 ? 0.6 : -0.6;
                go(p, flat);
                if (t > 0.5 && t < 0.9) first = std::min(first, b.steer);     // + is to the right
                if (t > 3.5 && t < 4.5) {
                    // a point mass corners at g tan(lean); the wheels' gyroscopes (less the crank's) lean against it
                    double H = b.P.spinF * b.F.omega + b.P.spinR * b.R.omega - b.P.crankInertia * b.engine->sim.omega;
                    latWant += GRAV * std::tan(rider::balance(b)) + b.omega.z * H / (b.P.mass * b.P.cgH); lat += -b.omega.z * b.speed(); wob += sq(b.leanRate()); n++; }
                if (b.down) { fell = true; break; }
            }
            std::printf("  at %.0f km/h\n", v * 3.6);
            check("  countersteer first (bars to the left)", -first / DEG, 0.05, 8, "deg");
            check("  cornering against g tan(lean) less the gyroscopes", fell ? 0 : lat / latWant, 0.94, 1.03, "x", "(the wind takes the rest)");
            check("  steady, roll rate rms", std::sqrt(wob / std::max(1, n)) / DEG, 0, 1.5, "deg/s");
            check("  and over to the other side", fell ? 0 : -b.lean() / DEG, 25, 45, "deg");
        }
        set(flat, 25, 3);
        playerInput p;
        double most = 0, g = 0;
        for (int k = 0; k < 2000 * 6; k++) { p.steer = 1; p.throttle = clampd(0.12 + 0.2 * (25 - b.speed()), 0, 1); go(p, flat); if (k > 8000) { most = std::max(most, b.lean()); g = std::max(g, b.gLat); } }
        check("full lean", b.down ? 0 : most / DEG, 46, 57, "deg", "");
        check("cornering at full lean", g, 1.05, 1.35, "g");
        // the same at walking pace, both ways
        set(flat, 3, 1);
        double turned = 0;
        for (int k = 0; k < 2000 * 12; k++) { double t = k * BIKE_DT; p.steer = t < 6 ? 1 : -1; p.throttle = clampd(0.5 * (3.0 - b.speed()), 0, 0.3); go(p, flat); turned += std::fabs(b.omega.z) * BIKE_DT; }
        check("full lock at 11 km/h, left and right, upright after", b.down ? 1e3 : std::fabs(b.lean()) / DEG, 0, 20, "deg");
        check("  turned through", turned / DEG, 250, 1200, "deg");
    }
    void electronicsHelp() {
        head("electronics in a corner");
        for (bool on : {true, false}) {
            set(flat, 22, 2);
            if (!on) b.E.tc = b.E.abs = 0;
            playerInput p;
            for (int k = 0; k < 2000 * 6 && !b.down; k++) { double t = k * BIKE_DT; p.steer = t > 0.3 ? 0.95 : 0; p.throttle = t < 2.5 ? clampd(0.12 + 0.2 * (22 - b.speed()), 0, 1) : 0; p.frontBrake = t > 2.5 ? clampd((t - 2.5) * 4, 0, 1) : 0; go(p, flat); if (b.speed() < 1.0) break; }
            if (on) check("all the brake at 48 deg of lean, cornering ABS: upright", b.down ? 0 : 1, 1, 1, "");
            else check("the same with the ABS off: it goes down", b.down ? 1 : 0, 1, 1, "");
        }
        set(flat, 22, 2);
        playerInput p;
        for (int k = 0; k < 2000 * 5 && !b.down; k++) { double t = k * BIKE_DT; p.steer = t > 0.3 ? 0.95 : 0; p.throttle = t < 2.5 ? clampd(0.12 + 0.2 * (22 - b.speed()), 0, 1) : 1; go(p, flat); }
        check("all the throttle at 48 deg of lean, traction control: upright", b.down ? 0 : 1, 1, 1, "");
    }
    // full keys at random, as a beginner might: the rider and the ECU should keep it up nearly always
    void keys() {
        head("random full keys (throttle, brake, left, right), 16 rides of 60 s");
        int falls = 0;
        double km = 0;
        for (int seed = 100; seed < 116; seed++) {
            std::mt19937 g(static_cast<unsigned>(seed));
            auto U = [&] { return std::uniform_real_distribution<double>(0, 1)(g); };
            set(flat, 0, 0, gearMode::automatic);
            double thr = 0, brk = 0, ln = 0, tt = 0, tl = 0;
            int dir = 0, acc = 1;
            for (int k = 0; k < 2000 * 60; k++) {
                double t = k * BIKE_DT;
                if (t > tt) { double u = U(); acc = u < 0.62 ? 1 : u < 0.85 ? -1 : 0; tt = t + 0.4 + U() * 3; }
                if (t > tl) { double u = U(); dir = u < 0.35 ? -1 : u < 0.7 ? 1 : 0; tl = t + 0.25 + U() * 2.2; }
                thr = approach(thr, acc > 0, (acc > 0 ? 3.2 : 9.0) * BIKE_DT);
                brk = approach(brk, acc < 0, (acc < 0 ? 3.6 : 9.0) * BIKE_DT);
                ln = approach(ln, dir, 5.0 * BIKE_DT);
                playerInput p;
                p.throttle = thr; p.frontBrake = brk; p.steer = ln;
                go(p, flat);
                km += std::fabs(b.speed()) * BIKE_DT / 1000;
                if (b.down) { falls++; break; }
            }
        }
        check("falls", falls, 0, 2, "", "of 16");
        check("ridden", km, 14, 60, "km");
    }
    void lap() {
        head("two laps of the circuit by the demo rider");
        track t;
        session s(t, root, tuned);
        s.toStart(true);
        s.demoOn = true;
        s.pilot.gears = gearMode::automatic;
        s.demo.pace = 0.93;
        double lean = 0, v = 0, off = 0;
        for (int k = 0; k < 2000 * 320 && s.laps.lap < 3 && !s.machine.down; k++) {
            s.step({}, [](powertrain &) {});
            lean = std::max(lean, std::fabs(s.machine.lean()));
            v = std::max(v, s.machine.speed());
            off = std::max(off, std::fabs(s.machine.R.ground.lat) - t.at(s.machine.R.ground.s).half);
        }
        check("laps finished", s.laps.lap - 1, 2, 2, "");
        check("best lap", s.laps.best, 115, 135, "s");
        check("most lean", lean / DEG, 42, 56, "deg");
        check("fastest", v * 3.6, 240, 300, "km/h");
        check("off the road by at most", off, -10, 1.2, "m");
    }
    void numerics() {
        head("numerics");
        set(flat, 30, 4);
        playerInput p;
        p.steer = 0.5;
        auto c0 = std::chrono::steady_clock::now();
        for (int k = 0; k < 2000 * 10; k++) go(p, flat);
        double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - c0).count();
        check("all finite", b.finite() ? 1 : 0, 1, 1, "");
        check("the whole bike and engine, share of real time", el / 10 * 100, 0, 40, "%");
        v3 end[2];
        for (v3 &e : end) {       // two fresh bikes, ridden the same
            testBench x(root, tuned);
            x.set(flat, 30, 4);
            for (int k = 0; k < 2000 * 10; k++) x.go(p, flat);
            e = x.b.pos;
        }
        check("the same ride again ends in the same place", norm(end[0] - end[1]), 0, 0, "m");
    }

    int run(const std::string &which) {
        struct T { const char *name; void (testBench::*f)(); };
        static const T all[] = {{"rest", &testBench::rest}, {"launch", &testBench::launch}, {"wheelie", &testBench::wheelie}, {"braking", &testBench::braking}, {"cornering", &testBench::cornering},
                                {"electronics", &testBench::electronicsHelp}, {"keys", &testBench::keys}, {"lap", &testBench::lap}, {"numerics", &testBench::numerics}};
        bool any = false;
        for (const T &t : all) if (which == "all" || which == t.name) { (this->*t.f)(); any = true; }
        if (!any) { std::fprintf(stderr, "no such test: %s (all", which.c_str()); for (const T &t : all) std::fprintf(stderr, ", %s", t.name); std::fprintf(stderr, ")\n"); return 2; }
        std::printf("\n%d checks, %d off\n", count, bad);
        return bad ? 1 : 0;
    }
};

}  // namespace moto
