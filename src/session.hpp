// a ride: the bike, its rider and the circuit, the player's commands, laps, crashes and starting again.
// Everything here is deterministic and runs without a window; the app steps it on its own thread and
// reads snapshots of it.
#pragma once
#include "autopilot.hpp"
#include "ragdoll.hpp"
#include <functional>

namespace moto {

struct lapClock {
    int lap = 0;                    // laps begun
    double now = 0.0, last = 0.0, best = 0.0;
    bool valid = true, lastValid = true;
    double delta = 0.0;             // s against the best lap, here
    std::vector<double> trace, bestTrace;  // time at every 10 m of this and the best lap
};

struct session {
    const track &circuit;
    bike machine;
    rider pilot;
    autopilot demo;
    bool demoOn = false;
    lapClock laps;
    ragdoll body;
    double crashedFor = 0.0;        // s since the bike went down
    double wheelieFor = 0.0, bestWheelie = 0.0;
    double lastLd = 0.0;
    int crashes = 0, placed = 0;    // ... and how often it has been put somewhere (the cameras cut)
    playerInput used;               // what the rider was given this step
    std::string note;               // a message for the screen
    double noteAt = -10.0;

    // where the rider's joints are on the bike (set by whoever draws one; a crash starts from them)
    std::function<skeleton(const session &)> pose;

    session(const track &t, const std::string &engineRoot, bool tuned) : circuit(t), pilot(machine.P) {
        machine.engine = std::make_unique<powertrain>(engineRoot, tuned);
        toStart(false);
    }

    void say(const std::string &m) { note = m; noteAt = machine.time; }

    // on the grid, engine as asked
    void toStart(bool running) { place(circuit.startS - 18.0, 2.2, 0.0, running); laps.lap = 0; laps.valid = true; laps.now = 0.0; }
    // back on the road where it left it
    void recover() {
        bool run = true;
        double s = machine.R.hint >= 0 ? machine.R.ground.s : circuit.startS - 18.0;
        place(s - 6.0, 0.0, 0.0, run);
        laps.valid = false;
        say("back on track");
    }
    void place(double s, double lat, double v, bool running, int gear = -1) {
        trackSample a = circuit.at(s);
        double x = a.x + a.ty * lat, y = a.y - a.tx * lat;
        if (gear < 0) gear = 0;
        double time = machine.time;
        placed++;
        machine.place(circuit, x, y, std::atan2(a.ty, a.tx), v, running, gear);
        machine.time = time;
        pilot.reset(machine);
        demo.reset();
        body.on = false;
        crashedFor = wheelieFor = 0.0;
        lastLd = circuit.lapDistance(s);
        if (machine.F.temp < 60.0) machine.F.temp = machine.R.temp = 68.0;
    }

    template <class Sample> void step(const playerInput &in, Sample &&sample) {
        const double dt = BIKE_DT;
        playerInput p = in;
        pilot.useAskLean = false;
        if (demoOn && !machine.down) {
            p = demo.drive(machine, pilot, circuit, dt);
            if (!machine.engine->running()) { p.starter = true; p.throttle = 0.0; }
        }
        if (machine.down) p = playerInput{};
        used = p;
        bikeInputs b = pilot.step(machine, p, dt);
        bool was = machine.down;
        machine.step(b, circuit, sample);
        if (!machine.finite()) {  // never seen; if it ever happens, start again rather than show garbage
            recover();
            return;
        }
        if (machine.down && !was) {
            crashes++;
            laps.valid = false;
            if (pose) body.start(pose(*this), machine.vel, machine.omega, machine.pos, dt);
            say(std::fabs(machine.lean()) > 45.0 * DEG ? (machine.F.use > machine.R.use ? "lost the front" : "lost the rear")
                                                       : machine.hitWall ? "into the barrier" : machine.pitch() > 0.5 ? "looped it" : "over the front");
        }
        if (machine.down) {
            crashedFor += dt;
            body.step(circuit, dt);
        }
        timing(dt);
        if (!machine.down && !machine.F.onGround && machine.R.onGround && machine.pitch() > 6.0 * DEG && machine.speed() > 5.0) {
            wheelieFor += dt;
            bestWheelie = std::max(bestWheelie, wheelieFor);
        } else if (machine.F.onGround) wheelieFor = 0.0;
    }

private:
    void timing(double dt) {
        const double ld = circuit.lapDistance(machine.R.ground.s), L = circuit.length;
        laps.now += dt;
        if (std::fabs(machine.R.ground.lat) > circuit.at(machine.R.ground.s).half + track::KERB + 0.6 && laps.lap > 0) laps.valid = false;
        if (lastLd > 0.92 * L && ld < 0.08 * L && !machine.down) {
            if (laps.lap > 0 && laps.now > 60.0) {
                laps.last = laps.now;
                laps.lastValid = laps.valid;
                if (laps.valid && (laps.best <= 0.0 || laps.now < laps.best)) {
                    laps.best = laps.now;
                    laps.bestTrace = laps.trace;
                    say("best lap");
                }
            }
            laps.lap++;
            laps.now = 0.0;
            laps.valid = true;
            laps.trace.assign(static_cast<std::size_t>(L / 10.0) + 2, 0.0);
        }
        if (laps.lap > 0 && !laps.trace.empty()) {
            std::size_t i = std::min(laps.trace.size() - 1, static_cast<std::size_t>(ld / 10.0));
            laps.trace[i] = laps.now;
            if (i < laps.bestTrace.size() && laps.bestTrace[i] > 0.0) laps.delta = laps.now - laps.bestTrace[i];
        }
        lastLd = ld;
    }
};

}  // namespace moto
