// engine_simulator's Ducati V4 turning the rear wheel, used unchanged.
//
// engine_simulator runs the crank-angle engine, its ECU, the clutch and the gearbox's dogs in
// engineSim::step at 40 kHz, and ends each step by moving a simple one-mass bike. Here the real bike
// replaces that mass: with drivetrain::tyreSlip on, the clutch torque it computes depends only on the
// crank's speed and on vWheel through the gears. So every 25 us substep this adapter writes the real
// rear wheel's speed in, steps the engine, takes the clutch torque through the gears and the chain to
// the wheel, and turns the wheel against the tyre's and the caliper's torque.
//
// The gearbox runs in engine_simulator's manual mode with its quickshifter; the clutch lever is the
// rider's (src/rider.hpp), so launch, take-off and the automatic mode are riding, not a rewrite of
// its drivetrain.
#pragma once
#include "engsim.hpp"
#include "math3.hpp"
#include "tyre.hpp"
#include <memory>
#include <stdexcept>
#include <string>

namespace moto {

class powertrain {
public:
    const engineType *type = nullptr;
    engineModel model;
    engineSim sim;
    exhaustLayout layout;
    std::unique_ptr<engineSound> snd;     // engine_simulator's synthesis (startSound)
    double lever = 1.0;                   // clutch engagement the rider's hand asks for, 0 pulled .. 1 home
    double wheelTorque = 0.0;             // N m on the rear wheel from the chain, averaged over the last step
    double crankAlpha = 0.0;              // rad/s^2, the crank's mean acceleration, smoothed
    double omegaC0 = 0.0;

    // root: engine_simulator's folder; tuned: its race-exhaust version of the same engine
    powertrain(const std::string &root, bool tuned) {
        type = findEngineType("v4");
        if (!type) throw std::runtime_error("engine_simulator has no \"v4\" engine");
        if (tuned) {
            type = findVariant(*type, "tuned");
            if (!type) throw std::runtime_error("engine_simulator's v4 has no tuned version");
        }
        std::string mesh = root + "/" + type->meshFile;
        if (!std::ifstream(mesh).good())
            throw std::runtime_error("missing " + mesh + " (run `make meshes`)");
        model = loadEngine(mesh);
        setupSim(sim, model, *type, model.cyls[0].theta0);
        layout = type->exhaust(model);
        sim.drive.wheelieControl = false;  // the bike's own electronics (src/bike.hpp) trim the fuel through hostTrim
        reset(false);
    }

    void startSound() {
        snd = std::make_unique<engineSound>(1.0 / PHYS_DT, sim, &layout);
        snd->setScene(model, &layout);
    }

    void reset(bool running) {
        sim.drive.automatic = false;
        sim.reset(model.cyls[0].theta0);
        sim.drive.tyreSlip = true;
        sim.hostTrim = 1.0;
        sim.starter = false;
        sim.ignition = true;
        lever = 1.0;
        wheelTorque = crankAlpha = roadV = 0.0;
        if (running) {  // started and settled at idle, in neutral
            sim.starter = true;
            for (int k = 0; k < 3 * 40000 && sim.rpm() < 900.0; k++) step(0.0);
            sim.starter = false;
            for (int k = 0; k < 60000; k++) step(0.0);
            sim.time = 0.0;
            sim.drive.lastShift = sim.drive.messageTime = -10.0;
        }
        omegaC0 = sim.omega;
    }

    double rpm() const { return sim.rpm(); }
    int gear() const { return sim.drive.gear; }
    bool running() const { return !sim.stalled && sim.rpm() > 500.0; }
    bool shifting() const { return sim.drive.qsPhase != 0; }
    double limiter() const { return sim.P.revLimit; }
    // engine rpm in gear g at this wheel speed
    double rpmIn(int g, double omegaW) const {
        const drivetrainParams &P = sim.drive.P;
        return g < 1 ? 0.0 : omegaW * P.finalDrive * P.primary * P.ratios[g] * 60.0 / (2.0 * PI_D);
    }
    double totalRatio() const { return sim.drive.coupled() ? sim.drive.ratio() * sim.drive.P.finalDrive : 0.0; }
    void shift(int dir) { sim.drive.bikeShift(dir, sim.time, false); }
    void neutral() { sim.drive.bikeShift(0, sim.time, true); }

    // what the wheel side of the gearbox adds to the wheel's inertia
    double reflected() const { double r = totalRatio(); return sim.drive.P.inputInertia * r * r; }

    // one engine step against the rear wheel's speed; returns the torque on the wheel
    double step(double omegaW) {
        drivetrain &d = sim.drive;
        host(omegaW);
        d.clutch = lever;             // the lever is the clutch: engine_simulator's own pedal ramp is overridden
        d.clutchPedal = lever < 0.5;
        sim.step(PHYS_DT);
        double t = d.coupled() ? d.clutchTorque * d.ratio() * d.P.finalDrive : 0.0;
        t *= t > 0.0 ? d.P.efficiency : 1.0 / d.P.efficiency;
        host(omegaW);
        return t;
    }

    // one chassis step: n engine steps with the tyre's torque held, and the rear brake as dry friction
    template <class Sample>
    void advance(int n, wheelState &w, double inertia, double tyreTorque, double brakeTorque, double speed, Sample &&sample) {
        roadV = speed;
        double sum = 0.0, used = 0.0;
        for (int k = 0; k < n; k++) {
            double t = step(w.omega);
            sample(*this);
            double I = inertia + reflected();
            double om = w.omega + (t - tyreTorque) / I * PHYS_DT;
            double stop = brakeTorque / I * PHYS_DT;
            double br = clampd(om, -stop, stop);
            w.omega = om - br;
            used += br * I / PHYS_DT;
            sum += t;
        }
        wheelTorque = sum / n;
        w.brake = used / n;
        double a = (sim.omega - omegaC0) / (n * PHYS_DT);
        omegaC0 = sim.omega;
        crankAlpha += (a - crankAlpha) * lag(n * PHYS_DT, 0.012);
    }

private:
    double roadV = 0.0;
    void host(double omegaW) {  // engine_simulator's one-mass bike follows the real one
        drivetrain &d = sim.drive;
        d.tyreSlip = true;
        d.v = roadV;
        d.vWheel = omegaW * d.P.wheelRadius;
        d.accel = 0.0;
        d.grade = 0.0;
        d.extraResist = 0.0;
        d.brake = false;
    }
};

}  // namespace moto
