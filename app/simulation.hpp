// the simulation on its own thread, in real time, with the sound made from it sample by sample. The
// window sends it the player's controls and reads the newest snapshot; a slow frame never slows the
// physics or breaks the sound.
#pragma once
#include "app/ridermodel.hpp"
#include "app/hud.hpp"
#include "src/ridesound.hpp"
#include <chrono>
#include <mutex>
#include <thread>

namespace moto {

// everything a frame needs, copied out of the session
struct snapshot {
    bikePose bike;
    riderPose rider;
    skeleton doll{};
    bool dollOn = false;
    instruments dash;
    v3 contactF, contactR, velF, velR, scrapeAt;
    double slideF = 0, slideR = 0, loadF = 0, loadR = 0, scrape = 0, leanF = 0, leanR = 0;
    bool groundF = false, groundR = false;
    surface surfF = surface::asphalt, surfR = surface::asphalt;
    int pops = 0, hint = -1, resets = 0;
    double popAmp = 0;
    double stamp = 0;       // real time it was taken
    double scale = 1;       // simulated per real second
};

inline double realNow() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

class simulation {
public:
    session ride;
    rideSound extra;
    std::unique_ptr<engineAudio> audio;
    const bikeModel *model = nullptr;

    struct controls {
        playerInput in;
        double scale = 1.0;
        bool paused = false;
        listenerPose ear;
        bool helmet = false, haveEar = false;
    };

    simulation(const track &t, const std::string &engineRoot, bool tuned) : ride(t, engineRoot, tuned) {}
    ~simulation() { stop(); }

    void startSound() {
        ride.machine.engine->startSound();
        // the mono balance is the one heard from the chase camera
        listenerPose behind = ear(fvec{-2.6f, 0, 1.55f}, fvec{0, -1, 0});
        ride.machine.engine->snd->calibrateListener(behind);
        ride.machine.engine->snd->setListener(behind);   // its mixer is silent until it knows where the ears are
        audio = std::make_unique<engineAudio>();
        audio->play();
    }
    // a place and a right-hand direction in the design frame, as engine_simulator's mixer wants them:
    // millimetres from the crank, x to the rear, y up, z to the left
    static listenerPose ear(fvec at, fvec right) {
        listenerPose l;
        fvec d = at - bikeModel::CRANK;
        l.eye = fvec{-d.x, d.z, d.y} * 1000.f;
        l.right = safeNorm(fvec{-right.x, right.z, right.y});
        return l;
    }

    void start() {
        quit = false;
        worker = std::thread([this] { loop(); });
    }
    void stop() {
        quit = true;
        if (worker.joinable()) worker.join();
    }
    void set(const controls &c) { std::lock_guard<std::mutex> g(m); now = c; }
    // something to do to the session between two steps
    void ask(std::function<void(session &)> f) { std::lock_guard<std::mutex> g(m); jobs.push_back(std::move(f)); }
    snapshot latest() { std::lock_guard<std::mutex> g(m); return shot; }

    // without a thread: n steps here and now (scripted shots)
    void run(const controls &c, int n) {
        now = c;
        for (int k = 0; k < n; k++) one(c);
        shot = take(c);
    }

private:
    std::thread worker;
    std::mutex m;
    controls now;
    std::vector<std::function<void(session &)>> jobs;
    snapshot shot;
    std::atomic<bool> quit{false};
    double heat = 0.0, dF = 0.0, dR = 0.0, look = 0.0, maxL = 0.0, maxR = 0.0;

    void one(const controls &c) {
        bike &b = ride.machine;
        powertrain &e = *b.engine;
        auto sample = [&](powertrain &p) {
            if (!p.snd) return;
            p.snd->sample(p.sim);
            if (!audio) return;
            float l, r;
            p.snd->stereo(l, r);
            double L = l, R = r;
            extra.sample(L, R);
            audio->ring.push({static_cast<float>(L), static_cast<float>(R)});
        };
        ride.step(c.in, sample);
        // what is slow and only seen: brake and exhaust heat, the rider's eyes
        const double dt = BIKE_DT;
        dF += (b.F.brake * std::fabs(b.F.omega) / 170e3 - dF * (0.16 + 0.004 * std::fabs(b.airSpeed))) * dt;
        dR += (b.R.brake * std::fabs(b.R.omega) / 90e3 - dR * (0.16 + 0.004 * std::fabs(b.airSpeed))) * dt;
        double load = clampd(e.sim.pMan / 101325.0, 0, 1) * clampd(e.rpm() / 12000.0, 0, 1);
        heat += (load - heat) * dt / (load > heat ? 5.0 : 11.0);
        if (b.R.hint >= 0) {
            double v = std::max(0.0, b.speed());
            trackSample a = ride.circuit.at(b.R.ground.s + 9.0 + 0.75 * v);
            v3 d = v3{a.x + a.ty * 0.5 * a.line, a.y - a.tx * 0.5 * a.line, b.pos.z} - b.pos, h = b.heading();
            double ang = std::atan2(dot(d, v3{h.y, -h.x, 0}), dot(d, h));
            if (std::fabs(ang) > 1.3 || v < 2.0) ang = 0.0;
            look += (clampd(ang, -0.85, 0.85) - look) * lag(dt, 0.18);
        }
        double ln = b.lean();
        if (!b.down && b.speed() > 6.0) { maxL = std::max(maxL * (1.0 - 0.05 * dt), -ln); maxR = std::max(maxR * (1.0 - 0.05 * dt), ln); }
    }

    snapshot take(const controls &c) {
        snapshot s;
        const bike &b = ride.machine;
        const powertrain &e = *b.engine;
        const rider &r = ride.pilot;
        s.bike.pos = b.pos; s.bike.q = b.q; s.bike.vel = b.vel; s.bike.shift = b.shift;
        s.bike.steer = b.steer; s.bike.travelF = b.F.travel; s.bike.travelR = b.R.travel;
        s.bike.angleF = b.F.angle; s.bike.angleR = b.R.angle; s.bike.omegaF = b.F.omega; s.bike.omegaR = b.R.omega;
        s.bike.theta = e.sim.theta; s.bike.rpm = e.rpm();
        for (int k = 0; k < 4; k++) s.bike.flame[k] = float(e.sim.glow(k));
        s.bike.heat = smooth01((heat - 0.35) / 0.6); s.bike.discF = smooth01((dF - 0.35) / 0.9); s.bike.discR = smooth01((dR - 0.35) / 0.9);
        s.bike.throttle = ride.used.throttle; s.bike.brakeF = b.brakeF; s.bike.brakeR = b.brakeR; s.bike.lever = r.lever;
        s.rider.tuck = r.tuck; s.rider.hang = r.hang; s.rider.foot = smooth01(r.footDown); s.rider.brake = smooth01((b.lineF - 0.05) / 0.5) * smooth01(b.speed() / 12.0);
        s.rider.lean = b.lean(); s.rider.steer = b.steer; s.rider.look = look; s.rider.gearFoot = clampd(1.0 - r.sinceShift / 0.28, 0.0, 1.0);
        s.dollOn = ride.body.on;
        s.doll = ride.body.p;
        s.contactF = b.F.contact; s.contactR = b.R.contact;
        s.velF = s.velR = b.vel;
        s.slideF = b.F.slideV; s.slideR = b.R.slideV; s.loadF = b.F.load; s.loadR = b.R.load; s.leanF = b.F.camber; s.leanR = b.R.camber;
        s.groundF = b.F.onGround; s.groundR = b.R.onGround; s.surfF = b.F.surf; s.surfR = b.R.surf;
        s.scrape = b.scrape; s.scrapeAt = b.scrapeAt;
        if (e.snd) { s.pops = e.snd->popCount; s.popAmp = e.snd->popLastAmp; }
        s.hint = b.R.hint;
        s.resets = ride.placed;
        instruments &q = s.dash;
        q.speed = b.speed(); q.rpm = e.rpm(); q.limiter = e.limiter(); q.lean = b.lean(); q.maxLeanL = maxL; q.maxLeanR = maxR; q.gLong = b.gLong; q.gLat = b.gLat; q.gear = e.gear();
        q.throttle = ride.used.throttle; q.frontBrake = b.lineF; q.rearBrake = std::max(ride.used.rearBrake, 0.0); q.clutch = 1.0 - r.lever; q.trim = b.trim;
        q.engineOn = e.running(); q.ignition = e.sim.ignition; q.starter = e.sim.starter; q.stalled = e.sim.stalled && b.time > 5.0;
        q.tc = b.tcActive; q.wc = b.wcActive; q.abs = b.absActive; q.revCut = e.sim.revCut; q.shifting = e.shifting();
        q.E = b.E; q.gears = r.gears; q.steering = r.steering; q.demo = ride.demoOn; q.down = b.down; q.crashedFor = ride.crashedFor;
        q.tempF = b.F.temp; q.tempR = b.R.temp; q.useF = b.F.use; q.useR = b.R.use; q.surfR = b.R.surf;
        q.laps.lap = ride.laps.lap; q.laps.now = ride.laps.now; q.laps.last = ride.laps.last; q.laps.best = ride.laps.best; q.laps.valid = ride.laps.valid; q.laps.lastValid = ride.laps.lastValid; q.laps.delta = ride.laps.delta;
        q.s = b.R.ground.s; q.lat = b.R.ground.lat; q.x = b.pos.x; q.y = b.pos.y; q.yaw = b.yaw();
        double drv = e.sim.time - e.sim.drive.messageTime;
        bool gearbox = e.sim.drive.message.rfind("downshift refused", 0) == 0 && drv < 1.6;
        q.note = gearbox ? e.sim.drive.message : ride.note;
        q.noteAge = gearbox ? drv : b.time - ride.noteAt;
        if (b.down) { q.note = ride.note; }
        q.wheelie = ride.wheelieFor; q.bestWheelie = ride.bestWheelie; q.time = b.time;
        s.scale = c.paused ? 0.0 : c.scale;
        s.stamp = realNow();
        return s;
    }

    void loop() {
        double last = realNow(), due = 0.0;
        while (!quit) {
            controls c;
            std::vector<std::function<void(session &)>> todo;
            {
                std::lock_guard<std::mutex> g(m);
                c = now;
                todo.swap(jobs);
            }
            for (auto &f : todo) f(ride);
            double t = realNow();
            due = std::min(due + (t - last) * (c.paused ? 0.0 : c.scale), 0.05);
            last = t;
            powertrain &e = *ride.machine.engine;
            if (audio) audio->simPerOut = (1.0 / PHYS_DT) * std::max(0.02, c.scale) / engineAudio::RATE;
            if (e.snd && c.haveEar) e.snd->setListener(c.ear);
            extra.helmet = c.helmet;
            extra.update(ride.machine, ride.body.on ? ride.body.slideV : 0.0);
            int n = 0;
            while (due >= BIKE_DT && n < 20) { one(c); due -= BIKE_DT; n++; }
            snapshot s = take(c);
            {
                std::lock_guard<std::mutex> g(m);
                shot = std::move(s);
            }
            std::this_thread::sleep_for(std::chrono::microseconds(n >= 20 ? 50 : 900));
        }
    }
};

}  // namespace moto
