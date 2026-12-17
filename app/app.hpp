// the window: input, the frame, and scripted shots
#pragma once
#include "app/cameras.hpp"
#include "app/effects.hpp"
#include "app/worldmesh.hpp"
#include <SFML/Window.hpp>

namespace moto {

struct appOptions {
    std::string engineRoot = ENGINE_SIM_DIR;
    bool tuned = false, sound = true, demo = false, full = false;
    int width = 1440, height = 860;
    std::string shot;            // save a picture and quit
    double shotAt = 8.0;         // ... after this many simulated seconds
    double shotFrom = -1.0;      // start the shot's ride at this distance along the circuit, already rolling
    int camera = 0, light = 0;
    bool xray = false, hud = true, line = true, help = false;
    double pace = 0.93, orbitYaw = 2.5, orbitPitch = 0.16, orbitDist = 4.2;
    bool crash = false;
    std::string keys;            // scripted key presses for the live window: "0.5:+Enter 2:-Enter 2.5:E 3:+W"
    double bench = 0.0;          // > 0: run the live window this many seconds, print how it did and quit
};

class app {
public:
    explicit app(const appOptions &o) : O(o) {}

    int run() {
        sf::ContextSettings cs;
        cs.majorVersion = 3;
        cs.minorVersion = 3;
        cs.attributeFlags = sf::ContextSettings::Core;
        cs.depthBits = 24;
        sf::VideoMode desk = sf::VideoMode::getDesktopMode();
        unsigned w = std::min(static_cast<unsigned>(O.width), desk.size.x), h = std::min(static_cast<unsigned>(O.height), desk.size.y > 80 ? desk.size.y - 80 : desk.size.y);
        if (!O.shot.empty()) { w = static_cast<unsigned>(O.width); h = static_cast<unsigned>(O.height); }
        sf::Window win(O.full ? desk : sf::VideoMode({w, h}), "Panigale V4", sf::Style::Default, O.full ? sf::State::Fullscreen : sf::State::Windowed, cs);
        if (win.getSettings().majorVersion < 3) throw std::runtime_error("needs OpenGL 3.3");
        win.setVerticalSyncEnabled(O.shot.empty());
        win.setKeyRepeatEnabled(false);

        track circuit;
        fontAtlas font;
        if (!font.load(O.engineRoot + "/SpaceMono-Regular.ttf")) throw std::runtime_error("cannot load " + O.engineRoot + "/SpaceMono-Regular.ttf");
        if (!win.setActive(true)) throw std::runtime_error("no OpenGL context");
        font.upload();
        R.init();
        R.atlasTex = font.tex;
        R.light = timeOfDay(O.light);
        R.startS = float(circuit.startS);
        R.trackLen = float(circuit.length);
        world.build(circuit, font);
        simulation sim(circuit, O.engineRoot, O.tuned);
        machine.build(sim.ride.machine, font);
        machine.xray = O.xray;
        sim.ride.pose = [this](const session &s) { return worldSkeleton(s); };
        sim.model = &machine;
        hud.init(font);
        dash.init(font);
        map.build(circuit);
        makeDash();
        rig.mode = static_cast<camMode>(std::clamp(O.camera, 0, static_cast<int>(camMode::COUNT) - 1));
        rig.orbitYaw = O.orbitYaw; rig.orbitPitch = O.orbitPitch; rig.orbitDist = O.orbitDist;
        showHud = O.hud;
        showLine = O.line;
        showHelp = O.help;
        sim.ride.demo.pace = O.pace;
        if (!O.shot.empty() && O.bench <= 0.0) return scripted(win, sim, circuit);

        sim.ride.demoOn = O.demo;
        if (O.sound) sim.startSound();
        sim.start();
        simulation::controls ctl;
        double last = realNow();
        const double benchT0 = last;
        double benchSim0 = -1.0, worst = 0.0;
        std::vector<double> benchDt;
        std::size_t leastAudio = 1u << 30;
        int slow = 0;
        std::vector<scriptKey> script = parseKeys(O.keys);
        std::size_t scriptAt = 0;
        static const double SLOW[] = {1.0, 0.5, 0.25, 0.1, 0.03};
        while (win.isOpen()) {
            double t = realNow(), dt = clampd(t - last, 1e-4, 0.1);
            last = t;
            while (auto ev = win.pollEvent()) {
                if (ev->is<sf::Event::Closed>()) win.close();
                else if (ev->is<sf::Event::FocusLost>()) { held.fill(false); dragging = false; }
                else if (auto *k = ev->getIf<sf::Event::KeyReleased>()) { if (auto i = static_cast<unsigned>(k->code); i < held.size()) held[i] = false; }
                else if (auto *b = ev->getIf<sf::Event::MouseButtonPressed>()) { dragging = b->button == sf::Mouse::Button::Left; mouse = b->position; }
                else if (ev->is<sf::Event::MouseButtonReleased>()) dragging = false;
                else if (auto *mv = ev->getIf<sf::Event::MouseMoved>()) {
                    if (dragging) { rig.orbitYaw -= (mv->position.x - mouse.x) * 0.006; rig.orbitPitch = clampd(rig.orbitPitch + (mv->position.y - mouse.y) * 0.005, -0.08, 1.4); }
                    mouse = mv->position;
                } else if (auto *wh = ev->getIf<sf::Event::MouseWheelScrolled>()) {
                    if (wh->wheel == sf::Mouse::Wheel::Vertical) rig.orbitDist = clampd(rig.orbitDist * std::pow(0.92, wh->delta), 1.4, 30.0);
                } else if (auto *jb = ev->getIf<sf::Event::JoystickButtonPressed>()) padButton(sim, jb->button);
                else if (auto *k = ev->getIf<sf::Event::KeyPressed>()) {
                    if (auto i = static_cast<unsigned>(k->code); i < held.size()) held[i] = true;
                    key(win, sim, k->code, ctl, slow);
                    ctl.scale = SLOW[slow];
                }
            }
            for (; scriptAt < script.size() && t - benchT0 >= script[scriptAt].t; scriptAt++) {
                const scriptKey &q = script[scriptAt];
                held[static_cast<unsigned>(q.k)] = q.kind > 0;
                if (q.kind >= 0) key(win, sim, q.k, ctl, slow);
                ctl.scale = SLOW[slow];
                snapshot z = sim.latest();
                std::printf("%5.1f s  %s%-9s %4.0f km/h  gear %d  %5.0f rpm  lean %3.0f  %s\n", t - benchT0, q.kind > 0 ? "+" : q.kind < 0 ? "-" : " ", q.name.c_str(), z.dash.speed * 3.6, z.dash.gear, z.dash.rpm, z.dash.lean / DEG, z.dash.down ? "DOWN" : z.dash.engineOn ? "" : "engine off");
            }
            if (!win.isOpen()) break;
            readControls(win, ctl.in, dt);
            snapshot s = sim.latest();
            if (s.resets != seenResets) { seenResets = s.resets; rig.fresh = true; R.cut(); fx.clear(); }
            draw(win, sim, circuit, s, dt, t);
            // the ears are at the camera
            fmat C = machine.chassis(R, posed);
            auto toDesign = [&](fvec d) { return fvec{C.at(0, 0) * d.x + C.at(1, 0) * d.y + C.at(2, 0) * d.z, C.at(0, 1) * d.x + C.at(1, 1) * d.y + C.at(2, 1) * d.z, C.at(0, 2) * d.x + C.at(1, 2) * d.y + C.at(2, 2) * d.z}; };
            ctl.ear = simulation::ear(toDesign(fvec{-C.at(0, 3), -C.at(1, 3), -C.at(2, 3)}), toDesign(R.cam.right));
            ctl.haveEar = true;
            ctl.helmet = rig.firstPerson();
            ctl.paused = paused;
            sim.set(ctl);
            win.display();
            if (O.bench > 0.0) {
                if (t - benchT0 > 2.0) {
                    if (benchSim0 < 0.0) benchSim0 = s.dash.time - (s.stamp - benchT0 - 2.0);
                    benchDt.push_back(dt);
                    worst = std::max(worst, dt);
                    if (sim.audio) leastAudio = std::min(leastAudio, sim.audio->ring.size());
                }
                if (t - benchT0 > 2.0 + O.bench) {
                    std::sort(benchDt.begin(), benchDt.end());
                    double sum = 0.0;
                    for (double x : benchDt) sum += x;
                    std::printf("%zu frames at %ux%u: %.1f fps, 1%% worst %.1f ms, worst %.1f ms; simulated %.2f s of %.2f s; least sound queued %.0f ms\n", benchDt.size(), win.getSize().x, win.getSize().y,
                                benchDt.size() / sum, benchDt[benchDt.size() * 99 / 100] * 1e3, worst * 1e3, s.dash.time - benchSim0, s.stamp - benchT0 - 2.0, sim.audio ? leastAudio / 40.0 : 0.0);
                    if (!O.shot.empty()) savePicture(win, O.shot);
                    win.close();
                }
            }
            if (GLenum e = glGetError(); e != GL_NO_ERROR && !complained) { std::fprintf(stderr, "OpenGL error 0x%x\n", e); complained = true; }
        }
        sim.stop();
        sim.audio.reset();
        return 0;
    }

private:
    appOptions O;
    renderer3d R;
    worldMesh world;
    bikeModel machine;
    riderModel man;
    cameraRig rig;
    effects fx;
    canvas hud, dash;
    miniMap map;
    GLuint dashTex = 0, dashFbo = 0;
    std::array<bool, sf::Keyboard::KeyCount> held{};
    bool dragging = false, paused = false, showHud = true, showHelp = false, showLine = true, mouseLean = false, muted = false, complained = false;
    sf::Vector2i mouse;
    double kThr = 0, kBrk = 0, kRear = 0, kLean = 0, kClu = 0, clock = 0;
    bool seenLT = false, seenRT = false;
    int seenResets = 0, lightNow = 0;
    bikePose posed;
    std::array<fvec, JOINTS> joints{};

    bool down(sf::Keyboard::Key k) const { auto i = static_cast<unsigned>(k); return i < held.size() && held[i]; }

    void key(sf::Window &win, simulation &sim, sf::Keyboard::Key k, simulation::controls &ctl, int &slow) {
        using K = sf::Keyboard::Key;
        auto job = [&](std::function<void(session &)> f) { sim.ask(std::move(f)); };
        switch (k) {
        case K::Escape: if (showHelp) showHelp = false; else win.close(); break;
        case K::F1: case K::Slash: showHelp = !showHelp; break;
        case K::E: job([](session &s) { s.pilot.askShift(1); }); break;
        case K::Q: job([](session &s) { s.pilot.askShift(-1); }); break;
        case K::N: job([](session &s) { s.pilot.askNeutral(); }); break;
        case K::I: job([](session &s) { auto &e = s.machine.engine->sim; e.ignition = !e.ignition; s.say(e.ignition ? "ignition on" : "ignition off"); }); break;
        case K::T: job([](session &s) {
                auto &g = s.pilot.gears;
                g = g == gearMode::quickshift ? gearMode::automatic : g == gearMode::automatic ? gearMode::manual : gearMode::quickshift;
                s.say(g == gearMode::automatic ? "automatic: it changes gear for you" : g == gearMode::quickshift ? "quickshifter: E and Q, the clutch looks after itself" : "manual: C is the clutch, and it will stall");
            }); break;
        case K::Y: job([](session &s) {
                auto &m = s.pilot.steering;
                m = m == steerMode::lean ? steerMode::torque : steerMode::lean;
                s.say(m == steerMode::lean ? "steering: you choose the lean, the rider countersteers" : "steering: your hands on the bars, push right to go right");
            }); break;
        case K::Num1: job([](session &s) { auto &v = s.machine.E.tc; v = std::max(0, v - 1); s.say("traction control " + (v ? std::to_string(v) : std::string("off"))); }); break;
        case K::Num2: job([](session &s) { auto &v = s.machine.E.tc; v = std::min(8, v + 1); s.say("traction control " + std::to_string(v)); }); break;
        case K::Num3: job([](session &s) { auto &v = s.machine.E.wheelie; v = std::max(0, v - 1); s.say("wheelie control " + (v ? std::to_string(v) : std::string("off"))); }); break;
        case K::Num4: job([](session &s) { auto &v = s.machine.E.wheelie; v = std::min(8, v + 1); s.say("wheelie control " + std::to_string(v)); }); break;
        case K::Num5: job([](session &s) { auto &v = s.machine.E.abs; v = (v + 2) % 3; s.say(v == 2 ? "ABS road: cornering, keeps the rear down" : v == 1 ? "ABS track: front only, the rear may lift" : "ABS off"); }); break;
        case K::Num6: job([](session &s) { auto &v = s.machine.E.engineBrake; v = (v + 1) % 4; s.say("engine brake control " + (v ? std::to_string(v) : std::string("off"))); }); break;
        case K::V: rig.next(); R.cut(); sim.ask([m = rig.mode](session &s) { s.say(nameOf(m)); }); break;
        case K::X: machine.xray = !machine.xray; break;
        case K::K: showLine = !showLine; break;
        case K::L: lightNow = (lightNow + 1) % 3; R.light = timeOfDay(lightNow); break;
        case K::H: showHud = !showHud; break;
        case K::B: mouseLean = !mouseLean; sim.ask([on = mouseLean](session &s) { s.say(on ? "mouse: left and right of the middle leans" : "mouse off"); }); break;
        case K::R: job([](session &s) { s.recover(); }); break;
        case K::Backspace: job([](session &s) { s.toStart(s.machine.engine->running()); }); break;
        case K::F: job([](session &s) { s.demoOn = !s.demoOn; s.say(s.demoOn ? "demo rider" : "yours"); if (s.demoOn && s.pilot.gears == gearMode::manual) s.pilot.gears = gearMode::automatic; if (s.demoOn) { s.pilot.gears = gearMode::automatic; } }); break;
        case K::P: paused = !paused; break;
        case K::M: muted = !muted; if (sim.audio) sim.audio->muted = muted; break;
        case K::LBracket: slow = std::min(slow + 1, 4); break;
        case K::RBracket: slow = std::max(slow - 1, 0); break;
        default: break;
        }
        (void)ctl;
    }
    void padButton(simulation &sim, unsigned b) {
        auto job = [&](std::function<void(session &)> f) { sim.ask(std::move(f)); };
        if (b == 0) job([](session &s) { s.pilot.askShift(1); });
        else if (b == 2) job([](session &s) { s.pilot.askShift(-1); });
        else if (b == 3) { rig.next(); R.cut(); }
        else if (b == 6) sim.ask([](session &s) { s.recover(); });
    }

    // the keys as hands and feet: they move there, they do not jump
    void readControls(sf::Window &win, playerInput &in, double dt) {
        using K = sf::Keyboard::Key;
        const double part = down(K::LShift) || down(K::RShift) ? 0.5 : 1.0;
        auto go = [&](double &x, bool on, double up, double dn) { x = approach(x, on ? part : 0.0, (on && x < part ? up : dn) * dt); };
        go(kThr, down(K::W) || down(K::Up), 3.2, 9.0);
        go(kBrk, down(K::S) || down(K::Down), 3.6, 9.0);
        go(kRear, down(K::Space), 5.0, 9.0);
        go(kClu, down(K::C), 14.0, 2.6);
        double dir = (down(K::D) || down(K::Right) ? 1.0 : 0.0) - (down(K::A) || down(K::Left) ? 1.0 : 0.0);
        double target = dir * part;
        kLean = approach(kLean, target, (dir != 0.0 && signd(dir) != signd(kLean) ? 7.0 : dir != 0.0 ? 3.6 : 5.0) * dt);
        in.throttle = kThr; in.frontBrake = kBrk; in.rearBrake = kRear; in.clutch = kClu; in.steer = kLean;
        in.starter = down(K::Enter);
        if (mouseLean && win.hasFocus() && dir == 0.0) {
            double x = (mouse.x - win.getSize().x * 0.5) / (win.getSize().x * 0.38);
            x = clampd(x, -1.0, 1.0);
            in.steer = std::fabs(x) < 0.03 ? 0.0 : x;
        }
        // a gamepad: left stick leans, triggers are throttle and front brake, bumpers the rear brake and clutch
        for (unsigned j = 0; j < sf::Joystick::Count; j++) {
            if (!sf::Joystick::isConnected(j)) continue;
            using A = sf::Joystick::Axis;
            auto ax = [&](A a) { return sf::Joystick::hasAxis(j, a) ? sf::Joystick::getAxisPosition(j, a) / 100.0 : 0.0; };
            double x = ax(A::X), lt = ax(A::Z), rt = ax(A::R);
            seenLT |= std::fabs(lt) > 0.02; seenRT |= std::fabs(rt) > 0.02;   // triggers read 0 until first touched
            double dead = std::fabs(x) < 0.08 ? 0.0 : (x - signd(x) * 0.08) / 0.92;
            if (dead != 0.0) in.steer = signd(dead) * std::pow(std::fabs(dead), 1.4);
            if (seenRT) in.throttle = std::max(in.throttle, clampd((rt + 1.0) * 0.5, 0.0, 1.0));
            if (seenLT) in.frontBrake = std::max(in.frontBrake, clampd((lt + 1.0) * 0.5, 0.0, 1.0));
            if (sf::Joystick::isButtonPressed(j, 5) || sf::Joystick::isButtonPressed(j, 1)) in.rearBrake = std::max(in.rearBrake, 0.8);
            if (sf::Joystick::isButtonPressed(j, 4)) in.clutch = 1.0;
            if (sf::Joystick::isButtonPressed(j, 7)) in.starter = true;
            break;
        }
    }

    void makeDash() {
        glGenTextures(1, &dashTex);
        glBindTexture(GL_TEXTURE_2D, dashTex);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 640, 384, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glGenerateMipmap(GL_TEXTURE_2D);
        glGenFramebuffers(1, &dashFbo);
        glBindFramebuffer(GL_FRAMEBUFFER, dashFbo);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, dashTex, 0);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        R.screenTex = dashTex;
    }

    // the rider's joints in the world, from the session itself (a crash starts from these)
    skeleton worldSkeleton(const session &s) const {
        bikePose p;
        p.pos = s.machine.pos; p.q = s.machine.q; p.shift = s.machine.shift; p.steer = s.machine.steer;
        riderPose r;
        r.tuck = s.pilot.tuck; r.hang = s.pilot.hang;
        skeleton k = riderModel::pose(r, machine, p);
        m3 M = p.q.matrix();
        for (v3 &j : k) j = p.pos + M * (j - v3{s.machine.P.cgX, 0, s.machine.P.cgH} - p.shift);
        return k;
    }

    void draw(sf::Window &win, simulation &sim, const track &circuit, const snapshot &s, double dt, double t) {
        // carry the snapshot on to this very moment
        posed = s.bike;
        double ahead = clampd((t - s.stamp), 0.0, 0.02) * s.scale;
        posed.pos += s.bike.vel * ahead;
        posed.angleF += s.bike.omegaF * ahead;
        posed.angleR += s.bike.omegaR * ahead;
        posed.theta += s.bike.rpm * 2 * PI_D / 60.0 * ahead;
        clock += dt * s.scale;
        R.time = clock;
        m3 M = posed.q.matrix();

        // joints relative to the bike first (the camera may sit in the rider's head)
        skeleton k = s.dollOn ? s.doll : riderModel::pose(s.rider, machine, posed);
        v3 o = posed.pos + M * (v3{-sim.ride.machine.P.cgX, 0, -sim.ride.machine.P.cgH} - posed.shift);
        if (!s.dollOn) for (v3 &j : k) j = o + M * j;
        v3 eyes = k[HEAD];
        sf::Vector2u size = win.getSize();
        R.resize(static_cast<int>(size.x), static_cast<int>(size.y));
        R.cam.aspect = float(size.x) / float(std::max(1u, size.y));
        rig.update(R.cam, posed, eyes, s.rider.look, circuit, s.hint, s.rider.lean, s.dash.gLong, dt, s.dash.down, clock);

        // the helmet turns into the bend and stays half level
        v3 f = M.x * std::cos(s.rider.look) - M.y * std::sin(s.rider.look), up = unit(M.z * 0.42 + v3{0, 0, 0.58});
        f = unit(f - up * (dot(f, up) * 0.8));
        if (s.dollOn) { up = unit(k[HEAD] - k[NECK]); f = unit(cross(k[SHOULDER_L] - k[SHOULDER_R], up)); }
        for (int j = 0; j < JOINTS; j++) joints[j] = fv(k[j] - R.cam.eye);
        v3 leftOf = s.dollOn ? unit(k[HIP_L] - k[HIP_R]) : M.y;
        bool inHead = rig.firstPerson() && !s.dash.down;
        man.build(joints, fv(f), fv(up), fv(leftOf), inHead);

        fmat C = machine.chassis(R, posed);
        fx.update(s, C, machine.outlets(), R.cam.eye, dt * s.scale);

        // the dash, as its own little picture
        glBindFramebuffer(GL_FRAMEBUFFER, dashFbo);
        glViewport(0, 0, 640, 384);
        dash.begin();
        drawDash(dash, s.dash);
        dash.end(640, 384);
        glBindTexture(GL_TEXTURE_2D, dashTex);
        glGenerateMipmap(GL_TEXTURE_2D);

        auto scene = [&] { world.draw(R); machine.draw(R, posed, inHead); man.draw(R); };
        R.shadows(posed.pos, scene);
        R.begin();
        world.draw(R);
        fx.drawGround(R, circuit, s, showLine && !s.dash.down);
        machine.draw(R, posed, inHead);
        man.draw(R);
        R.surface.set("uWorldMask", 1.f);
        R.drawSky();
        R.particles(fx.live);
        machine.drawClear(R, posed);
        R.finish(0, static_cast<int>(size.x), static_cast<int>(size.y), dt);

        glViewport(0, 0, static_cast<GLsizei>(size.x), static_cast<GLsizei>(size.y));
        hud.begin();
        float W = float(size.x), H = float(size.y);
        if (showHud) drawHud(hud, s.dash, map, circuit, W, H, rig.firstPerson() && false);
        if (paused) hud.text(W / 2, H * 0.45f, 26, "PAUSED", {1, 1, 1, 0.9f}, 0.5f);
        else if (s.scale < 0.99) hud.text(W / 2, 40, 12, "time x " + numToStr(float(s.scale), 2), {1, 0.7f, 0.2f, 0.9f}, 0.5f);
        if (showHelp) drawHelp(hud, W, H, padConnected());
        hud.end(W, H);
    }
    static bool padConnected() { for (unsigned j = 0; j < sf::Joystick::Count; j++) if (sf::Joystick::isConnected(j)) return true; return false; }

    static void savePicture(sf::Window &win, const std::string &file) {
        sf::Vector2u z = win.getSize();
        std::vector<std::uint8_t> px(static_cast<std::size_t>(z.x) * z.y * 4);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glReadBuffer(GL_BACK);
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glReadPixels(0, 0, static_cast<GLsizei>(z.x), static_cast<GLsizei>(z.y), GL_RGBA, GL_UNSIGNED_BYTE, px.data());
        for (std::size_t k = 3; k < px.size(); k += 4) px[k] = 255;
        sf::Image im(z, px.data());
        im.flipVertically();
        if (!im.saveToFile(file)) throw std::runtime_error("cannot write " + file);
    }

    struct scriptKey { double t; int kind; sf::Keyboard::Key k; std::string name; };   // kind: +1 press, -1 release, 0 tap
    static std::vector<scriptKey> parseKeys(const std::string &text) {
        using K = sf::Keyboard::Key;
        std::vector<scriptKey> out;
        std::istringstream in(text);
        for (std::string w; in >> w;) {
            std::size_t c = w.find(':');
            if (c == std::string::npos) throw std::runtime_error("--keys: \"" + w + "\" has no time");
            scriptKey q{std::stod(w.substr(0, c)), 0, K::Unknown, w.substr(c + 1)};
            if (!q.name.empty() && (q.name[0] == '+' || q.name[0] == '-')) { q.kind = q.name[0] == '+' ? 1 : -1; q.name.erase(0, 1); }
            static const std::pair<const char *, K> NAMES[] = {{"Enter", K::Enter}, {"Space", K::Space}, {"Left", K::Left}, {"Right", K::Right}, {"Up", K::Up}, {"Down", K::Down}, {"Shift", K::LShift}, {"Back", K::Backspace}, {"Esc", K::Escape}};
            if (q.name.size() == 1 && q.name[0] >= 'A' && q.name[0] <= 'Z') q.k = static_cast<K>(static_cast<int>(K::A) + q.name[0] - 'A');
            else if (q.name.size() == 1 && q.name[0] >= '0' && q.name[0] <= '9') q.k = static_cast<K>(static_cast<int>(K::Num0) + q.name[0] - '0');
            for (auto &[n, k] : NAMES) if (q.name == n) q.k = k;
            if (q.k == K::Unknown) throw std::runtime_error("--keys: no key \"" + q.name + "\"");
            out.push_back(q);
        }
        return out;
    }

    // ride by itself for a while at a fixed 60 frames a second, then save the last frame
    int scripted(sf::Window &win, simulation &sim, const track &circuit) {
        simulation::controls c;
        session &s = sim.ride;
        s.toStart(true);
        s.demoOn = true;
        s.pilot.gears = gearMode::automatic;
        if (O.shotFrom >= 0.0) {
            double v = circuit.at(O.shotFrom + circuit.startS).vLine * O.pace * 0.9;
            int g = 1;
            while (g < 6 && s.machine.engine->rpmIn(g, v / 0.33) > 9500) g++;
            s.place(O.shotFrom + circuit.startS, circuit.at(O.shotFrom + circuit.startS).line, v, true, g);
            s.pilot.lever = 1.0;
        }
        const double dt = 1.0 / 60.0;
        int frames = std::max(1, static_cast<int>(O.shotAt * 60.0)), warm = std::min(frames, 90);
        for (int k = 0; k < frames; k++) {
            if (O.crash && k == frames - 100) { s.demoOn = false; s.machine.E.abs = 0; }
            if (O.crash && k >= frames - 100) { c.in.frontBrake = 1.0; c.in.steer = 1.0; }
            sim.run(c, k % 3 == 0 ? 34 : 33);
            if (k < frames - warm) continue;
            snapshot q = sim.latest();
            draw(win, sim, circuit, q, dt, q.stamp);
            if (k + 1 < frames) win.display();
        }
        sf::Vector2u z = win.getSize();
        savePicture(win, O.shot);
        GLenum e = glGetError();
        snapshot q = sim.latest();
        std::printf("%s: %u x %u, %.0f km/h, lean %.0f deg, gear %d, %.0f rpm%s\n", O.shot.c_str(), z.x, z.y, q.dash.speed * 3.6, q.dash.lean / DEG, q.dash.gear, q.dash.rpm, e ? " (OpenGL error)" : "");
        return e ? 1 : 0;
    }
};

}  // namespace moto
