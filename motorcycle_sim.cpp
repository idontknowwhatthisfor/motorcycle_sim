// motorcycle_sim: a Ducati Panigale V4 you can ride, on engine_simulator's V4. See README.md.
#include "app/gl.hpp"
#include "src/engsim.hpp"
#include "app/app.hpp"
#include "src/tests.hpp"

using namespace moto;

int main(int argc, char **argv) {
    appOptions o;
    std::string test;
    if (const char *e = std::getenv("ENGINE_SIM")) o.engineRoot = e;
    try {
        for (int k = 1; k < argc; k++) {
            std::string a = argv[k];
            auto next = [&]() -> std::string { if (k + 1 >= argc) throw std::runtime_error("missing value for " + a); return argv[++k]; };
            if (a == "--tuned") o.tuned = true;
            else if (a == "--mute") o.sound = false;
            else if (a == "--demo") o.demo = true;
            else if (a == "--fullscreen") o.full = true;
            else if (a == "--size") { std::string s = next(); if (std::sscanf(s.c_str(), "%dx%d", &o.width, &o.height) != 2) throw std::runtime_error("--size takes WxH"); }
            else if (a == "--camera") o.camera = std::stoi(next());
            else if (a == "--light") o.light = std::stoi(next());
            else if (a == "--xray") o.xray = true;
            else if (a == "--nohud") o.hud = false;
            else if (a == "--noline") o.line = false;
            else if (a == "--help-page") o.help = true;
            else if (a == "--pace") o.pace = std::stod(next());
            else if (a == "--screenshot") o.shot = next();
            else if (a == "--at") o.shotAt = std::stod(next());
            else if (a == "--from") o.shotFrom = std::stod(next());
            else if (a == "--crash") o.crash = true;
            else if (a == "--test") test = next();
            else if (a == "--keys") o.keys = next();
            else if (a == "--bench") o.bench = std::stod(next());
            else if (a == "--orbit") { std::string s = next(); if (std::sscanf(s.c_str(), "%lf,%lf,%lf", &o.orbitYaw, &o.orbitPitch, &o.orbitDist) != 3) throw std::runtime_error("--orbit takes yaw,pitch,distance"); }
            else if (a == "--engine-sim") o.engineRoot = next();
            else if (a == "--help" || a == "-h") {
                std::puts("motorcycle_sim [--demo] [--camera 0..5] [--light 0..2] [--size WxH] [--fullscreen] [--tuned] [--mute] [--xray]\n"
                          "               [--pace 0..1] [--engine-sim dir]\n"
                          "motorcycle_sim --test all|rest|launch|wheelie|braking|cornering|electronics|keys|lap|numerics\n"
                          "motorcycle_sim --screenshot out.png [--from m] [--at s] [--orbit yaw,pitch,dist] [--nohud] [--noline] [--crash]\n"
                          "motorcycle_sim --bench seconds [--demo] [--keys \"0.5:+Enter 2:-Enter 2.5:E 3:+W\"]\n"
                          "F1 in the window lists the keys.");
                return 0;
            }
            else throw std::runtime_error("unknown option " + a + " (--help lists them)");
        }
        if (!test.empty()) return testBench(o.engineRoot, o.tuned).run(test);
        return app(o).run();
    } catch (const std::exception &e) {
        std::fprintf(stderr, "motorcycle_sim: %s\n", e.what());
        return 1;
    }
}
