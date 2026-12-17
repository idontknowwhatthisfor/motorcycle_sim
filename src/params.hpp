// every number the motorcycle has. Ducati Panigale V4 (2018-2024) with an 80 kg rider; what Ducati
// publishes is marked (pub), the rest (est) is estimated: from the geometry, from what is usual in the
// motorcycle dynamics literature, or set so that the tests (src/tests.hpp) come out right. The engine, gearbox, chain and clutch are engine_simulator's own (its
// engines/ducati_v4/ducati_v4.hpp), so none of their numbers appear here.
#pragma once
#include "math3.hpp"

namespace moto {

struct tyreParams {
    double radius = 0.300;        // m, outer radius, unloaded
    double crown = 0.062;         // m, radius of the round cross-section: the contact walks over it as the bike leans
    double halfWidth = 0.060;     // m, for drawing and the edge of the tread
    double kz = 180e3, cz = 350;  // N/m, N s/m: vertical stiffness and damping
    double mu = 1.32;             // peak friction at the reference load, warm, dry asphalt
    double load0 = 1400.0;        // N, reference load
    double loadSens = 0.06;       // friction lost per +100 % load
    double kAlpha = 21.0;         // cornering stiffness per N of load, 1/rad
    double kGamma = 0.95;         // camber stiffness per N of load, 1/rad: what carries a leaned bike
    double kKappa = 27.0;         // longitudinal slip stiffness per N of load
    double shape = 1.45;          // the curve past its peak: sin(C atan(s / C))
    double relaxLat = 0.16, relaxLong = 0.09;  // m, relaxation lengths
    double trail = 0.024;         // m, pneumatic trail at small slip
    double twist = 0.010;         // m, camber (twisting) moment per N of load per rad
    double crr = 0.014;           // rolling resistance
    double heatCap = 5200.0;      // J/K, the tread that heats up
};

struct bikeParams {
    // masses and geometry. The design frame has its origin on the ground under the rear axle at rest,
    // x forward, z up.
    double mass = 278.0;          // kg: 198 wet (pub) + 80 rider, as engine_simulator's drivetrain has it
    double riderMass = 80.0;
    double wheelbase = 1.469;     // m (pub)
    double rake = 24.5 * DEG;     // (pub)
    double trail = 0.100;         // m (pub)
    double cgX = 0.728;           // m ahead of the rear contact: 50 % on the front with a rider (est; 53.5 % without)
    double cgH = 0.635;           // m above the ground (est)
    double Ixx = 21.0, Iyy = 43.0, Izz = 33.0;  // kg m^2 about the CG, bike and rider (est)

    // wheels
    tyreParams front, rear;
    double spinF = 0.50, spinR = 0.75;        // kg m^2: forged wheel, tyre, discs; rear with sprocket (est)
    double unsprungF = 14.5, unsprungR = 17.5;  // kg (est)

    // steering
    double steerInertia = 0.62;   // kg m^2 about the steering axis: wheel, fork, bars, the rider's arms (est)
    double steerDamp = 4.5, steerDampV = 0.16;  // N m s/rad: the Ohlins damper, firmer with speed (N m s/rad per m/s)
    double steerStop = 27.0 * DEG;

    // suspension: + travel is compression, 0 at rest with the rider on
    double forkK = 21e3, forkK3 = 1.15e6;       // N/m, N/m^3 (two 10 N/mm springs plus the trapped air)
    double forkComp = 1050.0, forkReb = 1750.0; // N s/m
    double forkSag = 0.034, forkTravel = 0.120; // m (travel pub)
    double shockK = 25e3, shockK3 = 1.1e6;      // at the wheel
    double shockComp = 1150.0, shockReb = 2000.0;
    double shockSag = 0.032, shockTravel = 0.130;  // (travel pub)
    double antiSquat = 0.46;      // tan of the squat line under power (load transfer needs cgH / wheelbase = 0.43)
    double antiLift = 0.30;       // the same for the rear brake, whose caliper sits on the swingarm
    double swingPivotX = 0.600, swingPivotZ = 0.400;  // m, design frame

    // brakes
    double frontTorque = 1150.0;  // N m at full lever: two 330 mm discs, Stylema calipers (est)
    double rearTorque = 330.0;    // N m: one 245 mm disc (est)
    double brakeRise = 9.0;       // full lever travels per s the hydraulics follow

    // air
    double airDensity = 1.2;
    double cdaTuck = 0.355, cdaUp = 0.46;       // m^2, tucked and sitting up (est)
    double claFront = 0.075;                    // m^2, the winglets: ~26 kg at 270 km/h, on the front (est)
    double cya = 0.65;                          // m^2 / rad, side force
    double cpH = 0.66;                          // m, where the drag acts

    // the rider
    double hangOff = 0.060;       // m the whole CG moves inboard with the rider hung off at full lean
    double maxLean = 55.0 * DEG;  // where the pegs start to touch

    double crankInertia = 0.030;  // kg m^2, turning backwards (pub: counter-rotating crank)

    bikeParams() {
        front.mu = 1.36;
        rear.radius = 0.332;      // 200/60 ZR17 (pub): 0.336 m new, a little less worn and spun up
        rear.crown = 0.098;
        rear.halfWidth = 0.100;
        rear.kz = 190e3;
        rear.mu = 1.36;
        rear.kAlpha = 23.0;
        rear.kGamma = 0.98;
        rear.kKappa = 29.0;
        rear.relaxLat = 0.19;
        rear.heatCap = 7200.0;
    }

    double frontLoad() const { return mass * GRAV * cgX / wheelbase; }
    double rearLoad() const { return mass * GRAV - frontLoad(); }
};

// the ride-by-wire electronics' settings, as on the bike's dash. 0 is off, higher steps in sooner
struct electronics {
    int tc = 4;        // traction control 0..8
    int wheelie = 4;   // wheelie control 0..8
    int abs = 2;       // 0 off, 1 track (front only, lets the rear lift), 2 road (cornering ABS, keeps the rear down)
    int engineBrake = 1;  // 0 full engine braking, 1..3 the ECU holds the throttle open a crack to ease it
};

}  // namespace moto
