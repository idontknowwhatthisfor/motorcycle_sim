// what the bike rides on: a height, a normal and a surface anywhere on the map. The circuit
// (src/track.hpp) is one; the tests use a flat plane.
#pragma once
#include "math3.hpp"

namespace moto {

enum class surface { asphalt, kerb, runoff, gravel, grass };

struct surfaceProps {
    double grip;      // times the tyre's dry friction
    double drag;      // extra resistance, share of the load (a wheel ploughing)
    double rough;     // m, height of the bumps
    double pitch;     // m between them
    const char *name;
};
inline const surfaceProps &propsOf(surface s) {
    static const surfaceProps P[] = {
        {1.00, 0.000, 0.0007, 1.1, "asphalt"},
        {0.94, 0.000, 0.0050, 0.55, "kerb"},
        {0.97, 0.000, 0.0010, 0.9, "run-off"},
        {0.45, 0.170, 0.0060, 1.6, "gravel"},
        {0.36, 0.045, 0.0070, 3.4, "grass"},
    };
    return P[static_cast<int>(s)];
}

struct groundHit {
    double z = 0.0;
    v3 n{0, 0, 1};
    surface surf = surface::asphalt;
    double s = 0.0, lat = 0.0;       // along the track's centreline, and to its right (m)
    double wall = 1e9;               // m left to the barrier on this side
    v3 wallN{0, 0, 0};               // pointing back to the track
};

struct groundModel {
    virtual ~groundModel() = default;
    // hint: the last segment found, kept by the caller for a fast search
    virtual groundHit at(double x, double y, int &hint) const = 0;
};

// an endless plane, optionally sloping up along x
struct flatGround final : groundModel {
    double slope = 0.0;
    surface surf = surface::asphalt;
    groundHit at(double x, double, int &) const override {
        groundHit g;
        g.z = slope * x;
        g.n = unit({-slope, 0.0, 1.0});
        g.surf = surf;
        g.s = x;
        return g;
    }
};

// the small bumps every surface has, the same wherever you come back to them
inline double roughness(surface s, double x, double y) {
    const surfaceProps &p = propsOf(s);
    double k = 2.0 * PI_D / p.pitch;
    if (s == surface::kerb) return p.rough * std::sin(k * (x + 0.37 * y)) * std::cos(0.31 * k * (y - 0.2 * x));
    return p.rough * (0.6 * std::sin(k * x + 1.7 * std::sin(0.23 * k * y)) + 0.4 * std::sin(0.61 * k * (y + 0.7 * x) + 0.9));
}

}  // namespace moto
