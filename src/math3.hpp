// double-precision vectors, quaternions and matrices for the physics.
//
// World axes: x east, y north, z up (right-handed, metres). Body axes: x forward, y left, z up.
// "Right-positive" quantities (lean, steer, curvature, the rider's input) are named as such where they
// are used: a positive rotation about body x raises the left side, so it leans the bike to the right.
#pragma once
#include <algorithm>
#include <cmath>

namespace moto {

const double PI_D = 3.14159265358979323846;
const double DEG = PI_D / 180.0;
const double GRAV = 9.81;

inline double sq(double x) { return x * x; }
inline double clampd(double x, double a, double b) { return x < a ? a : x > b ? b : x; }
inline double lerpd(double a, double b, double t) { return a + (b - a) * t; }
inline double smooth01(double x) { x = clampd(x, 0.0, 1.0); return x * x * (3.0 - 2.0 * x); }
inline double signd(double x) { return x < 0.0 ? -1.0 : 1.0; }
// move x toward target by at most step
inline double approach(double x, double target, double step) { return x + clampd(target - x, -step, step); }
// first-order lag coefficient for a step dt and time constant tau
inline double lag(double dt, double tau) { return 1.0 - std::exp(-dt / tau); }

struct v3 {
    double x = 0.0, y = 0.0, z = 0.0;
    v3 &operator+=(const v3 &b) { x += b.x; y += b.y; z += b.z; return *this; }
    v3 &operator-=(const v3 &b) { x -= b.x; y -= b.y; z -= b.z; return *this; }
    v3 &operator*=(double s) { x *= s; y *= s; z *= s; return *this; }
};
inline v3 operator+(v3 a, const v3 &b) { return a += b; }
inline v3 operator-(v3 a, const v3 &b) { return a -= b; }
inline v3 operator-(const v3 &a) { return {-a.x, -a.y, -a.z}; }
inline v3 operator*(v3 a, double s) { return a *= s; }
inline v3 operator*(double s, v3 a) { return a *= s; }
inline double dot(const v3 &a, const v3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline v3 cross(const v3 &a, const v3 &b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double norm(const v3 &a) { return std::sqrt(dot(a, a)); }
inline v3 unit(const v3 &a) { double n = norm(a); return n > 1e-12 ? a * (1.0 / n) : v3{1.0, 0.0, 0.0}; }
inline v3 lerp3(const v3 &a, const v3 &b, double t) { return a + (b - a) * t; }
inline bool finite3(const v3 &a) { return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z); }

// a rotation matrix by its columns: the body's axes in the world
struct m3 {
    v3 x{1, 0, 0}, y{0, 1, 0}, z{0, 0, 1};
    v3 operator*(const v3 &a) const { return x * a.x + y * a.y + z * a.z; }        // body -> world
    v3 inv(const v3 &a) const { return {dot(x, a), dot(y, a), dot(z, a)}; }         // world -> body
};

struct quat {
    double w = 1.0, x = 0.0, y = 0.0, z = 0.0;
    static quat axisAngle(const v3 &axis, double a) {
        double s = std::sin(0.5 * a);
        return {std::cos(0.5 * a), axis.x * s, axis.y * s, axis.z * s};
    }
    quat operator*(const quat &b) const {
        return {w * b.w - x * b.x - y * b.y - z * b.z, w * b.x + x * b.w + y * b.z - z * b.y,
                w * b.y - x * b.z + y * b.w + z * b.x, w * b.z + x * b.y - y * b.x + z * b.w};
    }
    void normalize() {
        double n = 1.0 / std::sqrt(w * w + x * x + y * y + z * z);
        w *= n; x *= n; y *= n; z *= n;
    }
    m3 matrix() const {
        m3 r;
        r.x = {1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)};
        r.y = {2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)};
        r.z = {2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)};
        return r;
    }
    // turn by the world-frame angular velocity w for dt
    void integrate(const v3 &om, double dt) {
        double a = norm(om) * dt;
        if (a < 1e-12) return;
        *this = axisAngle(unit(om), a) * *this;
        normalize();
    }
};
inline quat nlerp(const quat &a, quat b, double t) {
    if (a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z < 0.0) b = {-b.w, -b.x, -b.y, -b.z};
    quat r{lerpd(a.w, b.w, t), lerpd(a.x, b.x, t), lerpd(a.y, b.y, t), lerpd(a.z, b.z, t)};
    r.normalize();
    return r;
}
// a turned about the unit axis by angle (right-hand rule)
inline v3 rotateAbout(const v3 &a, const v3 &axis, double angle) {
    double c = std::cos(angle), s = std::sin(angle);
    return a * c + cross(axis, a) * s + axis * (dot(axis, a) * (1.0 - c));
}

}  // namespace moto
