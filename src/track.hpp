// the circuit: a 5.4 km road course through hills, its surfaces (asphalt, kerbs, run-off, gravel,
// grass), barriers, the land around it and its racing line. The physics and the drawn world both read
// the heights from here, so what you see is what the tyres are on.
#pragma once
#include "ground.hpp"
#include <cstdint>
#include <vector>

namespace moto {

struct trackSample {
    double x = 0, y = 0, z = 0;     // centreline
    double tx = 1, ty = 0;          // direction
    double s = 0;                   // m from the first sample
    double k = 0;                   // curvature, 1/m, + turning right
    double grade = 0;               // rise per metre
    double bank = 0;                // cross slope: the right side is lower by this per metre
    double half = 6.5;              // m, centreline to the road's edge
    double wallL = 20, wallR = 20;  // m, centreline to the barriers
    bool kerbL = false, kerbR = false;
    double gravelL = 0, gravelR = 0;  // 0..1: gravel trap on this side
    double line = 0;                // m to the right: the racing line
    double lineK = 0;               // its curvature
    double vLine = 80;              // m/s, a fast rider's speed here
};

struct corner {
    double s0, s1, apex;
    double radius;
    bool right;
    const char *name;
};

class track final : public groundModel {
public:
    static constexpr double KERB = 1.15;          // m wide
    static constexpr double CELL = 16.0;          // m, the land's height grid
    std::vector<trackSample> samples;             // about a metre apart
    std::vector<corner> corners;
    double length = 0.0, step = 1.0;
    double startS = 540.0;                        // the start / finish line
    double x0 = 0, y0 = 0, x1 = 0, y1 = 0;        // bounds of the land

    track() {
        layout();
        edges();
        land();
        racingLine();
    }

    const trackSample &sample(int i) const { int n = static_cast<int>(samples.size()); return samples[((i % n) + n) % n]; }
    // the centreline at distance s
    trackSample at(double s) const {
        double f = wrap(s) / step;
        int i = static_cast<int>(f);
        double t = f - i;
        const trackSample &a = sample(i), &b = sample(i + 1);
        trackSample r = t < 0.5 ? a : b;
        auto L = [&](double trackSample::*m) { r.*m = lerpd(a.*m, b.*m, t); };
        for (auto m : {&trackSample::x, &trackSample::y, &trackSample::z, &trackSample::tx, &trackSample::ty, &trackSample::k, &trackSample::grade,
                       &trackSample::bank, &trackSample::half, &trackSample::wallL, &trackSample::wallR, &trackSample::line, &trackSample::lineK,
                       &trackSample::vLine, &trackSample::gravelL, &trackSample::gravelR})
            L(m);
        double n = std::hypot(r.tx, r.ty);
        r.tx /= n;
        r.ty /= n;
        r.s = wrap(s);
        return r;
    }
    double wrap(double s) const { s = std::fmod(s, length); return s < 0 ? s + length : s; }
    // m ridden past the start line, 0 .. length
    double lapDistance(double s) const { return wrap(s - startS); }
    // a point of the road's surface, lat to the right
    v3 point(double s, double lat) const {
        trackSample a = at(s);
        double x = a.x + a.ty * lat, y = a.y - a.tx * lat;
        int h = static_cast<int>(a.s / step);
        return {x, y, height(x, y, h)};
    }

    // ---- the ground -----------------------------------------------------------------------------
    struct place { int i; double s, lat; };
    place locate(double x, double y, int hint) const {
        const int n = static_cast<int>(samples.size());
        auto d2 = [&](int i) { const trackSample &a = samples[((i % n) + n) % n]; return sq(a.x - x) + sq(a.y - y); };
        int best = hint;
        double bd = 1e18;
        if (hint >= 0) {
            best = ((hint % n) + n) % n;
            bd = d2(best);
            for (int stride : {16, 4, 1})
                for (int guard = 0; guard < 40; guard++) {
                    double a = d2(best + stride), b = d2(best - stride);
                    if (a < bd && a <= b) { best += stride; bd = a; }
                    else if (b < bd) { best -= stride; bd = b; }
                    else break;
                }
        }
        if (hint < 0 || bd > sq(70.0)) {
            int gx = std::clamp(static_cast<int>((x - x0) / CELL), 0, gw - 1), gy = std::clamp(static_cast<int>((y - y0) / CELL), 0, gh - 1);
            int c = nearest[static_cast<std::size_t>(gy) * gw + gx];
            best = c;
            bd = d2(c);
            for (int k = -20; k <= 20; k++)
                if (double v = d2(c + k); v < bd) { bd = v; best = c + k; }
        }
        best = ((best % n) + n) % n;
        const trackSample &a = samples[best];
        double dx = x - a.x, dy = y - a.y;
        return {best, a.s + dx * a.tx + dy * a.ty, dx * a.ty - dy * a.tx};
    }
    double height(double x, double y, int &hint) const {
        place p = locate(x, y, hint);
        hint = p.i;
        return heightAt(p, x, y);
    }
    groundHit at(double x, double y, int &hint) const override {
        place p = locate(x, y, hint);
        hint = p.i;
        const trackSample &a = samples[p.i];
        groundHit g;
        g.s = wrap(p.s);
        g.lat = p.lat;
        g.z = heightAt(p, x, y);
        // the normal from the surface's own slopes
        const double e = 0.12;
        auto h = [&](double X, double Y) { place q = p; double dx = X - a.x, dy = Y - a.y; q.s = a.s + dx * a.tx + dy * a.ty; q.lat = dx * a.ty - dy * a.tx; return heightAt(q, X, Y); };
        g.n = unit({-(h(x + e, y) - h(x - e, y)) / (2 * e), -(h(x, y + e) - h(x, y - e)) / (2 * e), 1.0});
        g.surf = surfaceOf(a, p.lat);
        double wl = a.wallL + p.lat, wr = a.wallR - p.lat;
        g.wall = std::min(wl, wr);
        g.wallN = wl < wr ? v3{a.ty, -a.tx, 0.0} : v3{-a.ty, a.tx, 0.0};
        return g;
    }
    static surface surfaceOf(const trackSample &a, double lat) {
        double over = std::fabs(lat) - a.half;
        if (over <= 0.0) return surface::asphalt;
        bool kerb = lat > 0 ? a.kerbR : a.kerbL;
        double trap = lat > 0 ? a.gravelR : a.gravelL, wall = (lat > 0 ? a.wallR : a.wallL) - std::fabs(lat);
        if (kerb && over < KERB) return surface::kerb;
        if (trap > 0.5) {
            if (over < 4.0) return surface::runoff;
            if (wall > 3.5) return surface::gravel;
        }
        return surface::grass;
    }

    // the land away from the road, without it (smooth, from the grid)
    double landHeight(double x, double y) const {
        double fx = (x - x0) / CELL - 0.5, fy = (y - y0) / CELL - 0.5;
        int ix = static_cast<int>(std::floor(fx)), iy = static_cast<int>(std::floor(fy));
        double tx = fx - ix, ty = fy - iy, wx[4], wy[4], r = 0.0;
        spline(tx, wx);
        spline(ty, wy);
        for (int j = 0; j < 4; j++)
            for (int i = 0; i < 4; i++) {
                int gx = std::clamp(ix + i - 1, 0, gw - 1), gy = std::clamp(iy + j - 1, 0, gh - 1);
                r += wx[i] * wy[j] * grid[static_cast<std::size_t>(gy) * gw + gx];
            }
        return r;
    }

private:
    int gw = 0, gh = 0;
    std::vector<double> grid;     // the land's height
    std::vector<int> nearest;     // the nearest sample to each cell's middle

    static void spline(double t, double *w) {
        double u = 1.0 - t;
        w[0] = u * u * u / 6.0;
        w[1] = (3.0 * t * t * t - 6.0 * t * t + 4.0) / 6.0;
        w[2] = (3.0 * u * u * u - 6.0 * u * u + 4.0) / 6.0;
        w[3] = t * t * t / 6.0;
    }

    double heightAt(const place &p, double x, double y) const {
        const trackSample &a = samples[p.i];
        double along = p.s - a.s, over = std::fabs(p.lat) - a.half;
        double latC = clampd(p.lat, -a.half - 6.0, a.half + 6.0);
        double road = a.z + a.grade * along - a.bank * latC;
        if (over <= 0.0) return road;
        bool kerb = p.lat > 0 ? a.kerbR : a.kerbL;
        if (kerb && over < KERB) road += 0.035 * smooth01(over / (0.55 * KERB));
        else road -= 0.015 * smooth01((over - (kerb ? KERB : 0.0)) / 0.6);   // the verge sits a touch lower
        if (over < 3.0) return road;
        return lerpd(road, landHeight(x, y), smooth01((over - 3.0) / 30.0));
    }

    static v3 catmull(const v3 &p0, const v3 &p1, const v3 &p2, const v3 &p3, double t) {  // centripetal
        auto d = [](const v3 &a, const v3 &b) { return std::sqrt(std::max(1e-6, std::hypot(a.x - b.x, a.y - b.y))); };
        double t1 = d(p0, p1), t2 = t1 + d(p1, p2), t3 = t2 + d(p2, p3), u = t1 + (t2 - t1) * t;
        auto L = [&](const v3 &a, const v3 &b, double ta, double tb) { return a * ((tb - u) / (tb - ta)) + b * ((u - ta) / (tb - ta)); };
        v3 a1 = L(p0, p1, 0, t1), a2 = L(p1, p2, t1, t2), a3 = L(p2, p3, t2, t3);
        return L(L(a1, a2, 0, t2), L(a2, a3, t1, t3), t1, t2);
    }
    static std::vector<v3> resample(std::vector<v3> p, double want, double &len, double &ds) {
        p.push_back(p[0]);
        std::vector<double> s{0.0};
        for (std::size_t i = 1; i < p.size(); i++) s.push_back(s.back() + std::hypot(p[i].x - p[i - 1].x, p[i].y - p[i - 1].y));
        len = s.back();
        int n = static_cast<int>(std::lround(len / want));
        ds = len / n;
        std::vector<v3> out;
        std::size_t j = 0;
        for (int i = 0; i < n; i++) {
            double at = len * i / n;
            while (s[j + 1] < at) j++;
            out.push_back(lerp3(p[j], p[j + 1], (at - s[j]) / std::max(1e-9, s[j + 1] - s[j])));
        }
        return out;
    }

    void layout() {
        static const double P[][3] = {
            {-480, 0, 0}, {-250, 0, .5}, {0, 0, 1}, {250, 0, 1.5}, {480, 0, 1}, {585, -12, 0}, {640, -65, -1.5}, {640, -150, -5}, {655, -235, -9},
            {730, -290, -11}, {830, -315, -11.5}, {905, -365, -11}, {915, -445, -9.5}, {850, -500, -8}, {740, -500, -5}, {560, -470, 0}, {360, -445, 6},
            {170, -440, 11}, {60, -465, 14}, {15, -530, 15}, {60, -595, 15.5}, {160, -615, 17}, {300, -620, 20}, {410, -655, 21}, {455, -730, 20},
            {420, -815, 17.5}, {320, -865, 14}, {160, -875, 9}, {-40, -865, 3}, {-240, -850, -2}, {-390, -845, -4}, {-470, -805, -4.5}, {-515, -725, -4},
            {-590, -665, -3}, {-690, -620, -1}, {-745, -540, 2}, {-735, -440, 5}, {-690, -350, 7}, {-695, -255, 7}, {-745, -165, 5}, {-750, -75, 3},
            {-695, -14, 1}, {-600, 0, 0}};
        const int n = sizeof P / sizeof P[0];
        auto at = [&](int i) { const double *q = P[((i % n) + n) % n]; return v3{q[0], q[1], 1.5 * q[2]}; };
        std::vector<v3> p;
        for (int i = 0; i < n; i++)
            for (int k = 0; k < 60; k++) p.push_back(catmull(at(i - 1), at(i), at(i + 1), at(i + 2), k / 60.0));
        double len, ds;
        p = resample(p, 2.0, len, ds);
        auto smooth = [](std::vector<v3> &q, int times, bool z) {
            const std::size_t m = q.size();
            for (int it = 0; it < times; it++) {
                std::vector<v3> r = q;
                for (std::size_t i = 0; i < m; i++) {
                    const v3 &a = q[(i + m - 1) % m], &b = q[i], &c = q[(i + 1) % m];
                    if (z) r[i].z = 0.25 * (a.z + 2 * b.z + c.z);
                    else r[i] = (a + b * 2.0 + c) * 0.25;
                }
                q.swap(r);
            }
        };
        smooth(p, 60, false);
        smooth(p, 400, true);
        p = resample(p, 1.0, length, step);
        smooth(p, 12, false);
        const int m = static_cast<int>(p.size());
        samples.resize(m);
        auto q = [&](int i) -> const v3 & { return p[((i % m) + m) % m]; };
        for (int i = 0; i < m; i++) {
            trackSample &t = samples[i];
            t.x = q(i).x; t.y = q(i).y; t.z = q(i).z;
            t.s = i * step;
            v3 d = q(i + 1) - q(i - 1);
            double l = std::hypot(d.x, d.y);
            t.tx = d.x / l; t.ty = d.y / l;
            t.grade = d.z / l;
        }
        for (int i = 0; i < m; i++) {  // curvature over a few metres
            const trackSample &a = sample(i - 4), &b = sample(i + 4);
            samples[i].k = -std::asin(clampd(a.tx * b.ty - a.ty * b.tx, -1, 1)) / (8 * step);
        }
        blur([](trackSample &t) -> double & { return t.k; }, 5, 3);
        for (trackSample &t : samples) t.bank = clampd(t.k * 4.2, -0.065, 0.065);
        blur([](trackSample &t) -> double & { return t.bank; }, 18, 3);
        for (trackSample &t : samples) t.half = 6.4 + 1.1 * smooth01(1.0 - std::fabs(t.k) * 400.0) * (t.s > 150 && t.s < 950 ? 1.0 : 0.0);
        blur([](trackSample &t) -> double & { return t.half; }, 25, 2);
    }
    // a moving average round the lap, 2 r + 1 samples wide, a few times
    template <class F> void blur(F field, int r, int times) {
        const int m = static_cast<int>(samples.size());
        std::vector<double> v(m);
        for (int it = 0; it < times; it++) {
            double sum = 0.0;
            for (int k = -r; k <= r; k++) sum += field(samples[((k % m) + m) % m]);
            for (int i = 0; i < m; i++) {
                v[i] = sum / (2 * r + 1);
                sum += field(samples[(i + r + 1) % m]) - field(samples[((i - r) % m + m) % m]);
            }
            for (int i = 0; i < m; i++) field(samples[i]) = v[i];
        }
    }

    // corners, kerbs, gravel traps and barriers
    void edges() {
        static const char *NAMES[] = {"Prima", "Scollina", "Conca", "Volta", "Tornante", "Cresta", "Vallone", "Variante", "Bosco", "Esse", "Lago", "Rettilineo"};
        const int m = static_cast<int>(samples.size());
        const double K0 = 1.0 / 190.0;
        for (int i = 0; i < m;) {
            if (std::fabs(samples[i].k) < K0) { i++; continue; }
            int j = i;
            bool right = samples[i].k > 0;
            double best = 0.0, turn = 0.0;
            int apex = i;
            for (; j < m && std::fabs(samples[j].k) >= K0 && (samples[j].k > 0) == right; j++) {
                turn += std::fabs(samples[j].k) * step;
                if (std::fabs(samples[j].k) > best) { best = std::fabs(samples[j].k); apex = j; }
            }
            if (turn > 12.0 * DEG)
                corners.push_back({samples[i].s, samples[j - 1].s, samples[apex].s, 1.0 / best, right, NAMES[corners.size() % 12]});
            i = j;
        }
        for (trackSample &t : samples) t.wallL = t.wallR = t.half + 13.0;
        for (const corner &c : corners) {
            double len = c.s1 - c.s0;
            auto mark = [&](double a, double b, bool rightSide) {
                for (double s = a; s < b; s += step) {
                    trackSample &t = samples[static_cast<int>(wrap(s) / step) % m];
                    (rightSide ? t.kerbR : t.kerbL) = true;
                }
            };
            mark(c.s0 + 0.12 * len, c.s1 - 0.05 * len, c.right);          // the inside, round the apex
            mark(c.s1 - 0.20 * len - 5.0, c.s1 + 28.0, !c.right);         // the outside, on the way out
            mark(c.s0 - 22.0, c.s0 + 6.0, !c.right);                      // ... and a short one on the way in
            double room = clampd(1500.0 / c.radius, 8.0, 27.0);
            for (double s = c.s0 - 45.0; s < c.s1 + 50.0; s += step) {     // run-off on the outside
                trackSample &t = samples[static_cast<int>(wrap(s) / step) % m];
                double w = smooth01((s - c.s0 + 45.0) / 35.0) * smooth01((c.s1 + 50.0 - s) / 45.0);
                double &wall = c.right ? t.wallL : t.wallR;
                wall = std::max(wall, t.half + 13.0 + room * w);
                if (c.radius < 130.0 && s > c.s0 - 25.0 && s < c.s1 + 30.0) (c.right ? t.gravelL : t.gravelR) = 1.0;
            }
        }
        blur([](trackSample &t) -> double & { return t.wallL; }, 14, 2);
        blur([](trackSample &t) -> double & { return t.wallR; }, 14, 2);
    }

    static double hash(int x, int y) {
        std::uint32_t h = static_cast<std::uint32_t>(x) * 374761393u + static_cast<std::uint32_t>(y) * 668265263u;
        h = (h ^ (h >> 13)) * 1274126177u;
        return ((h ^ (h >> 16)) & 0xffffffu) / 16777215.0;
    }
    static double noise(double x, double y) {
        int ix = static_cast<int>(std::floor(x)), iy = static_cast<int>(std::floor(y));
        double tx = smooth01(x - ix), ty = smooth01(y - iy);
        return lerpd(lerpd(hash(ix, iy), hash(ix + 1, iy), tx), lerpd(hash(ix, iy + 1), hash(ix + 1, iy + 1), tx), ty) * 2.0 - 1.0;
    }

    // the land: the road's own heights carried outward, with hills rising away from it
    void land() {
        x0 = -2600; y0 = -2700; x1 = 2700; y1 = 1900;
        gw = static_cast<int>((x1 - x0) / CELL);
        gh = static_cast<int>((y1 - y0) / CELL);
        grid.assign(static_cast<std::size_t>(gw) * gh, 0.0);
        nearest.assign(grid.size(), 0);
        const int m = static_cast<int>(samples.size()), every = 16;
        for (int gy = 0; gy < gh; gy++)
            for (int gx = 0; gx < gw; gx++) {
                double x = x0 + (gx + 0.5) * CELL, y = y0 + (gy + 0.5) * CELL, wsum = 0.0, zsum = 0.0, bd = 1e18;
                int bi = 0;
                for (int i = 0; i < m; i += every) {
                    const trackSample &a = samples[i];
                    double d2 = sq(a.x - x) + sq(a.y - y), w = 1.0 / (d2 * std::sqrt(d2) + 400.0);
                    wsum += w;
                    zsum += w * a.z;
                    if (d2 < bd) { bd = d2; bi = i; }
                }
                std::size_t c = static_cast<std::size_t>(gy) * gw + gx;
                nearest[c] = bi;
                double d = std::sqrt(bd), far = smooth01((d - 30.0) / 260.0), away = smooth01((d - 250.0) / 1400.0);
                double n = 0.6 * noise(x / 310.0 + 7.3, y / 310.0 - 2.1) + 0.28 * noise(x / 130.0, y / 130.0 + 9.7) + 0.12 * noise(x / 55.0 + 3.3, y / 55.0);
                double big = 0.5 + 0.5 * noise(x / 900.0 + 1.7, y / 900.0 + 4.2);
                grid[c] = zsum / wsum + far * n * 13.0 + away * (30.0 + 150.0 * big + 40.0 * n);
            }
    }

    // a fast rider's line: the path of least bending between the kerbs, then the speed the tyres, the
    // brakes and the engine allow along it
    void racingLine() {
        const int every = 6, n = static_cast<int>(samples.size()) / every;
        std::vector<double> e(n, 0.0);
        auto S = [&](int i) -> const trackSample & { return samples[static_cast<std::size_t>(((i % n) + n) % n) * every]; };
        auto X = [&](int i) { i = ((i % n) + n) % n; const trackSample &a = S(i); return v3{a.x + a.ty * e[i], a.y - a.tx * e[i], 0.0}; };
        for (int it = 0; it < 6000; it++)
            for (int i = it & 1; i < n; i += 2) {
                // move each point to where the curve through its neighbours bends least
                v3 want = (X(i - 1) + X(i + 1)) * (4.0 / 6.0) - (X(i - 2) + X(i + 2)) * (1.0 / 6.0);
                const trackSample &a = S(i);
                double to = (want.x - a.x) * a.ty - (want.y - a.y) * a.tx, lim = a.half - 1.1;
                e[i] = clampd(e[i] + 1.3 * (to - e[i]), -lim, lim);
            }
        const int m = static_cast<int>(samples.size());
        for (int i = 0; i < m; i++) {
            double f = static_cast<double>(i) / every;
            int k = static_cast<int>(f);
            double w[4];
            spline(f - k, w);
            samples[i].line = 0.0;
            for (int j = 0; j < 4; j++) samples[i].line += w[j] * e[(((k + j - 1) % n) + n) % n];
        }
        auto P = [&](int i) { const trackSample &a = sample(i); return v3{a.x + a.ty * a.line, a.y - a.tx * a.line, 0.0}; };
        for (int i = 0; i < m; i++) {
            v3 a = P(i) - P(i - 5), b = P(i + 5) - P(i);
            double la = norm(a), lb = norm(b);
            samples[i].lineK = -std::asin(clampd((a.x * b.y - a.y * b.x) / (la * lb), -1, 1)) / (0.5 * (la + lb));
        }
        blur([](trackSample &t) -> double & { return t.lineK; }, 4, 2);
        const double LAT = 1.02 * GRAV, BRAKE = 0.88 * GRAV;
        for (trackSample &t : samples) {
            double lat = LAT * (1.0 + t.bank * signd(t.lineK) * 0.9);
            t.vLine = std::min(84.0, std::sqrt(lat / std::max(std::fabs(t.lineK), 1e-5)));
        }
        // a bike has to be picked up and laid down again between bends: the lean changes no faster than
        // the rider can roll it
        for (int i = 0; i < m; i++) {
            double dk = std::fabs(sample(i + 12).lineK - sample(i - 12).lineK) / (24.0 * step);
            double &v = samples[i].vLine;
            for (int k = 0; k < 6; k++) {
                double lean2 = sq(v * v * samples[i].lineK / GRAV), rate = lerpd(0.95, 0.60, clampd((v - 25.0) / 50.0, 0.0, 1.0));
                v = std::min(v, std::cbrt(rate * GRAV * (1.0 + lean2) / std::max(dk, 1e-7)));
            }
        }
        blur([](trackSample &t) -> double & { return t.vLine; }, 6, 1);
        for (int lap = 0; lap < 2; lap++) {
            for (int i = m - 1; i >= 0; i--) {     // brake in time, less of it while turning
                const trackSample &nx = sample(i + 1);
                double use = std::min(1.0, sq(nx.vLine) * std::fabs(nx.lineK) / LAT);
                double a = BRAKE * std::sqrt(std::max(0.03, 1.0 - use * use)) + 0.5 * 1.2 * 0.45 * sq(nx.vLine) / 278.0 + GRAV * nx.grade;
                samples[i].vLine = std::min(samples[i].vLine, std::sqrt(sq(nx.vLine) + 2.0 * a * step));
            }
            for (int i = 0; i < m; i++) {          // and what the engine can do
                const trackSample &pv = sample(i - 1);
                double v = std::max(10.0, pv.vLine), use = std::min(1.0, v * v * std::fabs(pv.lineK) / LAT);
                double a = std::min(0.95 * GRAV * std::sqrt(std::max(0.02, 1.0 - use * use)), 132e3 / (278.0 * v)) - 0.5 * 1.2 * 0.37 * v * v / 278.0 - GRAV * pv.grade;
                samples[i].vLine = std::min(samples[i].vLine, std::sqrt(std::max(25.0, v * v + 2.0 * a * step)));
            }
        }
    }
};

}  // namespace moto
