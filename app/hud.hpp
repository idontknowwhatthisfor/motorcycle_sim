// flat drawing in pixels: the HUD over the picture and the bike's own dash (into a texture that the
// model's screen shows)
#pragma once
#include "app/text.hpp"
#include "app/shaders.hpp"
#include "src/session.hpp"

namespace moto {

struct rgba { float r, g, b, a = 1.f; };
inline rgba fade(rgba c, float a) { c.a *= a; return c; }
inline rgba blend(rgba a, rgba b, float t) { return {a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t, a.a + (b.a - a.a) * t}; }

class canvas {
public:
    const fontAtlas *font = nullptr;
    void init(const fontAtlas &f) {
        font = &f;
        prog.build(std::string(glsl::HEAD) + glsl::HUD_VS, std::string(glsl::HEAD) + glsl::HUD_FS, "hud");
        glGenVertexArrays(1, &vao);
        glGenBuffers(1, &vbo);
        glBindVertexArray(vao);
        glBindBuffer(GL_ARRAY_BUFFER, vbo);
        glEnableVertexAttribArray(0); glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 32, nullptr);
        glEnableVertexAttribArray(1); glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 32, reinterpret_cast<void *>(8));
        glEnableVertexAttribArray(2); glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, 32, reinterpret_cast<void *>(16));
        glBindVertexArray(0);
    }
    void begin() { v.clear(); }
    void tri(float x0, float y0, float x1, float y1, float x2, float y2, rgba a, rgba b, rgba c) { put(x0, y0, a); put(x1, y1, b); put(x2, y2, c); }
    void quad(float x0, float y0, float x1, float y1, float x2, float y2, float x3, float y3, rgba a, rgba b, rgba c, rgba d) { tri(x0, y0, x1, y1, x2, y2, a, b, c); tri(x0, y0, x2, y2, x3, y3, a, c, d); }
    void rect(float x, float y, float w, float h, rgba c) { quad(x, y, x + w, y, x + w, y + h, x, y + h, c, c, c, c); }
    void grad(float x, float y, float w, float h, rgba top, rgba bottom) { quad(x, y, x + w, y, x + w, y + h, x, y + h, top, top, bottom, bottom); }
    // a panel with cut corners
    void panel(float x, float y, float w, float h, float c, rgba k) {
        rect(x + c, y, w - 2 * c, h, k);
        rect(x, y + c, c, h - 2 * c, k);
        rect(x + w - c, y + c, c, h - 2 * c, k);
        for (int i = 0; i < 4; i++) {
            float cx = i & 1 ? x + w - c : x + c, cy = i & 2 ? y + h - c : y + c, sx = i & 1 ? 1.f : -1.f, sy = i & 2 ? 1.f : -1.f;
            for (int q = 0; q < 6; q++) { float a = q * PI / 12, b = (q + 1) * PI / 12; tri(cx, cy, cx + sx * c * std::cos(a), cy + sy * c * std::sin(a), cx + sx * c * std::cos(b), cy + sy * c * std::sin(b), k, k, k); }
        }
    }
    // a soft-edged line
    void line(float x0, float y0, float x1, float y1, float w, rgba c) {
        float dx = x1 - x0, dy = y1 - y0, l = std::hypot(dx, dy);
        if (l < 1e-4f) return;
        float nx = -dy / l, ny = dx / l, h = w * 0.5f;
        rgba z = fade(c, 0.f);
        quad(x0 + nx * h, y0 + ny * h, x1 + nx * h, y1 + ny * h, x1 - nx * h, y1 - ny * h, x0 - nx * h, y0 - ny * h, c, c, c, c);
        for (float s : {1.f, -1.f}) quad(x0 + s * nx * h, y0 + s * ny * h, x1 + s * nx * h, y1 + s * ny * h, x1 + s * nx * (h + 1), y1 + s * ny * (h + 1), x0 + s * nx * (h + 1), y0 + s * ny * (h + 1), c, c, z, z);
    }
    // a band of a ring, angles clockwise from 12 o'clock
    void arc(float cx, float cy, float r0, float r1, float a0, float a1, rgba c, rgba c2) {
        int n = std::max(2, static_cast<int>(std::fabs(a1 - a0) * std::max(r1, 8.f) / 5.f));
        rgba z0 = c, z1;
        for (int i = 0; i < n; i++) {
            float a = a0 + (a1 - a0) * i / n, b = a0 + (a1 - a0) * (i + 1) / n;
            rgba ca = blend(c, c2, float(i) / n), cb = blend(c, c2, float(i + 1) / n);
            auto X = [&](float q, float r) { return cx + std::sin(q) * r; };
            auto Y = [&](float q, float r) { return cy - std::cos(q) * r; };
            quad(X(a, r0), Y(a, r0), X(a, r1), Y(a, r1), X(b, r1), Y(b, r1), X(b, r0), Y(b, r0), ca, ca, cb, cb);
            quad(X(a, r1), Y(a, r1), X(a, r1 + 1), Y(a, r1 + 1), X(b, r1 + 1), Y(b, r1 + 1), X(b, r1), Y(b, r1), ca, fade(ca, 0), fade(cb, 0), cb);
            quad(X(a, r0), Y(a, r0), X(a, r0 - 1), Y(a, r0 - 1), X(b, r0 - 1), Y(b, r0 - 1), X(b, r0), Y(b, r0), ca, fade(ca, 0), fade(cb, 0), cb);
        }
        (void)z0; (void)z1;
    }
    void disc(float cx, float cy, float r, rgba c) { arc(cx, cy, 0.5f, r, 0, 2 * PI, c, c); }
    // text with capitals `h` pixels high, its baseline at y; align 0 left, 0.5 middle, 1 right
    float text(float x, float y, float h, const std::string &s, rgba c, float align = 0.f) {
        float px = h / 0.70f;
        int k = 0;
        while (k + 1 < fontAtlas::SIZES && fontAtlas::PX[k] < px * 0.94f) k++;
        float f = px / fontAtlas::PX[k], w = font->width(k, s) * f, pen = x - w * align;
        for (unsigned char ch : s) {
            const fontAtlas::glyph &g = font->g[k][fontAtlas::index(ch)];
            if (g.w > 0) {
                float x0 = pen + g.x0 * f, y0 = y + g.y0 * f, x1 = x0 + g.w * f, y1 = y0 + g.h * f;
                if (std::fabs(f - 1.f) < 0.03f) { x0 = std::round(x0); y0 = std::round(y0); x1 = x0 + g.w; y1 = y0 + g.h; }
                vert a{x0, y0, g.u0, g.v0, c}, b{x1, y0, g.u1, g.v0, c}, d{x1, y1, g.u1, g.v1, c}, e{x0, y1, g.u0, g.v1, c};
                for (const vert &q : {a, b, d, a, d, e}) v.push_back(q);
            }
            pen += g.adv * f;
        }
        return w;
    }
    float width(float h, const std::string &s) const { float px = h / 0.70f; return font->width(3, s) * px / fontAtlas::PX[3]; }
    void end(float W, float H) {
        if (v.empty()) return;
        glDisable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        prog.use();
        prog.set("uScreen", W, H);
        prog.set("uAtlas", 0);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, font->tex);
        glBindVertexArray(vao);
        glBindBuffer(GL_ARRAY_BUFFER, vbo);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(v.size() * sizeof(vert)), v.data(), GL_STREAM_DRAW);
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(v.size()));
        glBindVertexArray(0);
        glDisable(GL_BLEND);
    }

private:
    struct vert { float x, y, u, w; rgba c; };
    static_assert(sizeof(vert) == 32);
    std::vector<vert> v;
    gl::program prog;
    GLuint vao = 0, vbo = 0;
    void put(float x, float y, rgba c) { v.push_back({x, y, -1.f, -1.f, c}); }
};

// what the instruments show, copied out of the simulation
struct instruments {
    double speed = 0, rpm = 0, limiter = 14000, lean = 0, maxLeanL = 0, maxLeanR = 0, gLong = 0, gLat = 0;
    int gear = 0;
    double throttle = 0, frontBrake = 0, rearBrake = 0, clutch = 0, trim = 1;
    bool engineOn = false, ignition = true, starter = false, stalled = false;
    bool tc = false, wc = false, abs = false, revCut = false, shifting = false;
    electronics E;
    gearMode gears = gearMode::quickshift;
    steerMode steering = steerMode::lean;
    bool demo = false, down = false;
    double crashedFor = 0, tempF = 0, tempR = 0, useF = 0, useR = 0, travelF = 0, travelR = 0;
    surface surfR = surface::asphalt;
    lapClock laps;                          // without its traces
    double s = 0, lat = 0, x = 0, y = 0, yaw = 0;
    std::string note;
    double noteAge = 1e9, wheelie = 0, bestWheelie = 0, torqueBar = 0, time = 0;
};

inline std::string clockText(double t) {
    if (t <= 0.0) return "-:--.---";
    int m = static_cast<int>(t / 60.0);
    char b[32];
    std::snprintf(b, sizeof b, "%d:%06.3f", m, t - 60.0 * m);
    return b;
}

// the bike's dash, 640 x 384: a big rev bar, gear, speed, the electronics
inline void drawDash(canvas &c, const instruments &q) {
    const rgba BG{0.010f, 0.012f, 0.016f}, INK{0.93f, 0.95f, 0.97f}, DIM{0.42f, 0.46f, 0.52f}, RED{0.95f, 0.10f, 0.08f}, AMB{1.0f, 0.62f, 0.08f}, GRN{0.25f, 0.90f, 0.45f}, BLU{0.30f, 0.62f, 1.0f};
    c.rect(0, 0, 640, 384, BG);
    float f = float(std::clamp(q.rpm / 15000.0, 0.0, 1.0));
    for (int k = 0; k < 60; k++) {
        float a = k / 60.f, x = 24 + a * 592, h = 34 + 34 * a;
        bool on = a < f;
        rgba z = a > q.limiter / 15000.0 - 0.004 ? RED : a > 0.83f ? AMB : INK;
        c.rect(x, 96 - h, 7.6f, h, on ? z : fade(z, 0.13f));
    }
    for (int k = 0; k <= 15; k += 1) c.text(24 + k / 15.f * 592, 118, 11, std::to_string(k), k >= 14 ? RED : DIM, 0.5f);
    c.text(320, 292, 138, q.gear == 0 ? "N" : std::to_string(q.gear), q.gear == 0 ? GRN : q.rpm > q.limiter - 700 ? RED : INK, 0.5f);
    c.text(612, 232, 66, std::to_string(static_cast<int>(std::lround(std::fabs(q.speed) * 3.6))), INK, 1.f);
    c.text(612, 262, 14, "km/h", DIM, 1.f);
    auto box = [&](float x, float y, const char *n, int v, bool on, rgba k) {
        c.panel(x, y, 74, 46, 6, on ? k : rgba{0.07f, 0.08f, 0.10f});
        c.text(x + 9, y + 19, 11, n, on ? BG : DIM);
        c.text(x + 65, y + 37, 20, v ? std::to_string(v) : "-", on ? BG : INK, 1.f);
    };
    box(24, 148, "DTC", q.E.tc, q.tc, AMB);
    box(106, 148, "DWC", q.E.wheelie, q.wc, BLU);
    box(24, 202, "ABS", q.E.abs, q.abs, RED);
    box(106, 202, "EBC", q.E.engineBrake, false, GRN);
    c.text(24, 284, 14, q.gears == gearMode::automatic ? "AUTO" : q.gears == gearMode::quickshift ? "DQS" : "MANUAL", INK);
    c.text(24, 360, 17, "LAP " + std::to_string(q.laps.lap), DIM);
    c.text(250, 360, 22, q.laps.lap ? clockText(q.laps.now) : "-:--.---", q.laps.valid ? INK : AMB);
    c.text(612, 360, 17, "BEST " + clockText(q.laps.best), DIM, 1.f);
    c.rect(24, 318, 592, 2, fade(DIM, 0.4f));
    if (!q.engineOn) { c.rect(150, 296, 340, 34, RED); c.text(320, 320, 16, q.ignition ? "ENGINE OFF" : "IGNITION OFF", INK, 0.5f); }
}

// the circuit from above, prepared once
struct miniMap {
    std::vector<std::pair<float, float>> p;
    float w = 0, h = 0, x0 = 0, y1 = 0;
    void build(const track &t) {
        float lx = 1e9f, hx = -1e9f, ly = 1e9f, hy = -1e9f;
        for (const trackSample &s : t.samples) { lx = std::min(lx, float(s.x)); hx = std::max(hx, float(s.x)); ly = std::min(ly, float(s.y)); hy = std::max(hy, float(s.y)); }
        x0 = lx; y1 = hy; w = hx - lx; h = hy - ly;
        for (std::size_t i = 0; i < t.samples.size(); i += 14) p.push_back({float(t.samples[i].x) - x0, y1 - float(t.samples[i].y)});
    }
};

inline void drawHud(canvas &c, const instruments &q, const miniMap &map, const track &t, float W, float H, bool minimal) {
    const float u = std::clamp(H / 900.f, 0.65f, 2.4f);
    const rgba INK{0.96f, 0.97f, 0.98f}, DIM{0.74f, 0.78f, 0.83f, 0.85f}, RED{1.0f, 0.22f, 0.16f}, AMB{1.0f, 0.68f, 0.14f}, GRN{0.32f, 0.92f, 0.50f}, BLU{0.40f, 0.70f, 1.0f}, GLASS{0.03f, 0.035f, 0.045f, 0.52f};
    // ---- bottom right: revs, gear, speed
    if (!minimal) {
        float cx = W - 168 * u, cy = H - 150 * u, r = 116 * u, a0 = -2.35f, a1 = 1.15f;
        c.disc(cx, cy, r + 16 * u, GLASS);
        auto A = [&](double rpm) { return a0 + (a1 - a0) * float(std::clamp(rpm / 15000.0, 0.0, 1.0)); };
        c.arc(cx, cy, r - 12 * u, r, a0, a1, {1, 1, 1, 0.13f}, {1, 1, 1, 0.13f});
        c.arc(cx, cy, r - 12 * u, r, A(q.limiter), a1, fade(RED, 0.75f), fade(RED, 0.75f));
        bool hot = q.rpm > q.limiter - 900;
        if (q.rpm > 60) c.arc(cx, cy, r - 12 * u, r, a0, A(q.rpm), INK, hot ? RED : q.rpm > 10500 ? AMB : INK);
        for (int k = 0; k <= 15; k++) {
            float a = A(k * 1000.0), s = std::sin(a), n = -std::cos(a);
            c.line(cx + s * (r + 3 * u), cy + n * (r + 3 * u), cx + s * (r + (k % 2 ? 7 : 10) * u), cy + n * (r + (k % 2 ? 7 : 10) * u), 1.5f * u, k >= 14 ? RED : DIM);
            if (k % 2 == 0) c.text(cx + s * (r - 25 * u), cy + n * (r - 25 * u) + 4 * u, 8.5f * u, std::to_string(k), DIM, 0.5f);
        }
        c.text(cx, cy + 22 * u, 60 * u, q.gear == 0 ? "N" : std::to_string(q.gear), q.gear == 0 ? GRN : hot ? RED : INK, 0.5f);
        c.text(cx + 138 * u, cy + 92 * u, 42 * u, std::to_string(static_cast<int>(std::lround(std::fabs(q.speed) * 3.6))), INK, 1.f);
        c.text(cx + 138 * u, cy + 110 * u, 10 * u, "km/h", DIM, 1.f);
        if (hot && q.gear > 0 && q.gear < 6 && std::fmod(q.time, 0.16) < 0.10) for (int k = 0; k < 5; k++) c.disc(cx + (k - 2) * 20 * u, cy - r - 30 * u, 7 * u, RED);
        // inputs
        float bx = cx - 246 * u, by = cy + 118 * u;
        c.panel(bx - 10 * u, by - 92 * u, 110 * u, 114 * u, 8 * u, GLASS);
        auto bar = [&](int k, double v, rgba z, const char *n) {
            float x = bx + k * 25 * u, h = 82 * u;
            c.rect(x, by - h, 14 * u, h, {1, 1, 1, 0.12f});
            c.rect(x, by - h * float(v), 14 * u, h * float(v), z);
            c.text(x + 7 * u, by + 13 * u, 7.5f * u, n, DIM, 0.5f);
        };
        bar(0, q.clutch, BLU, "CL"); bar(1, q.rearBrake, RED, "RB"); bar(2, q.frontBrake, RED, "FB"); bar(3, q.throttle, GRN, "TH");
        if (q.trim < 0.97 && q.throttle > 0.05) c.rect(bx + 75 * u, by - 82 * u * float(q.throttle * q.trim) - 1 * u, 14 * u, 2 * u, AMB);

        // ---- bottom left: lean, g, tyres, electronics
        float lx = 168 * u, ly = H - 128 * u, lr = 108 * u;
        c.disc(lx, ly, lr + 20 * u, GLASS);
        float deg = PI / 180.f;
        c.arc(lx, ly, lr - 7 * u, lr, -62 * deg, 62 * deg, {1, 1, 1, 0.13f}, {1, 1, 1, 0.13f});
        for (int s : {-1, 1}) c.arc(lx, ly, lr - 7 * u, lr, s * 50 * deg, s * 62 * deg, fade(RED, 0.6f), fade(RED, 0.6f));
        for (int k = -60; k <= 60; k += 10) c.line(lx + std::sin(k * deg) * (lr + 3 * u), ly - std::cos(k * deg) * (lr + 3 * u), lx + std::sin(k * deg) * (lr + (k % 30 ? 7 : 11) * u), ly - std::cos(k * deg) * (lr + (k % 30 ? 7 : 11) * u), 1.4f * u, DIM);
        float ln = float(q.lean), la = std::clamp(ln, -1.15f, 1.15f);
        c.arc(lx, ly, lr - 7 * u, lr, 0, la, INK, std::fabs(ln) > 48 * deg ? RED : AMB);
        {   // a bike from behind, leaning
            float s = std::sin(la), n = std::cos(la);
            auto P = [&](float x, float y, float &X, float &Y) { X = lx + (x * n + y * s) * u; Y = ly - 8 * u - (-x * s + y * n) * u; };
            float x0, y0, x1, y1;
            P(0, -22, x0, y0); P(0, 22, x1, y1); c.line(x0, y0, x1, y1, 9 * u, DIM);
            P(-13, 26, x0, y0); P(13, 26, x1, y1); c.line(x0, y0, x1, y1, 3.5f * u, INK);
            P(0, 24, x0, y0); P(0, 46, x1, y1); c.line(x0, y0, x1, y1, 13 * u, INK);
            P(0, 58, x0, y0); c.disc(x0, y0, 7 * u, INK);
        }
        c.text(lx, ly + 50 * u, 16 * u, std::to_string(static_cast<int>(std::lround(std::fabs(ln) / deg))) + "\xB0", INK, 0.5f);
        c.text(lx - 84 * u, ly + 4 * u, 9 * u, std::to_string(static_cast<int>(std::lround(q.maxLeanL / deg))), DIM, 0.5f);
        c.text(lx + 84 * u, ly + 4 * u, 9 * u, std::to_string(static_cast<int>(std::lround(q.maxLeanR / deg))), DIM, 0.5f);
        // tyres: temperature by colour, grip used by the bar beside it
        auto tyre = [&](float x, double temp, double use, const char *n) {
            rgba k = temp < 60 ? blend(BLU, GRN, float(clampd((temp - 35) / 25, 0, 1))) : temp < 100 ? GRN : blend(GRN, RED, float(clampd((temp - 100) / 30, 0, 1)));
            c.panel(x, ly + 58 * u, 15 * u, 34 * u, 5 * u, fade(k, 0.9f));
            c.rect(x + 19 * u, ly + 58 * u, 4 * u, 34 * u, {1, 1, 1, 0.14f});
            float h = 34 * u * float(clampd(use, 0, 1));
            c.rect(x + 19 * u, ly + 92 * u - h, 4 * u, h, use > 0.95 ? RED : use > 0.7 ? AMB : INK);
            c.text(x + 11 * u, ly + 106 * u, 8 * u, std::string(n) + " " + std::to_string(static_cast<int>(temp)) + "\xB0", DIM, 0.5f);
        };
        tyre(lx - 46 * u, q.tempF, q.useF, "F");
        tyre(lx + 24 * u, q.tempR, q.useR, "R");
        // g meter
        float gx = 338 * u, gy = H - 74 * u, gr = 46 * u;
        c.disc(gx, gy, gr + 6 * u, GLASS);
        for (float k : {0.5f, 1.f}) c.arc(gx, gy, gr * k - 0.6f, gr * k + 0.6f, 0, 2 * PI, {1, 1, 1, 0.25f}, {1, 1, 1, 0.25f});
        c.line(gx - gr, gy, gx + gr, gy, 1, {1, 1, 1, 0.16f}); c.line(gx, gy - gr, gx, gy + gr, 1, {1, 1, 1, 0.16f});
        c.disc(gx + float(clampd(q.gLat / 1.4, -1, 1)) * gr, gy - float(clampd(q.gLong / 1.4, -1, 1)) * gr, 5 * u, AMB);
        // the ECU
        float ex = 404 * u, ey = H - 122 * u;
        auto chip = [&](int k, const char *n, int v, bool on, rgba z) {
            float x = ex + (k % 2) * 76 * u, y = ey + (k / 2) * 48 * u;
            c.panel(x, y, 70 * u, 42 * u, 6 * u, on ? fade(z, 0.95f) : GLASS);
            c.text(x + 8 * u, y + 16 * u, 8 * u, n, on ? rgba{0.05f, 0.05f, 0.06f} : DIM);
            c.text(x + 62 * u, y + 34 * u, 15 * u, v ? std::to_string(v) : "OFF", on ? rgba{0.05f, 0.05f, 0.06f} : v ? INK : RED, 1.f);
        };
        chip(0, "TRACTION", q.E.tc, q.tc, AMB);
        chip(1, "WHEELIE", q.E.wheelie, q.wc, BLU);
        chip(2, "ABS", q.E.abs, q.abs, RED);
        chip(3, "ENG BRK", q.E.engineBrake, false, GRN);
        c.text(ex, ey - 10 * u, 9 * u, std::string(q.gears == gearMode::automatic ? "AUTOMATIC" : q.gears == gearMode::quickshift ? "QUICKSHIFTER" : "MANUAL CLUTCH") +
                                          (q.steering == steerMode::torque ? "  BAR TORQUE" : "") + (q.demo ? "  DEMO RIDER" : ""), DIM);
    }
    // ---- top left: the circuit
    {
        float k = std::min(230 * u / map.w, 150 * u / map.h), x = 28 * u, y = 28 * u;
        auto at = [&](std::size_t i) { auto [a, b] = map.p[i % map.p.size()]; return std::pair<float, float>{x + a * k, y + b * k}; };
        for (std::size_t i = 0; i < map.p.size(); i++) { auto [a, b] = at(i); auto [d, e] = at(i + 1); c.line(a, b, d, e, 5.5f * u, {0.02f, 0.02f, 0.03f, 0.55f}); }
        for (std::size_t i = 0; i < map.p.size(); i++) { auto [a, b] = at(i); auto [d, e] = at(i + 1); c.line(a, b, d, e, 2.4f * u, INK); }
        auto [sx, sy] = at(static_cast<std::size_t>(t.startS / 14.0));
        c.line(sx, sy - 6 * u, sx, sy + 6 * u, 2.5f * u, RED);
        float bx = x + float(q.x - map.x0) * k, by = y + float(map.y1 - q.y) * k;
        c.disc(bx, by, 6.5f * u, {0.02f, 0.02f, 0.03f, 0.8f});
        c.disc(bx, by, 4.6f * u, RED);
    }
    // ---- top right: the clock
    {
        float x = W - 28 * u, y = 28 * u;
        c.panel(x - 218 * u, y - 8 * u, 226 * u, 112 * u, 8 * u, GLASS);
        c.text(x - 206 * u, y + 16 * u, 9 * u, q.laps.lap ? "LAP " + std::to_string(q.laps.lap) : "OUT LAP", DIM);
        if (q.laps.lap && !q.laps.valid) c.text(x - 4 * u, y + 16 * u, 9 * u, "NOT COUNTED", AMB, 1.f);
        c.text(x - 4 * u, y + 46 * u, 22 * u, q.laps.lap ? clockText(q.laps.now) : "-:--.---", q.laps.valid ? INK : AMB, 1.f);
        c.text(x - 206 * u, y + 70 * u, 9 * u, "LAST", DIM); c.text(x - 4 * u, y + 70 * u, 11 * u, clockText(q.laps.last), q.laps.lastValid ? INK : AMB, 1.f);
        c.text(x - 206 * u, y + 90 * u, 9 * u, "BEST", DIM); c.text(x - 4 * u, y + 90 * u, 11 * u, clockText(q.laps.best), GRN, 1.f);
        if (q.laps.best > 0 && q.laps.lap && q.laps.now > 3.0) {
            char b[24];
            std::snprintf(b, sizeof b, "%+.2f", q.laps.delta);
            c.text(x - 206 * u, y + 46 * u, 13 * u, b, q.laps.delta < 0 ? GRN : RED);
        }
    }
    // ---- messages
    auto banner = [&](float y, const std::string &s, float h, rgba k) {
        float w = c.width(h, s) + 36 * u;
        c.panel(W / 2 - w / 2, y - h - 13 * u, w, h + 26 * u, 8 * u, GLASS);
        c.text(W / 2, y, h, s, k, 0.5f);
    };
    if (q.down) {
        banner(H * 0.30f, q.note, 24 * u, RED);
        if (q.crashedFor > 1.2) banner(H * 0.30f + 56 * u, "R  back on the bike", 13 * u, INK);
    } else if (q.noteAge < 2.6) banner(H * 0.22f, q.note, 15 * u, AMB);
    else if (!q.ignition) banner(H * 0.70f, "I  ignition on", 14 * u, INK);
    else if (!q.engineOn && !q.demo) banner(H * 0.70f, q.starter ? "cranking" : q.stalled ? "stalled: hold ENTER" : "hold ENTER to start the engine", 14 * u, INK);
    else if (q.gear == 0 && std::fabs(q.speed) < 0.5 && !q.demo) banner(H * 0.70f, q.gears == gearMode::manual ? "hold C (clutch), E for first" : q.gears == gearMode::automatic ? "W to ride off" : "E  first gear, then W to ride off", 14 * u, INK);
    if (q.wheelie > 0.7) { char b[32]; std::snprintf(b, sizeof b, "wheelie %.1f s", q.wheelie); banner(H * 0.16f, b, 13 * u, BLU); }
}

inline void drawHelp(canvas &c, float W, float H, bool pad) {
    const float u = std::clamp(H / 900.f, 0.6f, 2.4f);
    const rgba INK{0.96f, 0.97f, 0.98f}, DIM{0.72f, 0.76f, 0.82f}, AMB{1.0f, 0.68f, 0.14f};
    static const char *K[][2] = {
        {"", "RIDE"}, {"W / Up", "throttle"}, {"S / Down", "front brake"}, {"Space", "rear brake"}, {"A D / Left Right", "lean"}, {"Shift (hold)", "half of any of them"},
        {"E / Q", "gear up / down"}, {"N", "neutral"}, {"C (hold)", "clutch lever"}, {"Enter (hold), I", "starter, ignition"}, {"B", "lean with the mouse"},
        {"", "SETTINGS"}, {"T", "gears: quickshifter, auto, clutch"}, {"Y", "steer by lean, by bar torque"}, {"1 2", "traction control - +"}, {"3 4", "wheelie control - +"}, {"5, 6", "ABS, engine brake control"},
        {"", "LOOK"}, {"V", "camera"}, {"X", "see through to the V4"}, {"K", "racing line"}, {"L", "time of day"}, {"H", "instruments"}, {"mouse drag, wheel", "orbit camera: turn, zoom"},
        {"", "SESSION"}, {"R", "back on track"}, {"Backspace", "back to the grid"}, {"F", "demo rider"}, {"[ ]", "slow motion"}, {"P, M", "pause, sound"}, {"F1, Esc", "this page, quit"}};
    const int n = sizeof K / sizeof K[0];
    float w = 1010 * u, h = 560 * u, x = W / 2 - w / 2, y = H / 2 - h / 2;
    c.rect(0, 0, W, H, {0, 0, 0, 0.35f});
    c.panel(x, y, w, h, 14 * u, {0.03f, 0.035f, 0.045f, 0.92f});
    c.text(x + 34 * u, y + 48 * u, 20 * u, "PANIGALE V4", INK);
    c.text(x + w - 34 * u, y + 48 * u, 11 * u, pad ? "gamepad connected" : "or a gamepad: stick, triggers, A X", DIM, 1.f);
    float cx = x + 34 * u, cy = y + 88 * u;
    for (int k = 0; k < n; k++) {
        if (k == 17) { cx = x + w / 2 + 22 * u; cy = y + 88 * u; }
        if (!*K[k][0]) { if (cy > y + 100 * u) cy += 12 * u; c.text(cx, cy, 11 * u, K[k][1], AMB); cy += 24 * u; continue; }
        c.text(cx, cy, 10.5f * u, K[k][0], INK);
        c.text(cx + 178 * u, cy, 10.5f * u, K[k][1], DIM);
        cy += 23.5f * u;
    }
}

}  // namespace moto
