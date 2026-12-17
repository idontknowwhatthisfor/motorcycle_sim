// everything you hear besides the engine: the wind, the tyres' hiss and squeal, kerbs, gravel and grass,
// bodywork scraping and the thump of a crash. One stereo sample per engine step (40 kHz), mixed onto
// engine_simulator's engine.
#pragma once
#include "bike.hpp"

namespace moto {

class rideSound {
public:
    double windGain = 1.0, tyreGain = 1.0;
    bool helmet = false;       // first person: more wind, the engine through a visor

    // once per chassis step: where the levels should go
    void update(const bike &b, double bodySlide) {
        const double v = std::fabs(b.airSpeed);
        want.wind = 0.135 * sq(std::min(1.0, v / 78.0)) * (helmet ? 2.0 : 1.0);
        windHz = 260.0 + 9.5 * v;
        double roll = 0.0, squeal = 0.0, soft = 0.0, kerb = 0.0;
        for (const wheelState *w : {&b.F, &b.R}) {
            if (!w->onGround) continue;
            double l = std::min(2.0, w->load / 1400.0), s = std::fabs(w->vx);
            if (w->surf == surface::gravel || w->surf == surface::grass) soft += l * std::min(1.0, s / 25.0) * (w->surf == surface::gravel ? 1.2 : 0.6);
            else {
                roll += l * std::min(1.0, s / 60.0);
                squeal += l * smooth01((w->use - 0.85) / 0.9) * smooth01(s / 4.0) * std::min(1.0, 0.35 + w->slideV / 8.0);
            }
            if (w->surf == surface::kerb) kerb = std::max(kerb, l * std::min(1.0, s / 30.0));
        }
        want.roll = 0.030 * roll;
        want.squeal = 0.16 * std::min(1.4, squeal);
        want.soft = 0.16 * soft;
        want.kerb = 0.20 * kerb;
        kerbHz = std::max(8.0, std::fabs(b.F.vx) / 0.55);
        squealHz = 620.0 + 260.0 * std::min(1.0, b.R.slideV / 12.0) + (b.F.use > b.R.use ? 190.0 : 0.0);
        want.scrape = 0.19 * std::min(1.0, b.scrape / 700.0) * std::min(1.0, norm(b.vel) / 6.0) + 0.05 * std::min(1.0, bodySlide / 12.0);
        if (b.impact > 1.5 && b.impact > lastHit + 0.5) thump = std::min(1.0, b.impact / 9.0);
        lastHit = b.impact;
    }

    void sample(double &l, double &r) {
        const double dt = 1.0 / 40000.0, k = 0.0012;
        auto glide = [&](double &x, double w) { x += (w - x) * k; };
        glide(now.wind, want.wind); glide(now.roll, want.roll); glide(now.squeal, want.squeal);
        glide(now.soft, want.soft); glide(now.kerb, want.kerb); glide(now.scrape, want.scrape);
        double n1 = white(), n2 = white(), n3 = white();
        // the wind: noise through a wandering low-pass, a different one at each ear
        gust += (n3 - gust) * 0.00004;
        double g = 1.0 + 55.0 * gust, a = 1.0 - std::exp(-2.0 * PI_D * windHz * dt);
        wl += (n1 - wl) * a; wl2 += (wl - wl2) * a;
        wr += (n2 - wr) * a; wr2 += (wr - wr2) * a;
        double L = wl2 * 6.0 * now.wind * g, R = wr2 * 6.0 * now.wind * (2.0 - g);
        // the road under the tyres
        hiss += (n1 - hiss) * 0.16; hissLow += (hiss - hissLow) * 0.03;
        double road = (hiss - hissLow) * now.roll;
        // stones and turf
        low1 += (n2 - low1) * 0.035; low2 += (low1 - low2) * 0.035;
        double pebble = white() > 0.9985 ? white() * 3.0 : 0.0;
        stones += (pebble - stones) * 0.25;
        road += now.soft * (low2 * 8.0 + stones * 0.8);
        // kerb teeth
        kerbPh += kerbHz * dt; kerbPh -= std::floor(kerbPh);
        road += now.kerb * (std::exp(-9.0 * kerbPh) - 0.11 + low1 * 0.8);
        // squeal: two detuned resonances kept ringing by stick and slip
        sqPh += squealHz * (1.0 + 0.03 * low1 * 10.0) * dt; sqPh -= std::floor(sqPh);
        double saw = 2.0 * sqPh - 1.0, body = std::sin(2.0 * PI_D * sqPh) + 0.35 * std::sin(4.0 * PI_D * sqPh + 0.6) + 0.15 * saw;
        road += now.squeal * (0.55 * body + 1.1 * (hiss - hissLow)) * (0.8 + 4.0 * low1);
        // metal on tarmac
        ring += dt * 2300.0; ring -= std::floor(ring);
        double grind = (n3 - 0.5 * n1) * (0.6 + 0.4 * std::sin(2.0 * PI_D * ring));
        scr += (grind - scr) * 0.45;
        road += now.scrape * scr;
        if (thump > 1e-4) {
            thPh += dt * (38.0 + 60.0 * thump);
            road += thump * (std::sin(2.0 * PI_D * thPh) * 0.9 + low1 * 4.0 + n2 * 0.25 * thump);
            thump *= 1.0 - 7.0 * dt;
        }
        l += L * windGain + road * tyreGain;
        r += R * windGain + road * tyreGain;
    }

private:
    struct levels { double wind = 0, roll = 0, squeal = 0, soft = 0, kerb = 0, scrape = 0; } want, now;
    double windHz = 300, kerbHz = 20, squealHz = 700;
    double wl = 0, wl2 = 0, wr = 0, wr2 = 0, gust = 0, hiss = 0, hissLow = 0, low1 = 0, low2 = 0, stones = 0, kerbPh = 0, sqPh = 0, ring = 0, scr = 0;
    double thump = 0, thPh = 0, lastHit = 0;
    std::uint32_t rng = 0x1234567u;
    double white() {
        rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
        return rng / 2147483648.0 - 1.0;
    }
};

}  // namespace moto
