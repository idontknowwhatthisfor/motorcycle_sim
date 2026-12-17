// lettering: engine_simulator's Space Mono rendered once at a few sizes into one texture, used by the
// HUD, the bike's dash and the signs round the circuit
#pragma once
#include "app/mesh.hpp"
#include <SFML/Graphics/Font.hpp>
#include <SFML/Graphics/Image.hpp>
#include <SFML/Graphics/Texture.hpp>

namespace moto {

struct fontAtlas {
    static constexpr int SIZES = 6;
    static constexpr unsigned PX[SIZES] = {13, 17, 24, 36, 58, 110};
    struct glyph { float adv = 0, x0 = 0, y0 = 0, w = 0, h = 0, u0 = 0, v0 = 0, u1 = 0, v1 = 0; };
    std::array<std::array<glyph, 96>, SIZES> g{};   // printable ASCII, and the degree sign at 95
    GLuint tex = 0;
    int W = 1024, H = 1024;
    std::vector<std::uint8_t> px;

    // SFML draws the glyphs with a context of its own: make the window's current again afterwards
    bool load(const std::string &file) {
        sf::Font f;
        if (!f.openFromFile(file)) return false;
        px.assign(static_cast<std::size_t>(W) * H, 0);
        int x = 2, y = 2, row = 0;
        for (int s = 0; s < SIZES; s++) {
            for (int c = 0; c < 96; c++) (void)f.getGlyph(c == 95 ? 0xB0u : static_cast<char32_t>(32 + c), PX[s], false);
            sf::Image page = f.getTexture(PX[s]).copyToImage();
            const std::uint8_t *src = page.getPixelsPtr();
            for (int c = 0; c < 96; c++) {
                const sf::Glyph &q = f.getGlyph(c == 95 ? 0xB0u : static_cast<char32_t>(32 + c), PX[s], false);
                glyph &o = g[s][c];
                int w = q.textureRect.size.x, h = q.textureRect.size.y;
                if (x + w + 2 > W) { x = 2; y += row + 2; row = 0; }
                if (y + h + 2 > H) return false;
                for (int j = 0; j < h; j++)
                    for (int i = 0; i < w; i++)
                        px[static_cast<std::size_t>(y + j) * W + x + i] = src[(static_cast<std::size_t>(q.textureRect.position.y + j) * page.getSize().x + q.textureRect.position.x + i) * 4 + 3];
                o = {q.advance, q.bounds.position.x, q.bounds.position.y, q.bounds.size.x, q.bounds.size.y, float(x) / W, float(y) / H, float(x + w) / W, float(y + h) / H};
                x += w + 2;
                row = std::max(row, h);
            }
        }
        return true;
    }
    void upload() {
        glGenTextures(1, &tex);
        glBindTexture(GL_TEXTURE_2D, tex);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, W, H, 0, GL_RED, GL_UNSIGNED_BYTE, px.data());
        glGenerateMipmap(GL_TEXTURE_2D);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, 2);
        px.clear();
    }
    static int index(unsigned char c) { return c == 0xB0 ? 95 : c < 32 || c > 126 ? 0 : c - 32; }
    float width(int s, const std::string &t) const { float w = 0; for (unsigned char c : t) w += g[s][index(c)].adv; return w; }

    // lettering on a surface: its left end on the baseline at `o`, along `right`, height of a capital `h`
    void write(meshData &m, const std::string &t, fvec o, fvec right, fvec up, float h, float align = 0.5f, int s = 4) const {
        float k = h / (0.70f * PX[s]);
        fvec n = cross(right, up);
        float pen = -align * width(s, t);
        matId keep = m.now.id;
        m.now.id = M_TEXT;
        for (unsigned char c : t) {
            const glyph &q = g[s][index(c)];
            if (q.w > 0) {
                auto P = [&](float x, float y) { return o + right * (k * x) - up * (k * y); };
                float x0 = pen + q.x0, y0 = q.y0;
                std::uint32_t a = m.add(P(x0, y0 + q.h), n, q.u0, q.v1);
                m.add(P(x0 + q.w, y0 + q.h), n, q.u1, q.v1);
                m.add(P(x0 + q.w, y0), n, q.u1, q.v0);
                m.add(P(x0, y0), n, q.u0, q.v0);
                m.quad(a, a + 1, a + 2, a + 3);
            }
            pen += q.adv;
        }
        m.now.id = keep;
    }
};

}  // namespace moto
