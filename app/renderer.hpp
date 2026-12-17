// the renderer: shadows, the scene in HDR with multisampling, particles, and the film passes.
// Everything is drawn relative to the camera (positions are subtracted in double), so the floats stay
// precise anywhere on the map.
#pragma once
#include "app/mesh.hpp"
#include "app/shaders.hpp"
#include <cstring>
#include <random>

namespace moto {

struct sunlight {
    v3 dir{-0.45, 0.55, 0.62};      // toward the sun
    fvec sun{6.2f, 5.5f, 4.4f}, zenith{0.13f, 0.27f, 0.58f}, horizon{0.62f, 0.74f, 0.86f}, ground{0.16f, 0.15f, 0.11f};
    float exposure = 0.72f, fog = 0.00017f;
};
inline sunlight timeOfDay(int k) {
    sunlight s;
    if (k == 1) {        // late afternoon
        s.dir = {-0.80, 0.42, 0.30};
        s.sun = {7.4f, 4.7f, 2.5f}; s.zenith = {0.12f, 0.23f, 0.48f}; s.horizon = {0.86f, 0.68f, 0.50f}; s.ground = {0.17f, 0.13f, 0.09f};
        s.exposure = 0.78f; s.fog = 0.00024f;
    } else if (k == 2) { // overcast
        s.dir = {0.3, 0.4, 0.85};
        s.sun = {1.5f, 1.5f, 1.5f}; s.zenith = {0.50f, 0.54f, 0.60f}; s.horizon = {0.72f, 0.75f, 0.79f}; s.ground = {0.17f, 0.17f, 0.15f};
        s.exposure = 0.98f; s.fog = 0.0005f;
    }
    s.dir = unit(s.dir);
    return s;
}

struct cameraView {
    v3 eye;
    fvec right{1, 0, 0}, up{0, 0, 1}, fwd{0, 1, 0};
    float fov = 1.0f, aspect = 1.6f, nearZ = 0.08f, farZ = 9000.f;
    fmat rot() const {
        fmat m = identity();
        fvec r[3] = {right, up, -fwd};
        for (int k = 0; k < 3; k++) { m.at(k, 0) = r[k].x; m.at(k, 1) = r[k].y; m.at(k, 2) = r[k].z; }
        return m;
    }
    fmat viewProj() const { return perspective(fov, aspect, nearZ, farZ) * rot(); }
    void look(const v3 &from, const v3 &to, const v3 &upHint = {0, 0, 1}) {
        eye = from;
        v3 f = unit(to - from), r = unit(cross(f, upHint)), u = cross(r, f);
        fwd = fv(f); right = fv(r); up = fv(u);
    }
    // is a ball in front of the camera and inside its sides
    bool sees(const v3 &c, double r) const {
        v3 d = c - eye;
        fvec q = fv(d);
        float z = dot(q, fwd), x = dot(q, right), y = dot(q, up), R = float(r), ty = std::tan(fov * 0.5f), tx = ty * aspect;
        return z > -R && std::fabs(x) < z * tx + R * std::sqrt(1 + tx * tx) && std::fabs(y) < z * ty + R * std::sqrt(1 + ty * ty);
    }
};

inline fmat inverse(const fmat &m) {  // general 4x4
    double a[4][8];
    for (int r = 0; r < 4; r++) for (int c = 0; c < 8; c++) a[r][c] = c < 4 ? m.at(r, c) : (c - 4 == r ? 1.0 : 0.0);
    for (int i = 0; i < 4; i++) {
        int p = i;
        for (int r = i + 1; r < 4; r++) if (std::fabs(a[r][i]) > std::fabs(a[p][i])) p = r;
        for (int c = 0; c < 8; c++) std::swap(a[i][c], a[p][c]);
        double d = a[i][i];
        for (int c = 0; c < 8; c++) a[i][c] /= d;
        for (int r = 0; r < 4; r++) if (r != i) { double f = a[r][i]; for (int c = 0; c < 8; c++) a[r][c] -= f * a[i][c]; }
    }
    fmat o;
    for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) o.at(r, c) = float(a[r][c + 4]);
    return o;
}

struct particle { v3 p, v; float size, grow, life, age; fvec c; float a; float drag, fall; };

class renderer3d {
public:
    static constexpr int SHADOW = 2048, CASCADES = 3, BLOOMS = 5;
    gl::program surface, depth, sky, part, blur, down, up, film;
    cameraView cam;
    sunlight light;
    double time = 0.0;
    float motionBlur = 0.7f;
    float startS = 0.f, trackLen = 1e6f;  // where the road's start line and grid are painted
    GLuint atlasTex = 0, screenTex = 0;   // lettering, the bike's dash
    int width = 0, height = 0, samples = 4;
    bool shadowPass = false;
    int cascade = 0;
    v3 cascadeAt[CASCADES];
    double cascadeR[CASCADES] = {3.2, 34.0, 210.0};

    void init() {
        using namespace glsl;
        std::string H = HEAD;
        surface.build(H + SURFACE_VS, H + LIGHT + SURFACE_FS, "surface");
        depth.build(H + SURFACE_VS, H + DEPTH_FS, "depth");
        sky.build(H + SCREEN_VS, H + LIGHT + SKY_FS, "sky");
        part.build(H + PART_VS, H + LIGHT + PART_FS, "particles");
        blur.build(H + SCREEN_VS, H + BLUR_FS, "blur");
        down.build(H + SCREEN_VS, H + DOWN_FS, "bloom down");
        up.build(H + SCREEN_VS, H + UP_FS, "bloom up");
        film.build(H + SCREEN_VS, H + FILM_FS, "film");
        glGenVertexArrays(1, &emptyVao);
        makeNoise();
        glGenTextures(1, &shadowTex);
        glBindTexture(GL_TEXTURE_2D_ARRAY, shadowTex);
        glTexImage3D(GL_TEXTURE_2D_ARRAY, 0, GL_DEPTH_COMPONENT24, SHADOW, SHADOW, CASCADES, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, nullptr);
        for (GLenum f : {GL_TEXTURE_MIN_FILTER, GL_TEXTURE_MAG_FILTER}) glTexParameteri(GL_TEXTURE_2D_ARRAY, f, GL_LINEAR);
        for (GLenum w : {GL_TEXTURE_WRAP_S, GL_TEXTURE_WRAP_T}) glTexParameteri(GL_TEXTURE_2D_ARRAY, w, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
        glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
        glGenFramebuffers(1, &shadowFbo);
        glBindFramebuffer(GL_FRAMEBUFFER, shadowFbo);
        glFramebufferTextureLayer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, shadowTex, 0, 0);
        glDrawBuffer(GL_NONE);
        glReadBuffer(GL_NONE);
        check("shadow map");
        glGenVertexArrays(1, &partVao);
        glGenBuffers(1, &partVbo);
        glBindVertexArray(partVao);
        glBindBuffer(GL_ARRAY_BUFFER, partVbo);
        for (int k = 0; k < 3; k++) {
            glEnableVertexAttribArray(k);
            glVertexAttribPointer(k, k == 2 ? 2 : 4, GL_FLOAT, GL_FALSE, 40, reinterpret_cast<void *>(static_cast<std::size_t>(16 * k)));
        }
        glBindVertexArray(0);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
    }

    void resize(int w, int h) {
        if (w == width && h == height) return;
        width = std::max(16, w);
        height = std::max(16, h);
        GLint most = 4;
        glGetIntegerv(GL_MAX_SAMPLES, &most);
        samples = std::min(4, static_cast<int>(most));
        auto tex = [&](GLuint &t, GLenum internal, GLenum fmt, GLenum type, int W, int H, GLenum filter) {
            if (!t) glGenTextures(1, &t);
            glBindTexture(GL_TEXTURE_2D, t);
            glTexImage2D(GL_TEXTURE_2D, 0, static_cast<GLint>(internal), W, H, 0, fmt, type, nullptr);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, static_cast<GLint>(filter));
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, static_cast<GLint>(filter));
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        };
        if (!msFbo) { glGenFramebuffers(1, &msFbo); glGenRenderbuffers(1, &msCol); glGenRenderbuffers(1, &msDep); glGenFramebuffers(1, &hdrFbo); glGenFramebuffers(1, &blurFbo); glGenFramebuffers(BLOOMS, bloomFbo); }
        glBindRenderbuffer(GL_RENDERBUFFER, msCol);
        glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples, GL_RGBA16F, width, height);
        glBindRenderbuffer(GL_RENDERBUFFER, msDep);
        glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples, GL_DEPTH_COMPONENT24, width, height);
        glBindFramebuffer(GL_FRAMEBUFFER, msFbo);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, msCol);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, msDep);
        check("scene");
        tex(hdrTex, GL_RGBA16F, GL_RGBA, GL_HALF_FLOAT, width, height, GL_LINEAR);
        tex(depTex, GL_DEPTH_COMPONENT24, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, width, height, GL_NEAREST);
        glBindFramebuffer(GL_FRAMEBUFFER, hdrFbo);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, hdrTex, 0);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, depTex, 0);
        check("resolve");
        tex(blurTex, GL_RGBA16F, GL_RGBA, GL_HALF_FLOAT, width, height, GL_LINEAR);
        glBindFramebuffer(GL_FRAMEBUFFER, blurFbo);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, blurTex, 0);
        check("blur");
        for (int k = 0; k < BLOOMS; k++) {
            bw[k] = std::max(2, width >> (k + 1));
            bh[k] = std::max(2, height >> (k + 1));
            tex(bloomTex[k], GL_RGBA16F, GL_RGBA, GL_HALF_FLOAT, bw[k], bh[k], GL_LINEAR);
            glBindFramebuffer(GL_FRAMEBUFFER, bloomFbo[k]);
            glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, bloomTex[k], 0);
            check("bloom");
        }
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
    }

    // ---- drawing solid things (from the scene callback, in both kinds of pass)
    gl::program &prog() { return shadowPass ? depth : surface; }
    // a model matrix for something at p with axes M
    fmat placed(const v3 &p, const m3 &M) const { return axesMatrix(fv(M.x), fv(M.y), fv(M.z), fv(p - cam.eye)); }
    void draw(const gpuMesh &m, const fmat &model) {
        prog().mat("uModel", model.m.data());
        m.draw();
    }
    void drawWorld(const gpuMesh &m) { draw(m, translate(fv(-cam.eye))); }
    void drawWorldInstances(const gpuMesh &m, int first, int n) {
        prog().mat("uModel", translate(fv(-cam.eye)).m.data());
        prog().set("uInstanced", 1);
        m.drawInstances(first, n);
        prog().set("uInstanced", 0);
    }
    bool wants(const v3 &c, double r) const {
        if (!shadowPass) return cam.sees(c, r);
        v3 d = c - cascadeAt[cascade];
        double along = dot(d, light.dir);
        return norm(d - light.dir * along) < cascadeR[cascade] * 1.42 + r;
    }

    template <class Scene> void shadows(const v3 &focus, Scene &&scene) {
        shadowPass = true;
        glBindFramebuffer(GL_FRAMEBUFFER, shadowFbo);
        glViewport(0, 0, SHADOW, SHADOW);
        glEnable(GL_DEPTH_TEST);
        glDepthMask(GL_TRUE);
        glDisable(GL_CULL_FACE);
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(1.6f, 2.0f);
        depth.use();
        depth.set("uInstanced", 0);
        depth.set("uTime", float(std::fmod(time, 1000.0)));
        v3 zL = light.dir, xL = unit(cross({0, 0, 1}, zL)), yL = cross(zL, xL);
        v3 ahead{cam.fwd.x, cam.fwd.y, 0.0};
        ahead = norm(ahead) > 1e-6 ? unit(ahead) : v3{1, 0, 0};
        for (int c = 0; c < CASCADES; c++) {
            cascade = c;
            double R = cascadeR[c], texel = 2.0 * R / SHADOW, deep = c == 0 ? 12.0 : c == 1 ? 120.0 : 600.0;
            v3 at = c == 0 ? focus : cam.eye + ahead * (R * 0.72);
            // whole texels, so the shadows' edges do not crawl
            double x = std::floor(dot(at, xL) / texel) * texel, y = std::floor(dot(at, yL) / texel) * texel, z = dot(at, zL);
            at = xL * x + yL * y + zL * z;
            cascadeAt[c] = at;
            fmat m = identity();
            v3 rel = cam.eye - at;
            v3 ax[3] = {xL * (1.0 / R), yL * (1.0 / R), zL * (-1.0 / deep)};
            for (int k = 0; k < 3; k++) { m.at(k, 0) = float(ax[k].x); m.at(k, 1) = float(ax[k].y); m.at(k, 2) = float(ax[k].z); m.at(k, 3) = float(dot(ax[k], rel)); }
            fmat bias = translate({0.5f, 0.5f, 0.5f}) * scaling({0.5f, 0.5f, 0.5f});
            shadowMat[c] = bias * m;
            shadowTexel[c] = float(texel);
            glFramebufferTextureLayer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, shadowTex, 0, c);
            glClear(GL_DEPTH_BUFFER_BIT);
            depth.mat("uViewProj", m.m.data());
            scene();
        }
        glDisable(GL_POLYGON_OFFSET_FILL);
        shadowPass = false;
    }

    void begin() {
        vp = cam.viewProj();
        ivp = inverse(vp);
        glBindFramebuffer(GL_FRAMEBUFFER, msFbo);
        glViewport(0, 0, width, height);
        glDepthMask(GL_TRUE);
        glClearColor(0, 0, 0, 1);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glEnable(GL_DEPTH_TEST);
        glDepthFunc(GL_LEQUAL);
        glDisable(GL_BLEND);
        glDisable(GL_CULL_FACE);
        for (gl::program *p : {&surface, &sky, &part}) lights(*p);
        surface.use();
        surface.mat("uViewProj", vp.m.data());
        surface.set("uInstanced", 0);
        surface.set("uAlpha", 1.f);
        surface.set("uWorldMask", 1.f);
        surface.set("uHeat", 0.f);
        surface.set("uSpin", 0.f);
        surface.set("uBrakeLight", 0.f);
        surface.set("uStartS", startS);
        surface.set("uTrackLen", trackLen);
        surface.mat("uShadowMat[0]", shadowMat[0].m.data(), 3);
        glUniform1fv(surface.at("uShadowTexel[0]"), 3, shadowTexel);
        surface.set("uShadow", 1); surface.set("uAtlas", 2); surface.set("uScreen", 3);
        bind(1, GL_TEXTURE_2D_ARRAY, shadowTex);
        bind(2, GL_TEXTURE_2D, atlasTex);
        bind(3, GL_TEXTURE_2D, screenTex ? screenTex : noiseTex);
    }
    void drawSky() {
        sky.use();
        sky.mat("uInvViewProj", ivp.m.data());
        glBindVertexArray(emptyVao);
        glDepthMask(GL_FALSE);
        glDrawArrays(GL_TRIANGLES, 0, 3);
        glDepthMask(GL_TRUE);
        surface.use();
    }
    void blending(bool on) {
        if (on) { glEnable(GL_BLEND); glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE); glDepthMask(GL_FALSE); }
        else { glDisable(GL_BLEND); glDepthMask(GL_TRUE); }
    }
    void particles(const std::vector<particle> &ps) {
        if (ps.empty()) return;
        std::vector<float> d;
        d.reserve(ps.size() * 60);
        for (const particle &p : ps) {
            float f = p.age / p.life, sz = p.size + p.grow * p.age;
            fvec q = fv(p.p - cam.eye);
            float a = p.a < 0.f ? -1.f : p.a * (1.f - f) * std::min(1.f, p.age * 12.f), k = p.a < 0.f ? -p.a * (1.f - f) : 1.f;
            static const float C[6][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, -1}, {1, 1}, {-1, 1}};
            for (auto &c : C) for (float x : {q.x, q.y, q.z, sz, p.c.x * k, p.c.y * k, p.c.z * k, a, c[0], c[1]}) d.push_back(x);
        }
        part.use();
        part.mat("uViewProj", vp.m.data());
        part.set("uRight", cam.right.x, cam.right.y, cam.right.z);
        part.set("uUp", cam.up.x, cam.up.y, cam.up.z);
        glBindVertexArray(partVao);
        glBindBuffer(GL_ARRAY_BUFFER, partVbo);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(d.size() * 4), d.data(), GL_STREAM_DRAW);
        glEnable(GL_BLEND);
        glBlendFuncSeparate(GL_ONE, GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE);
        glDepthMask(GL_FALSE);
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(ps.size() * 6));
        blending(false);
        surface.use();
    }

    // resolve and develop into framebuffer `out`
    void finish(GLuint out, int outW, int outH, double dt) {
        glBindFramebuffer(GL_READ_FRAMEBUFFER, msFbo);
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, hdrFbo);
        glBlitFramebuffer(0, 0, width, height, 0, 0, width, height, GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT, GL_NEAREST);
        glDisable(GL_DEPTH_TEST);
        glDisable(GL_BLEND);
        glBindVertexArray(emptyVao);
        glBindFramebuffer(GL_FRAMEBUFFER, blurFbo);
        glViewport(0, 0, width, height);
        blur.use();
        blur.set("uImage", 0); blur.set("uDepth", 4);
        blur.mat("uInvViewProj", ivp.m.data());
        blur.mat("uPrevViewProj", prevVp.m.data());
        v3 mv = cam.eye - prevEye;
        blur.set("uMove", float(mv.x), float(mv.y), float(mv.z));
        bool cut = !havePrev || norm(mv) > 12.0;
        // a shutter open for a fixed share of a 60th, whatever the frame rate
        blur.set("uAmount", cut ? 0.f : motionBlur * float(std::min(1.0, (1.0 / 60.0) / std::max(dt, 1e-3))));
        bind(0, GL_TEXTURE_2D, hdrTex);
        bind(4, GL_TEXTURE_2D, depTex);
        glDrawArrays(GL_TRIANGLES, 0, 3);
        prevVp = vp;
        prevEye = cam.eye;
        havePrev = true;
        down.use();
        down.set("uImage", 0);
        for (int k = 0; k < BLOOMS; k++) {
            glBindFramebuffer(GL_FRAMEBUFFER, bloomFbo[k]);
            glViewport(0, 0, bw[k], bh[k]);
            bind(0, GL_TEXTURE_2D, k ? bloomTex[k - 1] : blurTex);
            down.set("uTexel", 0.5f / (k ? bw[k - 1] : width), 0.5f / (k ? bh[k - 1] : height));
            down.set("uFirst", k ? 0.f : 1.f);
            glDrawArrays(GL_TRIANGLES, 0, 3);
        }
        up.use();
        up.set("uImage", 0);
        glEnable(GL_BLEND);
        glBlendFunc(GL_ONE, GL_ONE);
        for (int k = BLOOMS - 1; k > 0; k--) {
            glBindFramebuffer(GL_FRAMEBUFFER, bloomFbo[k - 1]);
            glViewport(0, 0, bw[k - 1], bh[k - 1]);
            bind(0, GL_TEXTURE_2D, bloomTex[k]);
            up.set("uTexel", 1.f / bw[k], 1.f / bh[k]);
            glDrawArrays(GL_TRIANGLES, 0, 3);
        }
        glDisable(GL_BLEND);
        glBindFramebuffer(GL_FRAMEBUFFER, out);
        glViewport(0, 0, outW, outH);
        film.use();
        film.set("uImage", 0); film.set("uBloom", 4);
        film.set("uExposure", light.exposure);
        film.set("uVignette", 0.55f);
        film.set("uTime", float(std::fmod(time, 10.0)));
        bind(0, GL_TEXTURE_2D, blurTex);
        bind(4, GL_TEXTURE_2D, bloomTex[0]);
        glDrawArrays(GL_TRIANGLES, 0, 3);
        glBindVertexArray(0);
    }
    void cut() { havePrev = false; }
    static void bind(int unit, GLenum kind, GLuint t) { glActiveTexture(GL_TEXTURE0 + static_cast<GLenum>(unit)); glBindTexture(kind, t); }
    fmat viewProjection() const { return vp; }

private:
    GLuint emptyVao = 0, noiseTex = 0, shadowTex = 0, shadowFbo = 0, partVao = 0, partVbo = 0;
    GLuint msFbo = 0, msCol = 0, msDep = 0, hdrFbo = 0, hdrTex = 0, depTex = 0, blurFbo = 0, blurTex = 0, bloomFbo[BLOOMS] = {}, bloomTex[BLOOMS] = {};
    int bw[BLOOMS] = {}, bh[BLOOMS] = {};
    fmat vp = identity(), ivp = identity(), prevVp = identity(), shadowMat[CASCADES];
    float shadowTexel[CASCADES] = {};
    v3 prevEye;
    bool havePrev = false;

    static void check(const char *what) {
        if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) throw std::runtime_error(std::string("framebuffer incomplete: ") + what);
    }
    void lights(gl::program &p) {
        p.use();
        auto V = [&](const char *n, fvec v) { p.set(n, v.x, v.y, v.z); };
        V("uSun", fv(light.dir)); V("uSunCol", light.sun); V("uZenith", light.zenith); V("uHorizon", light.horizon); V("uGroundCol", light.ground); V("uEye", fv(cam.eye));
        p.set("uFog", light.fog);
        p.set("uTime", float(std::fmod(time, 1000.0)));
        p.set("uNoise", 5);
        bind(5, GL_TEXTURE_2D, noiseTex);
    }
    // tileable noise: r and b smooth hills at two scales, g fine grain, a spare
    void makeNoise() {
        const int N = 512;
        std::vector<std::uint8_t> px(static_cast<std::size_t>(N) * N * 4);
        auto hash = [](int x, int y, int s) {
            std::uint32_t h = static_cast<std::uint32_t>(x) * 374761393u + static_cast<std::uint32_t>(y) * 668265263u + static_cast<std::uint32_t>(s) * 2246822519u;
            h = (h ^ (h >> 13)) * 1274126177u;
            return static_cast<float>((h ^ (h >> 16)) & 0xffff) / 65535.f;
        };
        auto value = [&](float x, float y, int period, int seed) {
            int ix = static_cast<int>(std::floor(x)), iy = static_cast<int>(std::floor(y));
            float fx = x - ix, fy = y - iy;
            fx = fx * fx * (3 - 2 * fx); fy = fy * fy * (3 - 2 * fy);
            auto H = [&](int a, int b) { return hash(((a % period) + period) % period, ((b % period) + period) % period, seed); };
            return (H(ix, iy) * (1 - fx) + H(ix + 1, iy) * fx) * (1 - fy) + (H(ix, iy + 1) * (1 - fx) + H(ix + 1, iy + 1) * fx) * fy;
        };
        for (int y = 0; y < N; y++)
            for (int x = 0; x < N; x++) {
                float c[4] = {};
                int per[4] = {4, 64, 8, 16}, oct[4] = {6, 3, 5, 4};
                for (int k = 0; k < 4; k++) {
                    float amp = 0.5f, sum = 0.f;
                    int p = per[k];
                    for (int o = 0; o < oct[k]; o++) { c[k] += amp * value(float(x) * p / N, float(y) * p / N, p, k * 17 + o); sum += amp; amp *= k == 1 ? 0.8f : 0.52f; p *= 2; }
                    c[k] /= sum;
                }
                for (int k = 0; k < 4; k++) px[(static_cast<std::size_t>(y) * N + x) * 4 + k] = static_cast<std::uint8_t>(std::clamp((c[k] - 0.5f) * 1.5f + 0.5f, 0.f, 1.f) * 255.f);
            }
        glGenTextures(1, &noiseTex);
        glBindTexture(GL_TEXTURE_2D, noiseTex);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, N, N, 0, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
        glGenerateMipmap(GL_TEXTURE_2D);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        GLfloat aniso = 1.f;
        glGetFloatv(0x84FF, &aniso);  // GL_MAX_TEXTURE_MAX_ANISOTROPY
        if (glGetError() == GL_NO_ERROR && aniso > 1.f) glTexParameterf(GL_TEXTURE_2D, 0x84FE, std::min(8.f, aniso));
    }
};

}  // namespace moto
