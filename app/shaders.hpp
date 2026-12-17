// GLSL 330: one surface shader for everything solid (materials picked by vertex), the sky, shadows,
// particles, the HUD and the film at the end (motion blur, bloom, tone mapping)
#pragma once

namespace moto::glsl {

const char *const HEAD = "#version 330 core\n";

// light and sky, shared by the surface shader, the sky and the particles
const char *const LIGHT = R"(
uniform vec3 uSun, uSunCol, uZenith, uHorizon, uGroundCol, uEye;
uniform float uFog, uTime;
uniform sampler2D uNoise;
vec3 skyCol(vec3 d) {
    float h = max(d.z, 0.0);
    vec3 c = mix(uHorizon, uZenith, 1.0 - exp(-h * 3.4));
    float s = max(dot(d, uSun), 0.0);
    c += uSunCol * (0.018 * pow(s, 6.0) + 0.05 * pow(s, 48.0));
    return mix(c, uGroundCol, smoothstep(0.0, -0.12, d.z));
}
vec3 fogged(vec3 c, vec3 rel) {
    float d = length(rel);
    vec3 dir = rel / max(d, 1e-3);
    float f = 1.0 - exp(-pow(d * uFog, 1.15) * exp(-max(uEye.z + rel.z * 0.5, 0.0) * 0.0035));
    vec3 h = skyCol(normalize(vec3(dir.xy, max(dir.z, 0.02))));
    return mix(c, h, f);
}
)";

const char *const SURFACE_VS = R"(
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNor;
layout(location = 2) in vec4 aCol;
layout(location = 3) in vec4 aMat;
layout(location = 4) in vec2 aUv;
layout(location = 5) in vec4 aInst;    // x y z turn
layout(location = 6) in vec4 aInst2;   // scale, random, tallness
uniform mat4 uModel, uViewProj;        // model -> camera-relative world -> clip
uniform int uInstanced;
uniform float uTime;
out vec3 vRel, vNor, vCol, vLocal;
out vec2 vUv;
out vec3 vMat;                         // roughness, metalness, occlusion
flat out int vId;
flat out float vRnd;
void main() {
    vec3 p = aPos, n = aNor;
    vRnd = 0.5;
    if (uInstanced == 1) {
        float c = cos(aInst.w), s = sin(aInst.w);
        p = vec3(p.xy, p.z * aInst2.z) * aInst2.x;
        // the crowns sway a little
        float sway = max(p.z - 1.5, 0.0) * 0.006 * sin(uTime * 1.3 + aInst2.y * 40.0 + p.x);
        p.xy = mat2(c, s, -s, c) * p.xy + sway;
        n.xy = mat2(c, s, -s, c) * n.xy;
        p += aInst.xyz;
        vRnd = aInst2.y;
    }
    vec4 w = uModel * vec4(p, 1.0);
    vRel = w.xyz;
    vNor = mat3(uModel) * n;
    vCol = pow(aCol.rgb, vec3(2.2));
    vMat = vec3(aMat.x / 255.0, aMat.y / 255.0, aMat.w / 255.0);
    vId = int(aMat.z + 0.5);
    vUv = aUv;
    vLocal = aPos;
    gl_Position = uViewProj * w;
}
)";

const char *const SURFACE_FS = R"(
in vec3 vRel, vNor, vCol, vLocal;
in vec2 vUv;
in vec3 vMat;
flat in int vId;
flat in float vRnd;
uniform sampler2DArrayShadow uShadow;
uniform mat4 uShadowMat[3];
uniform float uShadowTexel[3];
uniform sampler2D uAtlas, uScreen;
uniform float uAlpha;                  // the see-through bodywork
uniform float uWorldMask;              // 1: the world (gets motion blur), 0: the bike
uniform float uBrakeLight, uStartS, uTrackLen, uHeat, uSpin;
uniform vec3 uRimSpin;                 // unused spare
out vec4 colour;

float shadowAt(vec3 rel, vec3 n) {
    for (int c = 0; c < 3; c++) {
        vec3 q = (uShadowMat[c] * vec4(rel + n * uShadowTexel[c] * 1.6, 1.0)).xyz;
        if (all(greaterThan(q, vec3(0.01, 0.01, 0.0))) && all(lessThan(q, vec3(0.99, 0.99, 1.0)))) {
            float s = 0.0, t = 1.0 / 2048.0;
            float bias = c == 0 ? 0.0004 : c == 1 ? 0.0007 : 0.0012;
            for (int i = -1; i <= 1; i++)
                for (int j = -1; j <= 1; j++)
                    s += texture(uShadow, vec4(q.xy + vec2(i, j) * t * 1.1, float(c), q.z - bias));
            s /= 9.0;
            if (c == 2) {  // fade out at the far edge
                vec2 e = abs(q.xy - 0.5) * 2.0;
                s = mix(s, 1.0, smoothstep(0.8, 0.98, max(e.x, e.y)));
            }
            return s;
        }
    }
    return 1.0;
}
float ggx(float nh, float a) { float a2 = a * a, d = nh * nh * (a2 - 1.0) + 1.0; return a2 / (3.14159 * d * d); }
float smith(float nl, float nv, float a) { float k = a * 0.5 + 1e-4; return 0.25 / ((nl * (1.0 - k) + k) * (nv * (1.0 - k) + k)); }

void main() {
    vec3 n = normalize(vNor), v = normalize(-vRel);
    vec3 world = vRel + uEye;
    float dist = length(vRel);
    bool back = !gl_FrontFacing;
    vec3 col = vCol;
    float rough = max(vMat.x, 0.03), metal = vMat.y, ao = vMat.z, coat = 0.0, alpha = 1.0, spec = 0.04;
    vec3 glow = vec3(0.0);
    float sss = 0.0;

    if (vId == 15) {                                        // lettering
        float a = texture(uAtlas, vUv).r;
        if (a < 0.45) discard;
    } else if (vId == 1) {                                  // paint under lacquer
        coat = 1.0;
        float flake = texture(uNoise, vLocal.xz * 9.0 + vLocal.y * 5.0).g;
        col *= 0.96 + 0.08 * flake;
    } else if (vId == 3) {                                  // carbon: 2x2 twill under lacquer
        vec2 q = vec2(vLocal.x + vLocal.y * 0.6, vLocal.z + vLocal.y * 0.6) * 260.0;
        float tw = step(0.5, fract((floor(q.x) + floor(q.y) * 1.0) * 0.25));
        float fade = clamp(1.6 - dist * 0.25, 0.0, 1.0);
        col *= 1.0 + fade * (tw * 0.9 - 0.35);
        coat = 0.8;
    } else if (vId == 4) {                                  // tyres: grooves cut in the tread (uv: round, across)
        float across = vUv.y, round_ = vUv.x;
        float g = abs(fract(round_ * 13.0 + abs(across) * 2.6 * sign(across)) - 0.5);
        float cut = smoothstep(0.032, 0.015, g) * smoothstep(0.16, 0.22, abs(across)) * smoothstep(0.98, 0.9, abs(across)) * (1.0 - uSpin);
        col *= 1.0 - 0.7 * cut;
        col *= 0.85 + 0.3 * texture(uNoise, vec2(round_ * 7.0, across)).g;
        rough = mix(rough, 0.95, cut);
    } else if (vId == 5 || vId == 16) {                     // asphalt: uv is metres to the right and along
        vec2 w = world.xy;
        float near = exp(-dist * 0.035);
        float grain = texture(uNoise, w * 0.9).g, mid = texture(uNoise, w * 0.06).r, big = texture(uNoise, w * 0.008).b;
        float fine = texture(uNoise, w * 4.1).g;
        col *= 0.78 + 0.30 * mid + 0.26 * (big - 0.5);
        col *= mix(1.0, 0.70 + 0.60 * mix(grain, fine, 0.6), near * 0.9 + 0.1);
        rough = 0.86 - 0.12 * mid;
        n = normalize(n + near * 0.22 * vec3(fine - 0.5, grain - 0.5, 0.0));
        if (vId == 5) {
            float lat = vUv.x, s = vUv.y, half_ = vMat.y * 16.0, line = (vMat.x - 0.5) * 16.0;
            metal = 0.0;
            rough = 0.84 - 0.12 * mid;
            // rubber laid down along the fast line
            float rub = exp(-pow((lat - line) / 1.25, 2.0)) * (0.55 + 0.45 * texture(uNoise, vec2(lat * 0.35, s * 0.004)).r);
            col *= 1.0 - 0.42 * rub * vMat.z;
            rough -= 0.12 * rub;
            // resurfacing joints
            float joint = smoothstep(0.035, 0.0, abs(lat - 0.15 - 0.1 * sin(s * 0.013)));
            col *= 1.0 - 0.35 * joint * near;
            ao = 1.0;
            // the edge lines, worn
            float e = half_ - abs(lat), aa = fwidth(lat) + 0.004;
            float worn = 0.72 + 0.28 * mid;
            float wl = smoothstep(0.10 - aa, 0.10, e) * (1.0 - smoothstep(0.24, 0.24 + aa, e));
            // start line and grid boxes
            float d = mod(s - uStartS + uTrackLen * 0.5, uTrackLen) - uTrackLen * 0.5;
            float sa = fwidth(s) + 0.004;
            if (abs(d) < 0.6 && e > 0.3) {
                vec2 q = floor(vec2((lat + 50.0) / 0.4, (d + 0.6) / 0.4));
                wl = max(wl, mod(q.x + q.y, 2.0));
            }
            if (d < -8.0 && d > -120.0) {
                float row = floor((-d - 8.0) / 9.0), inRow = fract((-d - 8.0) / 9.0) * 9.0;
                float slot = mod(floor((lat + 6.0) / 4.0), 3.0), x = abs(fract((lat + 6.0) / 4.0) - 0.5) * 4.0;
                float shift = slot * 2.4;
                float y = abs(inRow - 1.0 - shift * 0.9);
                if (abs(lat) < 6.0) wl = max(wl, (1.0 - smoothstep(0.06, 0.06 + sa, y)) * (1.0 - smoothstep(0.75, 0.80, x)));
            }
            col = mix(col, vec3(0.74, 0.74, 0.71) * worn, wl * 0.9);
            rough = mix(rough, 0.55, wl);
        }
    } else if (vId == 6 || vId == 17) {                     // grass near the track, land further off
        vec2 w = world.xy;
        float a = texture(uNoise, w * 0.011).r, b = texture(uNoise, w * 0.083).b, c = texture(uNoise, w * 0.9).g, d = texture(uNoise, w * 3.3).g;
        float near = exp(-dist * 0.03);
        col *= 0.62 + 0.55 * a + 0.35 * (b - 0.4);
        vec2 wr = vec2(w.x * 0.8 - w.y * 0.6, w.x * 0.6 + w.y * 0.8);
        float e2 = texture(uNoise, wr * 0.0047).b;
        col *= 0.82 + 0.36 * e2;
        col = mix(col, col * vec3(1.30, 1.10, 0.72), smoothstep(0.40, 0.75, b * 0.45 + e2 * 0.6));   // dry patches
        col *= mix(1.0, 0.55 + 0.9 * mix(c, d, 0.6), 0.25 + 0.75 * near);
        if (vId == 6) {                                     // mown in stripes
            float st = smoothstep(-0.2, 0.2, sin(vUv.y * 0.42)) - 0.5;
            col *= 1.0 + 0.13 * st;
        } else {
            float steep = 1.0 - n.z;
            vec3 rock = vec3(0.23, 0.20, 0.16) * (0.6 + 0.8 * c);
            col = mix(col, rock, smoothstep(0.22, 0.42, steep + 0.08 * (c - 0.5)));
        }
        n = normalize(n + near * vec3(c - 0.5, d - 0.5, 0.0) * 0.9);
        rough = 0.95; spec = 0.02; sss = 0.25;
        ao *= mix(1.0, 0.65 + 0.5 * d, near);
    } else if (vId == 7) {                                  // kerbs: red and white, uv along in metres
        float st = step(0.5, fract(vUv.y / 3.0));
        col = mix(vec3(0.72, 0.71, 0.68), vec3(0.52, 0.030, 0.022), st);
        float g = texture(uNoise, world.xy * 0.7).g, m = texture(uNoise, world.xy * 0.11).r;
        col *= 0.68 + 0.26 * g + 0.22 * m;
        col *= 1.0 - 0.45 * smoothstep(0.35, 0.75, m) * 0.6;                                        // rubber and dirt
        n = normalize(n + vec3(0.0, 0.0, 0.0));
        rough = 0.6;
    } else if (vId == 12) {                                 // gravel trap
        vec2 w = world.xy;
        float a = texture(uNoise, w * 1.7).g, b = texture(uNoise, w * 5.3).g, c = texture(uNoise, w * 0.05).r;
        float near = exp(-dist * 0.04);
        col *= 0.72 + 0.3 * c + near * 0.85 * (mix(a, b, 0.6) - 0.5);
        n = normalize(n + near * 1.6 * vec3(a - 0.5, b - 0.5, 0.0));
        ao *= 1.0 - near * 0.5 * smoothstep(0.55, 0.3, b);
        rough = 0.92;
    } else if (vId == 11) {                                 // leaves
        float a = texture(uNoise, vLocal.xz * 0.35 + vLocal.y * 0.23 + vRnd).g, b = texture(uNoise, vLocal.xz * 0.09 + vRnd * 3.0).r;
        col *= 0.55 + 0.95 * a * (0.5 + b);
        col = mix(col, col * vec3(1.35, 1.15, 0.6), vRnd * 0.45);
        n = normalize(n + 1.1 * vec3(a - 0.5, b - 0.5, a - b));
        ao *= 0.45 + 0.75 * a;
        rough = 0.85; spec = 0.025; sss = 0.45;
    } else if (vId == 10) {                                 // leather: fine grain, seams come from the mesh
        float g = texture(uNoise, vUv * vec2(3.0, 9.0)).g;
        n = normalize(n + exp(-dist * 0.5) * 0.35 * vec3(g - 0.5, 0.5 - g, g - 0.5));
        col *= 0.9 + 0.2 * g;
        spec = 0.045;
    } else if (vId == 13) {                                 // brake discs: turned steel, drilled
        float r = length(vLocal.xz), a = atan(vLocal.z, vLocal.x);
        float ring = fract(r * 900.0);
        col *= 0.9 + 0.12 * ring;
        float hole = 0.0;
        for (int k = 0; k < 3; k++) {
            float ro = 0.126 + 0.012 * float(k), seg = 6.2832 / 20.0, t = mod(a + float(k) * 0.11, seg) - seg * 0.5;
            hole = max(hole, smoothstep(0.0042, 0.0034, length(vec2(t * ro, r - ro))));
        }
        col *= 1.0 - 0.85 * hole * (1.0 - uSpin);
        metal = 1.0;
        glow += vec3(1.6, 0.28, 0.04) * uHeat * uHeat * 2.0;
    } else if (vId == 14) {                                 // the dash
        glow = texture(uScreen, vUv).rgb * 1.6;
        col = vec3(0.01); rough = 0.15;
    } else if (vId == 9) {                                  // lamps: the red ones brighten with the brakes
        float k = vCol.r > 0.3 && vCol.g < 0.1 ? mix(0.5, 5.0, uBrakeLight) : 3.0;
        glow = col * k;
    } else if (vId == 19) {                                 // hot metal
        glow = vec3(1.9, 0.42, 0.06) * uHeat * uHeat * vMat.z;
    } else if (vId == 18) {                                 // people in the stands
        vec2 q = floor(vUv * vec2(1.0, 1.0)), f = fract(vUv);
        float h1 = fract(sin(dot(q, vec2(12.98, 78.2))) * 43758.5), h2 = fract(h1 * 91.7), h3 = fract(h2 * 57.3);
        vec3 shirt = mix(vec3(h1, h2, h3), vec3(0.62, 0.03, 0.03), step(0.55, h3)) * 0.8;
        float head = smoothstep(0.17, 0.13, length((f - vec2(0.5, 0.78)) * vec2(1.0, 1.0)));
        float body = step(abs(f.x - 0.5), 0.30) * step(f.y, 0.62) * step(0.12, f.y);
        float there = step(0.16, h2);
        col = mix(col, shirt, body * there);
        col = mix(col, vec3(0.42, 0.26, 0.18), head * there);
        rough = 0.9;
    } else if (vId == 8) {                                  // glass
        coat = 1.0; alpha = 0.20; rough = 0.05;
    }

    if (back) {
        n = -n;
        if (vId == 1 || vId == 3) { col = vec3(0.012); coat = 0.0; rough = 0.8; ao *= 0.5; }
    }
    float nv = max(dot(n, v), 1e-3), nl = max(dot(n, uSun), 0.0);
    vec3 h = normalize(uSun + v);
    float nh = max(dot(n, h), 0.0), vh = max(dot(v, h), 0.0);
    vec3 f0 = mix(vec3(spec), col, metal), diff = col * (1.0 - metal);
    float sh = shadowAt(vRel, normalize(vNor) * (back ? -1.0 : 1.0));
    float a = rough * rough;
    vec3 F = f0 + (1.0 - f0) * pow(1.0 - vh, 5.0);
    vec3 direct = (diff / 3.14159 + F * ggx(nh, a) * smith(nl, nv, a)) * nl;
    if (sss > 0.0) direct += diff / 3.14159 * sss * (0.35 * max(dot(-v, uSun), 0.0) + 0.4 * max(0.0, 0.5 - 0.5 * dot(n, uSun)));
    vec3 c = direct * uSunCol * sh;
    // the sky and the ground around, and their reflection
    vec3 up = mix(uHorizon, uZenith, 0.55) * 1.05, amb = mix(uGroundCol * 0.75, up, n.z * 0.5 + 0.5);
    float occl = ao * mix(0.72, 1.0, sh);
    c += diff * amb * occl;
    vec3 r = reflect(-v, n);
    vec3 env = mix(skyCol(r), amb, clamp(rough * 1.15, 0.0, 1.0));
    float fr = pow(1.0 - nv, 5.0);
    vec3 Fe = f0 + (max(vec3(1.0 - rough), f0) - f0) * fr;
    c += env * Fe * occl * (metal > 0.5 ? 1.0 : 0.9);
    if (coat > 0.0) {
        float fc = (0.04 + 0.96 * fr) * coat;
        c = c * (1.0 - fc) + skyCol(r) * fc * occl;
        c += uSunCol * sh * ggx(nh, 0.0035) * smith(nl, nv, 0.0035) * nl * 0.04 * coat;
        c += uSunCol * sh * ggx(nh, 0.04) * smith(nl, nv, 0.04) * nl * 0.02 * coat;
    }
    if (vId == 8) alpha = clamp(alpha + fr * 0.8, 0.0, 1.0);
    c = fogged(c + glow, vRel);
    if (vId == 14) c = glow + c * 0.2;
    colour = vec4(c, uWorldMask);
    if (uAlpha < 1.0 || vId == 8) colour.a = vId == 8 ? alpha * uAlpha : mix(uAlpha, min(1.0, uAlpha * 3.5), pow(1.0 - nv, 2.5));
}
)";

const char *const DEPTH_FS = R"(
in vec3 vRel, vNor, vCol, vLocal;
in vec2 vUv;
in vec3 vMat;
flat in int vId;
flat in float vRnd;
void main() { if (vId == 8 || vId == 15) discard; }
)";

// a triangle over the whole screen
const char *const SCREEN_VS = R"(
out vec2 vUv;
void main() {
    vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2);
    vUv = p;
    gl_Position = vec4(p * 2.0 - 1.0, 1.0, 1.0);
}
)";

const char *const SKY_FS = R"(
in vec2 vUv;
uniform mat4 uInvViewProj;
out vec4 colour;
void main() {
    vec4 f = uInvViewProj * vec4(vUv * 2.0 - 1.0, 1.0, 1.0);
    vec3 d = normalize(f.xyz / f.w);
    vec3 c = skyCol(d);
    float s = dot(d, uSun);
    c += uSunCol * 14.0 * smoothstep(0.99990, 0.99997, s);
    if (d.z > 0.012) {                                      // clouds on two sheets, lit from the sun's side
        vec2 q = d.xy / (d.z + 0.06), w = vec2(uTime * 0.0012, uTime * 0.0005);
        float a = texture(uNoise, q * 0.045 + w).r * 0.55 + texture(uNoise, q * 0.14 + w * 1.7).b * 0.3 + texture(uNoise, q * 0.41 + w * 2.6).r * 0.15;
        float den = smoothstep(0.46, 0.68, a);
        vec2 ts = uSun.xy * 0.22;
        float lit = texture(uNoise, (q + ts) * 0.045 + w).r * 0.55 + texture(uNoise, (q + ts) * 0.14 + w * 1.7).b * 0.3 + texture(uNoise, (q + ts) * 0.41 + w * 2.6).r * 0.15;
        float shade = clamp(0.62 + (a - lit) * 3.2, 0.25, 1.15);
        vec3 cl = uHorizon * 0.55 + uSunCol * (0.20 * shade + 0.10 * pow(max(s, 0.0), 10.0));
        c = mix(c, cl, den * smoothstep(0.012, 0.16, d.z) * 0.85);
    }
    colour = vec4(c, 1.0);
}
)";

const char *const PART_VS = R"(
layout(location = 0) in vec4 aPos;     // camera-relative, size
layout(location = 1) in vec4 aCol;     // linear, alpha (< 0: glowing, added)
layout(location = 2) in vec2 aCorner;
uniform mat4 uViewProj;
uniform vec3 uRight, uUp;
out vec2 vC;
out vec4 vCol;
out vec3 vRel;
void main() {
    vec3 p = aPos.xyz + (uRight * aCorner.x + uUp * aCorner.y) * aPos.w;
    vC = aCorner;
    vCol = aCol;
    vRel = p;
    gl_Position = uViewProj * vec4(p, 1.0);
}
)";
const char *const PART_FS = R"(
in vec2 vC;
in vec4 vCol;
in vec3 vRel;
out vec4 colour;
void main() {
    float r = length(vC);
    if (r > 1.0) discard;
    if (vCol.a < 0.0) { colour = vec4(vCol.rgb * (1.0 - r * r), 0.0); return; }   // premultiplied: no alpha adds light
    float a = vCol.a * smoothstep(1.0, 0.1, r) * (0.6 + 0.6 * texture(uNoise, vC * 0.12 + vCol.rg).r);
    vec3 c = fogged(vCol.rgb * (uSunCol * 0.28 + mix(uHorizon, uZenith, 0.5)), vRel);
    colour = vec4(c * a, a);
}
)";

// the film: motion blur from the camera's movement, bloom, exposure and tone
const char *const BLUR_FS = R"(
in vec2 vUv;
uniform sampler2D uImage, uDepth;
uniform mat4 uInvViewProj, uPrevViewProj;  // both camera-relative
uniform vec3 uMove;                        // how far the camera came since the last frame
uniform float uAmount;
out vec4 colour;
void main() {
    vec4 c = texture(uImage, vUv);
    float z = texture(uDepth, vUv).r;
    vec4 q = uInvViewProj * vec4(vec3(vUv, z) * 2.0 - 1.0, 1.0);
    vec4 p = uPrevViewProj * vec4(q.xyz / q.w + uMove, 1.0);
    vec2 was = p.xy / p.w * 0.5 + 0.5, d = (vUv - was) * uAmount;
    float l = length(d);
    if (c.a < 0.5 || uAmount <= 0.0 || p.w <= 0.0 || l < 0.0008) { colour = vec4(c.rgb, 1.0); return; }
    d *= min(1.0, 0.045 / l);
    vec3 sum = c.rgb;
    float n = 1.0, j = fract(sin(dot(gl_FragCoord.xy, vec2(12.9898, 78.233))) * 43758.5453);
    for (int i = 1; i <= 9; i++) {
        vec4 s = texture(uImage, vUv - d * ((float(i) - j) / 9.0));
        float w = step(0.5, s.a);          // the bike stays sharp and does not smear into the road
        sum += s.rgb * w;
        n += w;
    }
    colour = vec4(sum / n, 1.0);
}
)";
const char *const DOWN_FS = R"(
in vec2 vUv;
uniform sampler2D uImage;
uniform vec2 uTexel;
uniform float uFirst;
out vec4 colour;
void main() {
    vec3 c = vec3(0.0);
    for (int i = 0; i < 4; i++) {
        vec2 o = vec2(i % 2 == 0 ? -1.0 : 1.0, i < 2 ? -1.0 : 1.0) * uTexel;
        vec3 s = texture(uImage, vUv + o).rgb;
        if (uFirst > 0.5) { s = min(s, vec3(24.0)); float l = max(max(s.r, s.g), s.b); s *= max(l - 1.1, 0.0) / max(l, 1e-4); }
        c += s * 0.25;
    }
    colour = vec4(c, 1.0);
}
)";
const char *const UP_FS = R"(
in vec2 vUv;
uniform sampler2D uImage;
uniform vec2 uTexel;
out vec4 colour;
void main() {
    vec3 c = texture(uImage, vUv).rgb * 4.0;
    for (int i = 0; i < 4; i++) {
        vec2 o = vec2(i % 2 == 0 ? -1.0 : 1.0, i < 2 ? -1.0 : 1.0) * uTexel;
        c += texture(uImage, vUv + o).rgb + 2.0 * texture(uImage, vUv + vec2(i < 2 ? o.x : 0.0, i < 2 ? 0.0 : o.y)).rgb;
    }
    colour = vec4(c / 16.0, 1.0);
}
)";
const char *const FILM_FS = R"(
in vec2 vUv;
uniform sampler2D uImage, uBloom;
uniform float uExposure, uTime, uVignette;
out vec4 colour;
vec3 aces(vec3 x) { return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0); }
void main() {
    vec3 c = texture(uImage, vUv).rgb + texture(uBloom, vUv).rgb * 0.10;
    vec2 q = vUv - 0.5;
    c *= uExposure * (1.0 - uVignette * dot(q, q));
    c = aces(c);
    c = pow(c, vec3(1.0 / 2.2));
    float g = fract(sin(dot(gl_FragCoord.xy + fract(uTime) * 61.0, vec2(12.9898, 78.233))) * 43758.5453);
    colour = vec4(c + (g - 0.5) * 0.012, 1.0);
}
)";

const char *const HUD_VS = R"(
layout(location = 0) in vec2 aPos;
layout(location = 1) in vec2 aUv;
layout(location = 2) in vec4 aCol;
uniform vec2 uScreen;
out vec2 vUv;
out vec4 vCol;
void main() {
    vUv = aUv;
    vCol = aCol;
    gl_Position = vec4(aPos.x / uScreen.x * 2.0 - 1.0, 1.0 - aPos.y / uScreen.y * 2.0, 0.0, 1.0);
}
)";
const char *const HUD_FS = R"(
in vec2 vUv;
in vec4 vCol;
uniform sampler2D uAtlas;
out vec4 colour;
void main() { colour = vec4(vCol.rgb, vCol.a * (vUv.x < 0.0 ? 1.0 : texture(uAtlas, vUv).r)); }
)";

}  // namespace moto::glsl
