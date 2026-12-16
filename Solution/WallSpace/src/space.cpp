// 宇宙とブラックホール (ソフトウェア描画)
//  - 背景: 天の川と星雲を重力レンズで歪めて一度だけ焼き込む (毎フレームは memcpy のみ)
//  - 降着円盤: 画素ごとに「円盤上の位置」を事前計算し、差動回転するノイズで毎フレーム明るさだけ変える
//    奥側は重力レンズで頭上にアーチを描く。ドップラー効果で近づく側が明るく青白い
//  - 星: 重力レンズで位置が曲がり、またたく
//  - クリック: 塵を投げ込む。光の尾を引いて渦を巻き、ホライズンに落ちる
//  - ブルーム: 円盤周辺だけを 1/4 解像度でぼかし、3 フレームに 1 回だけ更新
#include "effect.h"
#include <cstring>

namespace {
const float kTilt = 0.32f;
const float kPi = 3.14159265f;

inline uint32_t Hash(uint32_t x, uint32_t y, uint32_t seed) {
    x = x * 374761393u + y * 668265263u + seed * 2246822519u;
    x = (x ^ (x >> 13)) * 1274126177u;
    return x ^ (x >> 16);
}
inline float Smooth(float a, float b, float x) {
    float t = std::min(1.f, std::max(0.f, (x - a) / (b - a)));
    return t * t * (3 - 2 * t);
}
// 値ノイズ。wrapX > 0 なら x 方向に周期的 (円盤の周方向に継ぎ目を出さないため)
float VNoise(float x, float y, uint32_t seed, int wrapX) {
    int xi = (int)std::floor(x), yi = (int)std::floor(y);
    float fx = x - xi, fy = y - yi;
    fx = fx * fx * (3 - 2 * fx); fy = fy * fy * (3 - 2 * fy);
    auto h = [&](int a, int b) {
        if (wrapX) a = ((a % wrapX) + wrapX) % wrapX;
        return (Hash((uint32_t)a, (uint32_t)b, seed) & 0xFFFF) / 65535.f;
    };
    float a = h(xi, yi), b = h(xi + 1, yi), c = h(xi, yi + 1), d = h(xi + 1, yi + 1);
    return (a + (b - a) * fx) + ((c + (d - c) * fx) - (a + (b - a) * fx)) * fy;
}
float Fbm(float x, float y, int oct, uint32_t seed, int wrapX = 0) {
    float s = 0, amp = 0.5f, norm = 0;
    for (int i = 0; i < oct; i++) {
        s += amp * VNoise(x, y, seed + i * 17, wrapX);
        norm += amp; amp *= 0.5f; x *= 2; y *= 2; wrapX *= 2;
    }
    return s / norm;
}
struct V3 { float r, g, b; };
inline V3 Mix(V3 a, V3 b, float t) { return {a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t}; }
// 温度 t (0=冷たい 1=高温) → 黒体放射風の色
V3 Temp(float t) {
    static const V3 c[5] = {{0.45f, 0.07f, 0.05f}, {1.0f, 0.38f, 0.10f}, {1.0f, 0.74f, 0.40f}, {1.0f, 0.93f, 0.82f}, {0.78f, 0.88f, 1.0f}};
    t = std::min(0.9999f, std::max(0.f, t)) * 4;
    int i = (int)t;
    return Mix(c[i], c[i + 1], t - i);
}
inline void AddPx(uint32_t& p, int r, int g, int b) {
    int B = std::min(255, (int)(p & 255) + b), G = std::min(255, (int)((p >> 8) & 255) + g),
        R = std::min(255, (int)((p >> 16) & 255) + r);
    p = (R << 16) | (G << 8) | B;
}

class Space : public Effect {
    Buffer b;
    Rng rng;
    std::vector<uint32_t> bg;
    float scale = 1.f, unit = 1.f, cx = 0, cy = 0, rs = 1, kk = 0.25f, GM = 1, time = 0, rin = 1, rout = 1;
    float toneLut[4096];

    // 降着円盤の画素
    struct DP { uint32_t idx; uint16_t ri; float ph, om, r, g, b; };
    std::vector<DP> disc;
    enum { TR = 256, TP = 1024 };
    std::vector<float> tex;

    struct Star { float x, y, br, ph, cr, cg, cb; };
    std::vector<Star> stars;
    struct Dust { float u, v, vu, vv, tint, life; };
    std::vector<Dust> dust;
    size_t dnext = 0;

    // ブルーム
    int rx0 = 0, ry0 = 0, rw = 0, rh = 0, sw = 0, sh = 0, frame = 0;
    std::vector<float> small, tmp;
    std::vector<uint32_t> bloom;
    std::vector<int> bx0, bx1; std::vector<float> bfx;

    // 重力レンズ: 見かけの位置 ρ' = ρ + k/ρ (主像)。ρ < √k の光源は見えない
    bool Lens(float dx, float dy, float& ox, float& oy) const {
        float r2 = dx * dx + dy * dy, r = std::sqrt(r2);
        if (r < std::sqrt(kk)) return false;
        float f = 1.f + kk / r2;
        ox = dx * f; oy = dy * f;
        return true;
    }
    // 逆変換: 見かけの位置 → 元の位置
    bool Unlens(float dx, float dy, float& sx, float& sy) const {
        float rp2 = dx * dx + dy * dy, rp = std::sqrt(rp2);
        float disc2 = rp2 - 4 * kk;
        if (disc2 < 0) return false;
        float r = (rp + std::sqrt(disc2)) * 0.5f, f = r / rp;
        sx = dx * f; sy = dy * f;
        return true;
    }

    void BuildBackground() {
        bg.assign((size_t)b.w * b.h, 0u);
        const float inv = 1.f / b.h;
        const float ba = 0.55f, bs = std::sin(ba), bc = std::cos(ba);  // 天の川の傾き
        for (int y = 0; y < b.h; y++)
            for (int x = 0; x < b.w; x++) {
                float dx = x + 0.5f - cx, dy = y + 0.5f - cy, sx, sy;
                if (!Unlens(dx, dy, sx, sy) || std::sqrt(dx * dx + dy * dy) < rs) continue;  // ホライズン内は黒
                float X = (cx + sx) * inv * 2.4f, Y = (cy + sy) * inv * 2.4f;
                float t = ((cx + sx) * bs - (cy + sy) * bc) * inv;  // 天の川の帯からの距離
                float band = std::exp(-t * t / 0.07f);
                float n1 = Fbm(X * 1.6f, Y * 1.6f, 5, 11), n2 = Fbm(X * 3.1f + 7, Y * 3.1f, 4, 23);
                float cloud = Smooth(0.38f, 0.78f, n1) * (0.25f + 0.75f * band);
                float lanes = 1.f - 0.65f * Smooth(0.5f, 0.75f, Fbm(X * 4.f, Y * 4.f + 3, 4, 41)) * band;  // 暗黒星雲
                V3 c = Mix(Mix({0.05f, 0.10f, 0.38f}, {0.07f, 0.45f, 0.50f}, n2), {0.62f, 0.13f, 0.42f}, Smooth(0.45f, 0.8f, n2) * 0.8f);
                float I = (cloud * 0.55f + band * 0.10f * n1) * lanes;
                float glow = 0.012f;
                float r = (c.r * I + glow * 0.5f) * 255, g = (c.g * I + glow * 0.7f) * 255, bl = (c.b * I + glow) * 255;
                bg[(size_t)y * b.w + x] = ((int)std::min(255.f, r) << 16) | ((int)std::min(255.f, g) << 8) | (int)std::min(255.f, bl);
            }
        // 細かな星 (背景に焼き込み)。レンズで歪む
        int n = b.w * b.h / 300;
        for (int i = 0; i < n; i++) {
            float x = rng.range(0, (float)b.w), y = rng.range(0, (float)b.h), ox, oy;
            if (!Lens(x - cx, y - cy, ox, oy)) continue;
            float br = std::pow(rng.f(), 3.f);
            int v = (int)(40 + 150 * br), px = (int)(cx + ox), py = (int)(cy + oy);
            if ((unsigned)px < (unsigned)b.w && (unsigned)py < (unsigned)b.h) AddPx(bg[(size_t)py * b.w + px], v, v, (int)(v * 1.1f));
        }
        // フォトンリング (レンズ像の縁)
        for (int y = (int)(cy - rs * 1.3f); y <= (int)(cy + rs * 1.3f); y++)
            for (int x = (int)(cx - rs * 1.3f); x <= (int)(cx + rs * 1.3f); x++) {
                if ((unsigned)x >= (unsigned)b.w || (unsigned)y >= (unsigned)b.h) continue;
                float d = std::hypot(x + 0.5f - cx, y + 0.5f - cy);
                if (d < rs * 0.995f) { bg[(size_t)y * b.w + x] = 0; continue; }
                float g = 0.8f * std::exp(-((d - rs * 1.008f) * (d - rs * 1.008f)) / (2 * (0.007f * rs) * (0.007f * rs)));
                float halo = 0.35f * std::exp(-(d - rs) / (0.25f * rs));
                AddPx(bg[(size_t)y * b.w + x], (int)(255 * (0.9f * g + halo * 0.5f)), (int)(255 * (0.75f * g + halo * 0.35f)), (int)(255 * (0.5f * g + halo * 0.25f)));
            }
    }

    void BuildDisc() {
        // 周方向に流れる筋状のノイズ (極座標テクスチャ)。渦巻きの腕も足す
        tex.assign((size_t)TR * TP, 1.f);
        for (int i = 0; i < TR; i++)
            for (int j = 0; j < TP; j++) {
                float a = (float)j / TP;
                float n = Fbm(a * 24, i * 0.045f, 5, 3, 24);                        // 細い筋
                float m = Fbm(a * 6 + i * 0.012f, i * 0.02f, 3, 9, 6);              // 大きなむら
                float arm = 0.5f + 0.5f * std::sin(2 * kPi * (a * 2 + i * 0.006f)); // 2 本腕
                float v = 0.25f + 1.5f * n * (0.55f + 0.9f * m) + 0.35f * arm;
                tex[(size_t)i * TP + j] = std::max(0.08f, v);
            }
        const float lr = std::log(rout / rin);
        int x0 = std::max(0, (int)(cx - rout * 1.03f)), x1 = std::min(b.w - 1, (int)(cx + rout * 1.03f));
        int y0 = std::max(0, (int)(cy - rout * kTilt * 1.12f - rs * 0.3f)), y1 = std::min(b.h - 1, (int)(cy + rout * kTilt * 1.06f));
        rx0 = x0; ry0 = y0; rw = x1 - x0 + 1; rh = y1 - y0 + 1;
        const float cosE = std::sqrt(1.f - kTilt * kTilt);
        for (int y = y0; y <= y1; y++)
            for (int x = x0; x <= x1; x++) {
                float dx = x + 0.5f - cx, dy = y + 0.5f - cy, u = dx, v = dy / kTilt, mag = 1.f;
                if (dy < 0) {  // 奥側は重力レンズでアーチ状に持ち上がる。赤道付近は直接像と滑らかにつなぐ
                    float sx, sy;
                    if (!Unlens(dx, dy, sx, sy)) continue;
                    float w = Smooth(0.f, 0.45f * rs, -dy);
                    u = dx + (sx - dx) * w; v = (dy + (sy - dy) * w) / kTilt; mag = 1.f + 0.25f * w;
                }
                float r = std::hypot(u, v);
                if (r < rin * 0.9f || r > rout * 1.05f) continue;
                float edge = Smooth(rin * 0.97f, rin * 1.22f, r) * (1.f - Smooth(rout * 0.45f, rout, r));
                if (edge <= 0.002f) continue;
                float I = std::pow(rin / r, 1.75f) * edge * mag;
                float beam = u / r * cosE * 0.33f;                         // ドップラー: 近づく側 (右) が明るい
                I *= std::pow(1.f + beam, 2.2f);
                float t = std::pow(rin / r, 0.62f) * (1.f + 0.28f * beam);  // 温度 (近づく側は青寄り)
                V3 c = Temp(t * 0.95f - 0.02f);
                float exposure = 0.95f;
                DP d;
                d.idx = (uint32_t)y * b.w + x;
                d.ri = (uint16_t)std::min(TR - 1.f, std::log(std::max(r, rin) / rin) / lr * (TR - 1));
                d.ph = std::atan2(v, u) / (2 * kPi) + 1.f;
                d.om = 0.5f * std::sqrt(GM / (r * r * r)) / (2 * kPi);   // 差動回転 (回/秒)
                d.r = c.r * I * exposure; d.g = c.g * I * exposure; d.b = c.b * I * exposure;
                disc.push_back(d);
            }
    }

    void BuildBloom() {
        sw = std::max(2, rw / 4); sh = std::max(2, rh / 4);
        small.assign((size_t)sw * sh * 3, 0.f); tmp = small;
        bloom.assign((size_t)rw * rh, 0u);
        bx0.resize(rw); bx1.resize(rw); bfx.resize(rw);
        for (int i = 0; i < rw; i++) {
            float f = (i + 0.5f) / 4.f - 0.5f; int i0 = (int)std::floor(f);
            bfx[i] = f - i0; bx0[i] = std::min(sw - 1, std::max(0, i0)); bx1[i] = std::min(sw - 1, std::max(0, i0 + 1));
        }
    }

    void UpdateBloom() {
        std::fill(small.begin(), small.end(), 0.f);
        for (int j = 0; j < sh; j++)
            for (int i = 0; i < sw; i++) {
                float s[3] = {0, 0, 0};
                for (int yy = 0; yy < 4; yy += 2)
                    for (int xx = 0; xx < 4; xx += 2) {
                        int X = rx0 + i * 4 + xx, Y = ry0 + j * 4 + yy;
                        if (X >= b.w || Y >= b.h) continue;
                        uint32_t p = b.px[(size_t)Y * b.w + X];
                        s[0] += (p >> 16) & 255; s[1] += (p >> 8) & 255; s[2] += p & 255;
                    }
                float* o = &small[((size_t)j * sw + i) * 3];
                for (int c = 0; c < 3; c++) o[c] = std::max(0.f, s[c] * 0.25f - 70.f);  // 明るい部分だけを抽出
            }
        for (int pass = 0; pass < 3; pass++) {  // 箱ぼかしを 3 回 ≒ ガウス
            const int R = 5;
            for (int j = 0; j < sh; j++)
                for (int c = 0; c < 3; c++) {
                    float acc = 0;
                    for (int i = -R; i <= R; i++) acc += small[((size_t)j * sw + std::min(sw - 1, std::max(0, i))) * 3 + c];
                    for (int i = 0; i < sw; i++) {
                        tmp[((size_t)j * sw + i) * 3 + c] = acc / (2 * R + 1);
                        acc += small[((size_t)j * sw + std::min(sw - 1, i + R + 1)) * 3 + c] - small[((size_t)j * sw + std::max(0, i - R)) * 3 + c];
                    }
                }
            for (int i = 0; i < sw; i++)
                for (int c = 0; c < 3; c++) {
                    float acc = 0;
                    for (int j = -R; j <= R; j++) acc += tmp[((size_t)std::min(sh - 1, std::max(0, j)) * sw + i) * 3 + c];
                    for (int j = 0; j < sh; j++) {
                        small[((size_t)j * sw + i) * 3 + c] = acc / (2 * R + 1);
                        acc += tmp[((size_t)std::min(sh - 1, j + R + 1) * sw + i) * 3 + c] - tmp[((size_t)std::max(0, j - R) * sw + i) * 3 + c];
                    }
                }
        }
        const float gain = 1.5f;
        for (int Y = 0; Y < rh; Y++) {
            float f = (Y + 0.5f) / 4.f - 0.5f; int j0 = (int)std::floor(f); float ty = f - j0;
            int ja = std::min(sh - 1, std::max(0, j0)), jb = std::min(sh - 1, std::max(0, j0 + 1));
            uint32_t* out = &bloom[(size_t)Y * rw];
            for (int X = 0; X < rw; X++) {
                float tx = bfx[X]; int ia = bx0[X], ib = bx1[X];
                int ch[3];
                for (int c = 0; c < 3; c++) {
                    float a = small[((size_t)ja * sw + ia) * 3 + c], bb = small[((size_t)ja * sw + ib) * 3 + c];
                    float cc = small[((size_t)jb * sw + ia) * 3 + c], dd = small[((size_t)jb * sw + ib) * 3 + c];
                    float top = a + (bb - a) * tx, bot = cc + (dd - cc) * tx;
                    ch[c] = std::min(255, (int)((top + (bot - top) * ty) * gain));
                }
                out[X] = (ch[0] << 16) | (ch[1] << 8) | ch[2];
            }
        }
    }

    void DrawDustStreak(const Dust& d) {
        auto project = [&](float u, float v, float& x, float& y) {
            x = u; y = v * kTilt;
            if (v < 0) { float ox, oy; if (!Lens(x, y, ox, oy)) return false; x = ox; y = oy; }
            x += cx; y += cy; return true;
        };
        float r = std::hypot(d.u, d.v);
        float hot = std::min(1.f, std::max(0.f, rs * 2.5f / r - 0.25f));
        V3 base = Mix({1.f, 0.55f, 0.25f}, {0.85f, 0.92f, 1.f}, hot);
        base = Mix(base, {0.9f, 0.35f, 1.f}, d.tint);
        float fade = std::min(1.f, d.life * 0.5f);
        float x0, y0, x1, y1;
        float tl = 0.22f;  // 尾の長さ (秒)
        if (!project(d.u, d.v, x1, y1) || !project(d.u - d.vu * tl, d.v - d.vv * tl, x0, y0)) return;
        int n = std::max(2, (int)std::max(std::fabs(x1 - x0), std::fabs(y1 - y0)));
        n = std::min(n, 200);
        for (int i = 0; i <= n; i++) {
            float t = (float)i / n, w = t * t * fade;
            int X = (int)(x0 + (x1 - x0) * t), Y = (int)(y0 + (y1 - y0) * t);
            if ((unsigned)X >= (unsigned)b.w || (unsigned)Y >= (unsigned)b.h) continue;
            int cr = (int)(base.r * 200 * w), cg = (int)(base.g * 200 * w), cb = (int)(base.b * 200 * w);
            AddPx(b.px[(size_t)Y * b.w + X], cr, cg, cb);
            if (i == n) {  // 先端は少しにじませる
                for (int k = 0; k < 4; k++) {
                    static const int ox[4] = {1, -1, 0, 0}, oy[4] = {0, 0, 1, -1};
                    if ((unsigned)(X + ox[k]) < (unsigned)b.w && (unsigned)(Y + oy[k]) < (unsigned)b.h)
                        AddPx(b.px[(size_t)(Y + oy[k]) * b.w + X + ox[k]], cr / 3, cg / 3, cb / 3);
                }
            }
        }
    }

public:
    const wchar_t* Name() const override { return L"space"; }
    const Buffer& Pixels() const override { return b; }

    void Init(int w, int h) override {
        scale = PickScale(w, h);
        b.Resize(std::max(64, (int)(w / scale)), std::max(36, (int)(h / scale)));
        unit = b.h / 540.f;
        cx = b.w * 0.5f; cy = b.h * 0.5f;
        rs = std::min(b.w, b.h) * 0.07f;
        kk = rs * rs * 0.25f;            // アインシュタイン半径 = rs (影の縁)
        GM = 7.4f * rs * rs * rs;
        rin = rs * 1.7f; rout = rs * 7.f;
        for (int i = 0; i < 4096; i++) toneLut[i] = 255.f * (1.f - std::exp(-(i / 512.f)));
        BuildBackground();
        BuildDisc();
        BuildBloom();
        stars.resize(std::min(1500, std::max(150, b.w * b.h / 3500)));
        for (auto& s : stars) {
            float t = rng.f();
            V3 c = t < 0.2f ? V3{1.f, 0.78f, 0.55f} : t < 0.7f ? V3{1.f, 1.f, 1.f} : V3{0.7f, 0.82f, 1.f};
            s = {rng.range(0, (float)b.w), rng.range(0, (float)b.h), std::pow(rng.f(), 2.5f), rng.range(0, 6.28f), c.r, c.g, c.b};
        }
        dust.assign(500, Dust{0, 0, 0, 0, 0, 0});
    }

    void Click(float wx, float wy) override {
        float x = wx / scale - cx, y = wy / scale - cy;
        float ang = rng.range(0, 6.28f);
        for (int i = 0; i < 70; i++) {  // クリック位置から塵を投げ込む
            Dust& p = dust[dnext++ % dust.size()];
            float j = rs * 0.2f;
            float u = x + rng.range(-j, j), v = (y + rng.range(-j, j)) / kTilt;
            float r = std::max(std::hypot(u, v), rs * 1.8f);
            float vc = std::sqrt(GM / r) * rng.range(0.5f, 0.85f);
            float a = std::atan2(v, u) + ang * 0.f;
            p = {u, v, -std::sin(a) * vc, std::cos(a) * vc, 1.f, 22.f};
        }
    }

    void Update(float dt) override {
        time += dt;
        for (auto& p : dust) {
            if (p.life <= 0) continue;
            p.life -= dt;
            float r2 = p.u * p.u + p.v * p.v, r = std::sqrt(r2);
            float a = -GM / (r2 * r) * dt;
            p.vu += a * p.u; p.vv += a * p.v;
            float drag = 1.f - 0.09f * dt;
            p.vu *= drag; p.vv *= drag;
            p.u += p.vu * dt; p.v += p.vv * dt;
            p.tint = std::max(0.f, p.tint - 0.07f * dt);
            if (r < rs * 0.9f) p.life = 0;
        }
    }

    void Render() override {
        std::memcpy(b.px.data(), bg.data(), bg.size() * sizeof(uint32_t));
        // 降着円盤
        for (const DP& d : disc) {
            float p = d.ph - d.om * time;
            p -= std::floor(p);
            float fp = p * TP; int i0 = (int)fp; float f = fp - i0;
            const float* row = &tex[(size_t)d.ri * TP];
            float m = row[i0 & (TP - 1)] * (1 - f) + row[(i0 + 1) & (TP - 1)] * f;
            int r = std::min(4095, (int)(d.r * m * 512)), g = std::min(4095, (int)(d.g * m * 512)), bl = std::min(4095, (int)(d.b * m * 512));
            AddPx(b.px[d.idx], (int)toneLut[r], (int)toneLut[g], (int)toneLut[bl]);
        }
        // 星 (ゆっくり流れ、レンズで曲がり、またたく)
        for (auto& s : stars) {
            float x = std::fmod(s.x + time * 2.f * unit, (float)b.w), ox, oy;
            if (!Lens(x - cx, s.y - cy, ox, oy)) continue;
            float tw = (0.75f + 0.25f * std::sin(time * 2.3f + s.ph)) * (0.35f + 0.65f * s.br) * 255;
            int X = (int)(cx + ox), Y = (int)(cy + oy);
            if ((unsigned)(X - 1) >= (unsigned)(b.w - 2) || (unsigned)(Y - 1) >= (unsigned)(b.h - 2)) continue;
            AddPx(b.px[(size_t)Y * b.w + X], (int)(tw * s.cr), (int)(tw * s.cg), (int)(tw * s.cb));
            if (s.br > 0.25f) {
                int h = (int)(tw * 0.35f * s.br * 2);
                static const int ox4[4] = {1, -1, 0, 0}, oy4[4] = {0, 0, 1, -1};
                for (int k = 0; k < 4; k++) AddPx(b.px[(size_t)(Y + oy4[k]) * b.w + X + ox4[k]], (int)(h * s.cr), (int)(h * s.cg), (int)(h * s.cb));
            }
        }
        for (auto& p : dust) if (p.life > 0) DrawDustStreak(p);
        // ブルーム (3 フレームに 1 回更新)
        if (frame++ % 3 == 0) UpdateBloom();
        for (int Y = 0; Y < rh; Y++) {
            uint32_t* o = &b.px[(size_t)(ry0 + Y) * b.w + rx0];
            const uint32_t* s = &bloom[(size_t)Y * rw];
            for (int X = 0; X < rw; X++) {
                uint32_t q = s[X];
                if (q) AddPx(o[X], (q >> 16) & 255, (q >> 8) & 255, q & 255);
            }
        }
    }
};
}  // namespace

Effect* CreateSpace() { return new Space; }
