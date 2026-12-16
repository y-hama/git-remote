// 宇宙とブラックホール: 重力レンズで歪む星空、降着円盤、クリックで投げ込める塵。
#include "effect.h"

namespace {
const float kTilt = 0.32f;  // 円盤の傾き (縦の潰れ具合)

class Space : public Effect {
    Buffer b;
    Rng rng;
    float cx = 0, cy = 0, rs = 1, GM = 1, time = 0;
    float scale = 1.f, unit = 1.f;  // unit: 画面の高さ 540px を 1 とした比
    struct Star { float x, y, br, ph; };
    struct P { float u, v, vu, vv, tint; };
    std::vector<Star> stars;
    std::vector<P> ps;
    size_t next = 0;

    void Spawn(P& p, float rmin, float rmax, float speedMul) {
        float r = rs * rng.range(rmin, rmax), a = rng.range(0, 6.2831853f);
        float vc = std::sqrt(GM / r) * speedMul;
        p = {r * std::cos(a), r * std::sin(a), -std::sin(a) * vc, std::cos(a) * vc, 0};
    }
    void Draw(const P& p, bool lens) {
        float r = std::sqrt(p.u * p.u + p.v * p.v);
        float x = p.u, y = p.v * kTilt;
        if (lens) {  // 円盤の奥側は重力で上下に持ち上がって見える
            float r2 = std::max(x * x + y * y, rs * rs);
            float f = 1.f + (rs * 1.2f) * (rs * 1.2f) / r2;
            x *= f; y *= f;
        }
        float t = std::min(1.f, std::max(0.f, (rs * 3.f / r - 0.35f)));  // 内側ほど高温
        float R = 255, G = 120 + 110 * t, B = 40 + 200 * t;
        R += (255 - R) * p.tint; G += (60 - G) * p.tint; B += (200 - B) * p.tint;
        float k = 0.6f;
        int X = (int)(cx + x), Y = (int)(cy + y), cr = (int)(R * k), g = (int)(G * k), bl = (int)(B * k);
        b.Add(X, Y, cr, g, bl);  // 中心 + 十字のにじみ
        b.Add(X + 1, Y, cr / 3, g / 3, bl / 3); b.Add(X - 1, Y, cr / 3, g / 3, bl / 3);
        b.Add(X, Y + 1, cr / 3, g / 3, bl / 3); b.Add(X, Y - 1, cr / 3, g / 3, bl / 3);
    }

public:
    const wchar_t* Name() const override { return L"space"; }
    const Buffer& Pixels() const override { return b; }

    void Init(int w, int h) override {
        scale = PickScale(w, h);
        b.Resize(std::max(64, (int)(w / scale)), std::max(36, (int)(h / scale)));
        unit = b.h / 540.f;
        cx = b.w * 0.5f; cy = b.h * 0.5f;
        rs = std::min(b.w, b.h) * 0.065f;
        GM = 7.4f * rs * rs * rs;
        stars.resize(std::min(3000, std::max(500, b.w * b.h / 2000)));
        for (auto& s : stars) s = {rng.range(0, (float)b.w), rng.range(0, (float)b.h), rng.range(0.3f, 1.f), rng.range(0, 6.28f)};
        ps.resize(std::min(12000, (int)(3500 * std::pow(std::max(0.5f, std::min(b.w, b.h) / 540.f), 1.5f))));
        for (auto& p : ps) Spawn(p, 1.8f, 7.f, rng.range(0.9f, 1.0f));
    }

    void Click(float wx, float wy) override {
        float x = wx / scale - cx, y = wy / scale - cy;
        for (int i = 0; i < 40; i++) {  // クリック位置から塵を投げ込む
            P& p = ps[next++ % ps.size()];
            float j = rng.range(-1.f, 1.f) * rs * 0.17f;
            float u = x + j, v = (y + rng.range(-1.f, 1.f) * rs * 0.17f) / kTilt;
            float r = std::max(std::sqrt(u * u + v * v), rs * 2);
            float vc = std::sqrt(GM / r) * rng.range(0.55f, 0.8f);
            p = {u, v, -v / r * vc, u / r * vc, 1.f};
        }
    }

    void Update(float dt) override {
        time += dt;
        for (auto& p : ps) {
            float r2 = p.u * p.u + p.v * p.v, r = std::sqrt(r2);
            float a = -GM / (r2 * r) * dt;
            p.vu += a * p.u; p.vv += a * p.v;
            float drag = 1.f - 0.03f * dt;
            p.vu *= drag; p.vv *= drag;
            p.u += p.vu * dt; p.v += p.vv * dt;
            p.tint = std::max(0.f, p.tint - 0.08f * dt);
            if (r < rs * 0.95f || r > rs * 12.f) Spawn(p, 5.f, 7.f, rng.range(0.9f, 1.0f));
        }
    }

    void Render() override {
        b.Fade(214);
        float k = (rs * 1.6f) * (rs * 1.6f);
        for (auto& s : stars) {  // 星はゆっくり流れ、ブラックホールの周りで歪む
            float x = std::fmod(s.x + time * 1.5f * unit, (float)b.w);
            float dx = x - cx, dy = s.y - cy, r2 = dx * dx + dy * dy;
            if (r2 < rs * rs) continue;
            float f = 1.f + k / r2;
            float tw = (0.7f + 0.3f * std::sin(time * 2.f + s.ph)) * s.br * 80;
            b.Add((int)(cx + dx * f), (int)(cy + dy * f), (int)tw, (int)tw, (int)(tw * 1.1f));
            if (s.br > 0.85f) { b.Add((int)(cx + dx * f) + 1, (int)(cy + dy * f), (int)tw / 3, (int)tw / 3, (int)tw / 3); }
        }
        for (auto& p : ps) if (p.v < 0) Draw(p, true);   // 奥側
        int R = (int)rs;                                  // 事象の地平線
        for (int y = -R; y <= R; y++) {
            int hw = (int)std::sqrt((float)(R * R - y * y));
            for (int x = -hw; x <= hw; x++) {
                int X = (int)cx + x, Y = (int)cy + y;
                if ((unsigned)X < (unsigned)b.w && (unsigned)Y < (unsigned)b.h) b.px[(size_t)Y * b.w + X] = 0;
            }
        }
        int n = (int)(6.28f * rs * 1.5f);                 // フォトンリング
        for (int i = 0; i < n; i++) {
            float a = i * 6.2831853f / n;
            b.Add((int)(cx + std::cos(a) * rs * 1.04f), (int)(cy + std::sin(a) * rs * 1.04f), 70, 48, 26);
        }
        for (auto& p : ps) if (p.v >= 0) Draw(p, false);  // 手前側
    }
};
}  // namespace

Effect* CreateSpace() { return new Space; }
