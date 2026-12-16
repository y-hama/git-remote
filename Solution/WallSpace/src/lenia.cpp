#ifdef LDEBUG
#include <cstdio>
#endif
// Lenia: 連続値セルオートマトン。畳み込みカーネルと成長関数だけで生き物のような模様が生まれる。
//  - 細胞は流れに乗ってゆっくり泳ぎ、通った跡が残像として光る
//  - 描画: セル格子を双三次補間でなめらかにし、高さマップとして陰影・縁の虹色・発光を付ける
//          計算は格子の 3〜4 倍の中間解像度で行い、最後に実解像度へ双一次補間で引き伸ばす
#include "effect.h"
#include <cstring>

namespace {
const float kPi = 3.14159265f;

struct V3 { float r, g, b; };
inline float Smooth(float a, float b, float x) {
    float t = std::min(1.f, std::max(0.f, (x - a) / (b - a)));
    return t * t * (3 - 2 * t);
}
inline uint32_t Hash(uint32_t x, uint32_t y, uint32_t seed) {
    x = x * 374761393u + y * 668265263u + seed * 2246822519u;
    x = (x ^ (x >> 13)) * 1274126177u;
    return x ^ (x >> 16);
}
float VNoise(float x, float y, uint32_t seed) {
    int xi = (int)std::floor(x), yi = (int)std::floor(y);
    float fx = x - xi, fy = y - yi;
    fx = fx * fx * (3 - 2 * fx); fy = fy * fy * (3 - 2 * fy);
    auto h = [&](int a, int b) { return (Hash((uint32_t)a, (uint32_t)b, seed) & 0xFFFF) / 65535.f; };
    float a = h(xi, yi), b = h(xi + 1, yi), c = h(xi, yi + 1), d = h(xi + 1, yi + 1);
    float t = a + (b - a) * fx, u = c + (d - c) * fx;
    return t + (u - t) * fy;
}
float Fbm(float x, float y, int oct, uint32_t seed) {
    float s = 0, amp = 0.5f, n = 0;
    for (int i = 0; i < oct; i++) { s += amp * VNoise(x, y, seed + i * 31); n += amp; amp *= 0.5f; x *= 2; y *= 2; }
    return s / n;
}
// Catmull-Rom の重み
inline void CR(float t, float w[4]) {
    float t2 = t * t, t3 = t2 * t;
    w[0] = 0.5f * (-t3 + 2 * t2 - t);
    w[1] = 0.5f * (3 * t3 - 5 * t2 + 2);
    w[2] = 0.5f * (-3 * t3 + 4 * t2 + t);
    w[3] = 0.5f * (t3 - t2);
}
inline uint32_t Lerp8(uint32_t a, uint32_t b, uint32_t w) {  // w: 0..256
    uint32_t rb = (((a & 0x00FF00FFu) * (256 - w) + (b & 0x00FF00FFu) * w) >> 8) & 0x00FF00FFu;
    uint32_t g = (((a & 0x0000FF00u) * (256 - w) + (b & 0x0000FF00u) * w) >> 8) & 0x0000FF00u;
    return rb | g;
}

class Lenia : public Effect {
    Buffer b;
    Rng rng;
    static const int R = 9;
    const float mu = 0.31f, sigma = 0.049f, dtStep = 0.1f;
    int gw = 0, gh = 0, cell = 12, U = 4, FW = 0, FH = 0, pw = 0, frame = 0;
    float scale = 1.f, time = 0, heading = 0.7f, offx = 0, offy = 0;
    bool fading = false;
    std::vector<float> A, H, P, A2, Blur;   // 状態 / 残像 / 畳み込み用の拡張コピー / 移流の作業用
    std::vector<float> kw; std::vector<int> koff;
    // 描画用
    std::vector<float> FA, FH_, halo, tmpf, hrow;   // 中間解像度のフィールド
    std::vector<uint32_t> fimg, bgF, rowCache[2];
    std::vector<int> cxi[4], cyi[4]; std::vector<float> cxw[4], cyw[4];
    std::vector<int> sx0, sx1, sy0, sy1; std::vector<uint32_t> sxw, syw;

    void BuildKernel() {
        kw.clear(); koff.clear();
        pw = gw + 2 * R;
        float sum = 0;
        for (int dy = -R; dy <= R; dy++)
            for (int dx = -R; dx <= R; dx++) {
                float r = std::sqrt((float)(dx * dx + dy * dy)) / R;
                if (r <= 0 || r >= 1) continue;
                float w = std::exp(4.f - 1.f / (r * (1.f - r)));
                kw.push_back(w); koff.push_back(dy * pw + dx); sum += w;
            }
        for (auto& w : kw) w /= sum;
    }
    void Patch(float gx, float gy, float rad) {
        for (int y = (int)(gy - rad); y <= (int)(gy + rad); y++)
            for (int x = (int)(gx - rad); x <= (int)(gx + rad); x++) {
                if (std::hypot(x - gx, y - gy) > rad) continue;
                int X = ((x % gw) + gw) % gw, Y = ((y % gh) + gh) % gh;
                A[(size_t)Y * gw + X] = rng.f();
            }
    }
    void Seed(int n) { for (int i = 0; i < n; i++) Patch(rng.range(0, (float)gw), rng.range(0, (float)gh), R * 1.2f); }
    float Mass() const { float m = 0; for (float v : A) m += v; return m; }

    // 流れに乗せる: 状態は整数セル単位でだけ動かし (補間によるぼけでダイナミクスを壊さない)、
    // 端数は描画のオフセットで表してなめらかに見せる
    void Advect() {
        heading += rng.range(-0.05f, 0.05f);
        const float sp = 0.06f;
        offx += std::cos(heading) * sp; offy += std::sin(heading) * sp;
        int sx = (int)std::floor(offx), sy = (int)std::floor(offy);
        if (sx == 0 && sy == 0) return;
        offx -= sx; offy -= sy;
        auto roll = [&](std::vector<float>& f) {
            A2 = f;
            for (int y = 0; y < gh; y++) {
                int ys = (((y - sy) % gh) + gh) % gh;
                for (int x = 0; x < gw; x++) f[(size_t)y * gw + x] = A2[(size_t)ys * gw + (((x - sx) % gw) + gw) % gw];
            }
        };
        roll(A); roll(H);
    }

    // 格子 → 中間解像度 (双三次)
    void Upsample(const std::vector<float>& src, std::vector<float>& dst) {
        hrow.assign((size_t)gh * FW, 0.f);
        for (int y = 0; y < gh; y++)
            for (int i = 0; i < FW; i++) {
                const float* s = &src[(size_t)y * gw];
                float v = 0;
                for (int k = 0; k < 4; k++) v += cxw[k][i] * s[cxi[k][i]];
                hrow[(size_t)y * FW + i] = v;
            }
        for (int j = 0; j < FH; j++) {
            const float *r0 = &hrow[(size_t)cyi[0][j] * FW], *r1 = &hrow[(size_t)cyi[1][j] * FW],
                        *r2 = &hrow[(size_t)cyi[2][j] * FW], *r3 = &hrow[(size_t)cyi[3][j] * FW];
            const float w0 = cyw[0][j], w1 = cyw[1][j], w2 = cyw[2][j], w3 = cyw[3][j];
            float* d = &dst[(size_t)j * FW];
            for (int i = 0; i < FW; i++) d[i] = std::max(0.f, w0 * r0[i] + w1 * r1[i] + w2 * r2[i] + w3 * r3[i]);
        }
    }
    void BlurGrid(std::vector<float>& f, int rad) {  // 周期境界の箱ぼかし (格子解像度)
        A2.resize(f.size());
        const float inv = 1.f / (2 * rad + 1);
        for (int y = 0; y < gh; y++)
            for (int x = 0; x < gw; x++) {
                float acc = 0;
                for (int k = -rad; k <= rad; k++) acc += f[(size_t)y * gw + (((x + k) % gw) + gw) % gw];
                A2[(size_t)y * gw + x] = acc * inv;
            }
        for (int y = 0; y < gh; y++)
            for (int x = 0; x < gw; x++) {
                float acc = 0;
                for (int k = -rad; k <= rad; k++) acc += A2[(size_t)(((y + k) % gh + gh) % gh) * gw + x];
                f[(size_t)y * gw + x] = acc * inv;
            }
    }

public:
    const wchar_t* Name() const override { return L"lenia"; }
    const Buffer& Pixels() const override { return b; }
    int FrameMs() const override { return 50; }

    void Init(int w, int h) override {
        cell = std::max(std::max((w + 255) / 256, (h + 95) / 96), 4);
        gw = std::max(48, w / cell); gh = std::max(32, h / cell);
        U = std::min(6, std::max(2, cell / 3));
        FW = gw * U; FH = gh * U;
        A.assign((size_t)gw * gh, 0.f); H = A;
        BuildKernel();
        P.assign((size_t)pw * (gh + 2 * R), 0.f);
        scale = PickScale(w, h);
        b.Resize(std::max(48, (int)(w / scale)), std::max(32, (int)(h / scale)));
        // 双三次の係数 (周期境界)
        for (int k = 0; k < 4; k++) {
            cxi[k].resize(FW); cxw[k].resize(FW); cyi[k].resize(FH); cyw[k].resize(FH);
        }
        auto build = [&](int n, int g, std::vector<int>* idx, std::vector<float>* wt) {
            for (int i = 0; i < n; i++) {
                float f = (i + 0.5f) / U - 0.5f; int i0 = (int)std::floor(f); float w4[4]; CR(f - i0, w4);
                for (int k = 0; k < 4; k++) { idx[k][i] = (((i0 - 1 + k) % g) + g) % g; wt[k][i] = w4[k]; }
            }
        };
        build(FW, gw, cxi, cxw); build(FH, gh, cyi, cyw);
        FA.assign((size_t)FW * FH, 0.f); FH_ = FA; halo = FA; fimg.assign(FA.size(), 0u);
        // 背景 (ごく淡い深海の雲)
        bgF.assign(FA.size(), 0u);
        for (int j = 0; j < FH; j++)
            for (int i = 0; i < FW; i++) {
                float nx = (float)i / FH * 2.6f, ny = (float)j / FH * 2.6f;
                float n = Fbm(nx, ny, 4, 5), n2 = Fbm(nx * 1.7f + 9, ny * 1.7f, 3, 8);
                float vx = (i + 0.5f) / FW - 0.5f, vy = (j + 0.5f) / FH - 0.5f;
                float vig = 1.f - 0.9f * (vx * vx + vy * vy);
                float c = Smooth(0.35f, 0.8f, n) * 0.075f;
                float r = (0.006f + c * 0.15f + n2 * 0.01f) * vig, g = (0.016f + c * 0.55f) * vig, bl = (0.040f + c * 0.95f + n2 * 0.02f) * vig;
                bgF[(size_t)j * FW + i] = ((int)(r * 255) << 16) | ((int)(g * 255) << 8) | (int)(bl * 255);
            }
        sx0.resize(b.w); sx1.resize(b.w); sxw.resize(b.w); sy0.resize(b.h); sy1.resize(b.h); syw.resize(b.h);
        rowCache[0].resize(b.w); rowCache[1].resize(b.w);
        Seed(std::max(3, gw * gh / 3000));
    }

    void Click(float wx, float wy) override {
        Patch(wx / cell, wy / cell, R * 1.3f);
        for (int y = (int)(wy / cell - R * 2); y <= (int)(wy / cell + R * 2); y++)   // 光の波紋 (残像を点灯)
            for (int x = (int)(wx / cell - R * 2); x <= (int)(wx / cell + R * 2); x++) {
                float d = std::hypot(x - wx / cell, y - wy / cell);
                if (d > R * 2) continue;
                int X = ((x % gw) + gw) % gw, Y = ((y % gh) + gh) % gh;
                H[(size_t)Y * gw + X] = std::max(H[(size_t)Y * gw + X], 1.f - d / (R * 2));
            }
    }

    void Update(float dt) override {
        time += dt;
        int ph = gh + 2 * R;
        for (int y = 0; y < ph; y++) {
            int sy = (((y - R) % gh) + gh) % gh;
            for (int x = 0; x < pw; x++) P[(size_t)y * pw + x] = A[(size_t)sy * gw + (((x - R) % gw) + gw) % gw];
        }
        const float inv = 1.f / (2.f * sigma * sigma);
        const size_t nk = kw.size();
        for (int y = 0; y < gh; y++)
            for (int x = 0; x < gw; x++) {
                const float* c = &P[(size_t)(y + R) * pw + (x + R)];
                float u = 0;
                for (size_t k = 0; k < nk; k++) u += kw[k] * c[koff[k]];
                float g = 2.f * std::exp(-(u - mu) * (u - mu) * inv) - 1.f;
                float& a = A[(size_t)y * gw + x];
                a = std::min(1.f, std::max(0.f, a + dtStep * g));
                float& hh = H[(size_t)y * gw + x];
                hh = std::max(hh * 0.975f, a);
            }
        Advect();
        if (fading) {  // 育ちすぎたら、細胞が溶けるように薄れていく
            for (float& a : A) a *= 0.94f;
        }
        if (++frame % 10 == 0) {
            float m = Mass() / (gw * gh);
#ifdef LDEBUG
            if (frame % 100 == 0) printf("t=%d mass=%.4f\n", frame, m);
#endif
            if (fading) { if (m < 0.04f) { fading = false; Seed(std::max(3, gw * gh / 3000)); } }
            else if (m > 0.32f) fading = true;
            else if (m < 0.003f) Seed(std::max(3, gw * gh / 3000));  // 絶滅したら種を撒く
        }
    }

    void BuildMap() {  // 画面 → 中間解像度の対応 (周期境界、端数オフセット込み)
        auto up = [&](int n, int src, float off, std::vector<int>& a, std::vector<int>& c, std::vector<uint32_t>& wt) {
            for (int i = 0; i < n; i++) {
                float f = (i + 0.5f) * scale * U / cell - 0.5f - off * U;
                float fl = std::floor(f);
                int i0 = ((int)fl % src + src) % src;
                a[i] = i0; c[i] = (i0 + 1) % src; wt[i] = (uint32_t)((f - fl) * 256);
            }
        };
        up(b.w, FW, offx, sx0, sx1, sxw); up(b.h, FH, offy, sy0, sy1, syw);
    }

    void Render() override {
        BuildMap();
        Upsample(A, FA); Upsample(H, FH_);
        Blur = A;  // 発光は格子の解像度でぼかしてから拡大 (安い)
        BlurGrid(Blur, 2); BlurGrid(Blur, 2); BlurGrid(Blur, 2);
        Upsample(Blur, halo);
        const float tt = time;
        const float lx = std::cos(tt * 0.05f - 0.9f) * 0.55f, ly = std::sin(tt * 0.05f - 0.9f) * 0.55f, lz = 0.62f;
        const float ln = 1.f / std::sqrt(lx * lx + ly * ly + lz * lz);
        const float L[3] = {lx * ln, ly * ln, lz * ln};
        float hx = L[0], hy = L[1], hz = L[2] + 1.f; float hn = 1.f / std::sqrt(hx * hx + hy * hy + hz * hz); hx *= hn; hy *= hn; hz *= hn;
        for (int j = 0; j < FH; j++) {
            int jm = (j + FH - 1) % FH, jp = (j + 1) % FH;
            for (int i = 0; i < FW; i++) {
                int im = (i + FW - 1) % FW, ip = (i + 1) % FW;
                size_t id = (size_t)j * FW + i;
                float v = FA[id], r = 0, g = 0, bl = 0;
                if (v > 0.01f) {
                    float gx = (FA[(size_t)j * FW + ip] - FA[(size_t)j * FW + im]) * 3.2f;
                    float gy = (FA[(size_t)jp * FW + i] - FA[(size_t)jm * FW + i]) * 3.2f;
                    float nl = 1.f / std::sqrt(gx * gx + gy * gy + 1.f);
                    float nx = -gx * nl, ny = -gy * nl, nz = nl;
                    float diff = std::max(0.f, nx * L[0] + ny * L[1] + nz * L[2]);
                    float sd = std::max(0.f, nx * hx + ny * hy + nz * hz);
                    float s2 = sd * sd, s4 = s2 * s2, s8 = s4 * s4, s16 = s8 * s8;
                    float spec = s16 * s8 * s4;  // sd^28
                    float rim = 1.f - nz;
                    // 値 → 生物発光のパレット (深い青緑 → シアン → ミント → 白)
                    float vv = std::min(1.f, v), vs = std::sqrt(vv);
                    V3 base = {0.02f + 0.30f * vv * vv * vv, 0.12f + 0.78f * vv * (0.4f + 0.6f * vs), 0.24f + 0.62f * vs * (0.5f + 0.5f * vs)};
                    // 縁の虹色 (薄膜干渉風): 勾配の向きと時間でゆっくり色が移ろう
                    float ang = std::atan2(gy, gx) / (2 * kPi) + tt * 0.03f + v * 0.6f;
                    V3 iri = {0.5f + 0.5f * std::cos(2 * kPi * ang), 0.5f + 0.5f * std::cos(2 * kPi * (ang + 0.33f)), 0.5f + 0.5f * std::cos(2 * kPi * (ang + 0.67f))};
                    float a = Smooth(0.01f, 0.14f, v);
                    float k = 0.38f + 1.0f * diff;
                    r = base.r * k * a + spec * 0.55f * a + rim * iri.r * 0.55f * a;
                    g = base.g * k * a + spec * 0.60f * a + rim * iri.g * 0.40f * a;
                    bl = base.b * k * a + spec * 0.70f * a + rim * iri.b * 0.60f * a;
                }
                float hv = FH_[id] - v * 0.6f - 0.10f;  // 残像: 青紫
                if (hv > 0) { float tr = hv * std::sqrt(hv); r += tr * 0.30f; g += tr * 0.14f; bl += tr * 0.58f; }
                float hl = halo[id];  // 発光
                r += hl * 0.10f; g += hl * 0.55f; bl += hl * 0.65f;
                uint32_t bgp = bgF[id];
                int R8 = std::min(255, (int)(r * 255) + (int)((bgp >> 16) & 255));
                int G8 = std::min(255, (int)(g * 255) + (int)((bgp >> 8) & 255));
                int B8 = std::min(255, (int)(bl * 255) + (int)(bgp & 255));
                fimg[id] = (R8 << 16) | (G8 << 8) | B8;
            }
        }
        // 最終拡大: 横方向の補間は元の行ごとに 1 回だけ計算し、縦方向の補間で混ぜる
        int id[2] = {-1, -1};
        auto get = [&](int j, int keep) -> const uint32_t* {
            for (int k = 0; k < 2; k++) if (id[k] == j) return rowCache[k].data();
            int k = (id[0] == keep) ? 1 : 0;
            id[k] = j;
            const uint32_t* fr = &fimg[(size_t)j * FW];
            uint32_t* d = rowCache[k].data();
            for (int X = 0; X < b.w; X++) d[X] = Lerp8(fr[sx0[X]], fr[sx1[X]], sxw[X]);
            return d;
        };
        for (int Y = 0; Y < b.h; Y++) {
            const uint32_t* a = get(sy0[Y], sy1[Y]);
            const uint32_t* c = get(sy1[Y], sy0[Y]);
            if (a == c) { std::memcpy(&b.px[(size_t)Y * b.w], a, b.w * sizeof(uint32_t)); continue; }
            uint32_t wy = syw[Y];
            uint32_t* out = &b.px[(size_t)Y * b.w];
            for (int X = 0; X < b.w; X++) out[X] = Lerp8(a[X], c[X], wy);
        }
    }
};
}  // namespace

Effect* CreateLenia() { return new Lenia; }
