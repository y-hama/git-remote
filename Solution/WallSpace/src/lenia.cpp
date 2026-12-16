#ifndef LR
#define LR 9
#define LMU 0.31f
#define LSIG 0.049f
#define LDT 0.1f
#define LSEED 3000
#endif
// Lenia: 連続値セルオートマトン。畳み込みカーネルと成長関数だけで生き物のような模様が生まれる。
#include "effect.h"

namespace {
class Lenia : public Effect {
    Buffer b;
    Rng rng;
    int gw = 0, gh = 0, cell = 8;
    float scale = 1.f;
    uint32_t lut[1024];
    std::vector<int> xa, xb, ya, yb;
    std::vector<float> tx, ty;
    static const int R = LR;
    float mu = LMU, sigma = LSIG, dtStep = LDT;
    std::vector<float> A, P;           // 状態と、周期境界用に周囲を広げたコピー
    std::vector<float> kw;             // カーネル重み
    std::vector<int> koff;             // カーネルの P 上でのオフセット
    int pw = 0;
    int frame = 0;
    float idle = 0;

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
    void Patch(float gx, float gy, float rad, float amp) {
        for (int y = (int)(gy - rad); y <= (int)(gy + rad); y++)
            for (int x = (int)(gx - rad); x <= (int)(gx + rad); x++) {
                float d = std::hypot(x - gx, y - gy);
                if (d > rad) continue;
                int X = ((x % gw) + gw) % gw, Y = ((y % gh) + gh) % gh;
                A[(size_t)Y * gw + X] = std::min(1.f, rng.f() * amp);
            }
    }
    float Mass() const { float m = 0; for (float v : A) m += v; return m; }
    void Seed(int n) {
        for (int i = 0; i < n; i++) Patch(rng.range(0, (float)gw), rng.range(0, (float)gh), R * 1.2f, 1.f);
    }

public:
    const wchar_t* Name() const override { return L"lenia"; }
    const Buffer& Pixels() const override { return b; }
    int FrameMs() const override { return 50; }  // 20fps で十分

    void Init(int w, int h) override {
        cell = std::max(std::max((w + 255) / 256, (h + 95) / 96), 4);
        gw = std::max(48, w / cell); gh = std::max(32, h / cell);
        A.assign((size_t)gw * gh, 0.f);
        BuildKernel();
        P.assign((size_t)pw * (gh + 2 * R), 0.f);
        scale = PickScale(w, h);
        b.Resize(std::max(48, (int)(w / scale)), std::max(32, (int)(h / scale)));
        for (int i = 0; i < 1024; i++) {  // 深い藍 → シアン → 白
            float v = i / 1023.f;
            float r = 6 + 250 * std::pow(v, 1.6f), g = 10 + 245 * std::pow(v, 0.9f), bl = 28 + 227 * std::pow(v, 0.6f);
            lut[i] = ((int)std::min(255.f, r) << 16) | ((int)std::min(255.f, g) << 8) | (int)std::min(255.f, bl);
        }
        // 出力画素 → セル座標の対応 (周期境界)。毎フレーム計算しないよう先に求める
        auto build = [&](int n, int g, std::vector<int>& a, std::vector<int>& bb, std::vector<float>& t) {
            a.resize(n); bb.resize(n); t.resize(n);
            for (int i = 0; i < n; i++) {
                float f = (i + 0.5f) * scale / cell - 0.5f; int i0 = (int)std::floor(f);
                t[i] = f - i0; a[i] = ((i0 % g) + g) % g; bb[i] = (a[i] + 1) % g;
            }
        };
        build(b.w, gw, xa, xb, tx); build(b.h, gh, ya, yb, ty);
        Seed(std::max(2, gw * gh / LSEED));
    }

    void Click(float wx, float wy) override {
        Patch(wx / cell, wy / cell, R * 1.3f, 1.f);
    }

    void Update(float) override {
        // 周期境界のため、周囲を折り返してコピー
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
            }
        if (++frame % 20 == 0) {  // 絶滅・飽和したら種を撒き直す
            float m = Mass() / (gw * gh);
            if (m < 0.003f) Seed(std::max(3, gw * gh / 2500));
            else if (m > 0.35f) { std::fill(A.begin(), A.end(), 0.f); Seed(std::max(2, gw * gh / LSEED)); }
        }
    }

    void Render() override {
        const float* a = A.data();
        for (int Y = 0; Y < b.h; Y++) {
            const float* r0 = a + (size_t)ya[Y] * gw; const float* r1 = a + (size_t)yb[Y] * gw;
            float t = ty[Y];
            uint32_t* out = &b.px[(size_t)Y * b.w];
            for (int X = 0; X < b.w; X++) {
                float u = tx[X];
                float v0 = r0[xa[X]] + (r0[xb[X]] - r0[xa[X]]) * u;
                float v1 = r1[xa[X]] + (r1[xb[X]] - r1[xa[X]]) * u;
                out[X] = lut[(int)((v0 + (v1 - v0) * t) * 1023.f)];
            }
        }
    }
};
}  // namespace

Effect* CreateLenia() { return new Lenia; }
