// Lenia の GPU 版。細胞の更新 (畳み込み) も描画も GPU で行い、CPU は 1 ステップごとの指示と、質量の読み戻しだけ。
//  state: RGBA32F の格子 (R = 細胞の濃さ, G = 残像)。ミップを作って、発光と質量 (全体の平均) に使う。
#include "gfx.h"
#include "noise.h"
#include <vector>

namespace {
class GpuLenia : public GpuEffect {
    int W = 0, H = 0, gw = 0, gh = 0, cell = 12, U = 4, FW = 0, FH = 0, cur = 0, stepN = 0;
    float time = 0, acc = 0, heading = 0.7f, offx = 0, offy = 0, invSum = 1;
    bool fading = false, massPending = false, needUp = true;
    Rng rng;
    Tex st[2], ft, bg;
    Com<ID3D11Texture2D> staging;
    Com<ID3D11PixelShader> psStep, psUp, psRender;
    struct Stamp { float x, y, r, seed; };
    std::vector<Stamp> pending;
    static const int R = 9;

    void SeedPatches() {
        int n = std::max(3, gw * gh / 3000);
        for (int i = 0; i < n; i++) pending.push_back({rng.range(0, (float)gw), rng.range(0, (float)gh), R * 1.2f, rng.range(1.f, 1000.f)});
    }

    void Step(Gfx& g) {
        heading += rng.range(-0.05f, 0.05f);
        int sx = (int)std::floor(offx), sy = (int)std::floor(offy);   // 整数セルぶんだけ状態を動かす (端数は描画で表す)
        offx -= sx; offy -= sy;
        float p[24 * 4] = {};
        auto set = [&](int k, float a, float b, float c, float d) { p[k * 4] = a; p[k * 4 + 1] = b; p[k * 4 + 2] = c; p[k * 4 + 3] = d; };
        int n = (int)std::min<size_t>(8, pending.size());
        set(0, (float)gw, (float)gh, 0.31f, 0.049f);
        set(1, 0.1f, invSum, (float)sx, (float)sy);
        set(2, fading ? 0.94f : 1.f, time, (float)n, 0);
        for (int k = 0; k < n; k++) set(4 + k, pending[k].x, pending[k].y, pending[k].r, pending[k].seed);
        pending.erase(pending.begin(), pending.begin() + n);
        g.SetCB(p, 12);
        g.Draw(psStep.get(), st[1 - cur].rtv.get(), gw, gh, {st[cur].srv.get()});
        cur = 1 - cur;
        g.ctx->GenerateMips(st[cur].srv.get());
        needUp = true;
        if (++stepN % 10 == 0 && !massPending) {  // 1x1 のミップ = 全体の平均。次フレーム以降に非同期で読む
            g.ctx->CopySubresourceRegion(staging.get(), 0, 0, 0, 0, st[cur].tex.get(), st[cur].mips - 1, nullptr);
            massPending = true;
        }
    }

    void PollMass(Gfx& g) {
        if (!massPending) return;
        D3D11_MAPPED_SUBRESOURCE m;
        if (g.ctx->Map(staging.get(), 0, D3D11_MAP_READ, D3D11_MAP_FLAG_DO_NOT_WAIT, &m) != S_OK) return;  // まだ GPU が終わっていない
        float mass = ((const float*)m.pData)[0];
        g.ctx->Unmap(staging.get(), 0);
        massPending = false;
        if (fading) { if (mass < 0.04f) { fading = false; SeedPatches(); } }
        else if (mass > 0.32f) fading = true;                 // 育ちすぎたら溶けるように薄れる
        else if (mass < 0.003f) SeedPatches();                // 絶滅したら種を撒く
    }

public:
    const wchar_t* Name() const override { return L"lenia"; }
    int FrameMs() const override { return 33; }

    bool Init(Gfx& g, int w, int h) override {
        W = w; H = h;
        cell = std::max(std::max((w + 255) / 256, (h + 95) / 96), 4);
        gw = std::max(48, w / cell); gh = std::max(32, h / cell);
        U = std::min(6, std::max(2, cell / 3));
        FW = gw * U; FH = gh * U;
        if (!g.MakePS("lenia_step.hlsl", "ps_step", psStep) || !g.MakePS("lenia_up.hlsl", "ps_up", psUp) ||
            !g.MakePS("lenia_render.hlsl", "ps_render", psRender)) return false;
        for (int i = 0; i < 2; i++) {
            if (!g.MakeTex(st[i], gw, gh, DXGI_FORMAT_R32G32B32A32_FLOAT, true, true)) return false;
            const float zero[4] = {0, 0, 0, 0};
            g.ctx->ClearRenderTargetView(st[i].rtv.get(), zero);
        }
        if (!g.MakeTex(ft, FW, FH, DXGI_FORMAT_R16G16B16A16_FLOAT, true)) return false;

        D3D11_TEXTURE2D_DESC sd = {};
        sd.Width = 1; sd.Height = 1; sd.MipLevels = 1; sd.ArraySize = 1; sd.Format = DXGI_FORMAT_R32G32B32A32_FLOAT;
        sd.SampleDesc.Count = 1; sd.Usage = D3D11_USAGE_STAGING; sd.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
        if (FAILED(g.dev->CreateTexture2D(&sd, nullptr, staging.put()))) return false;

        float sum = 0;  // カーネルの総和 (CPU 版と同じ式)
        for (int dy = -R; dy <= R; dy++)
            for (int dx = -R; dx <= R; dx++) {
                float r = std::sqrt((float)(dx * dx + dy * dy)) / R;
                if (r > 0 && r < 1) sum += std::exp(4.f - 1.f / (r * (1.f - r)));
            }
        invSum = 1.f / sum;

        // 深海の背景 (ごく淡い雲)
        std::vector<uint32_t> bgData((size_t)FW * FH);
        for (int j = 0; j < FH; j++)
            for (int i = 0; i < FW; i++) {
                float nx = (float)i / FH * 2.6f, ny = (float)j / FH * 2.6f;
                float n = Fbm(nx, ny, 4, 5), n2 = Fbm(nx * 1.7f + 9, ny * 1.7f, 3, 8);
                float vx = (i + 0.5f) / FW - 0.5f, vy = (j + 0.5f) / FH - 0.5f;
                float vig = 1.f - 0.9f * (vx * vx + vy * vy);
                float c = Smooth(0.35f, 0.8f, n) * 0.075f;
                float r = (0.006f + c * 0.15f + n2 * 0.01f) * vig, gg = (0.016f + c * 0.55f) * vig, b = (0.040f + c * 0.95f + n2 * 0.02f) * vig;
                bgData[(size_t)j * FW + i] = ((int)(r * 255) << 16) | ((int)(gg * 255) << 8) | (int)(b * 255);
            }
        if (!g.MakeTex(bg, FW, FH, DXGI_FORMAT_B8G8R8A8_UNORM, false, false, bgData.data(), FW * 4)) return false;
        SeedPatches();
        return true;
    }

    void Click(float wx, float wy) override {
        float x = wx / W * gw, y = wy / H * gh;
        pending.push_back({x, y, R * 1.3f, rng.range(1.f, 1000.f)});   // 新しい種
        pending.push_back({x, y, R * 2.f, -1.f});                      // 光の波紋 (残像を点灯)
    }

    void Frame(Gfx& g, float dt) override {
        time += dt;
        offx += std::cos(heading) * 1.2f * dt; offy += std::sin(heading) * 1.2f * dt;   // 1.2 セル/秒で流れる
        acc += dt;
        if (acc >= 0.05f) { acc = std::min(acc - 0.05f, 0.05f); Step(g); }   // 更新は 20Hz、描画はそれより細かく
        PollMass(g);

        float p[24 * 4] = {};
        auto set = [&](int k, float a, float b, float c, float d) { p[k * 4] = a; p[k * 4 + 1] = b; p[k * 4 + 2] = c; p[k * 4 + 3] = d; };
        if (needUp) {   // 格子 → 中間解像度 (双三次)
            set(0, (float)gw, (float)gh, (float)U, 0);
            g.SetCB(p, 1);
            g.Draw(psUp.get(), ft.rtv.get(), FW, FH, {st[cur].srv.get()});
            needUp = false;
        }
        set(0, (float)W, (float)H, 0, (float)gw);
        set(1, (float)gh, offx, offy, time);
        set(2, (float)FW, (float)FH, 0, 0);
        g.SetCB(p, 3);
        g.Draw(psRender.get(), g.backRTV.get(), g.w, g.h, {ft.srv.get(), st[cur].srv.get(), bg.srv.get()});
    }
};
}  // namespace

GpuEffect* CreateGpuLenia() { return new GpuLenia; }
