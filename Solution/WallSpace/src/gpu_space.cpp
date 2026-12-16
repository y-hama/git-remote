// 宇宙とブラックホールの GPU 版。背景は初回に焼き込み、円盤は画素シェーダで解析的に描く。
// 星と塵は加算スプライト、仕上げにブルームとトーンマップ。CPU 側の仕事は星と塵の座標計算だけ。
#include "gfx.h"
#include "noise.h"
#include <vector>

namespace {
const float kTilt = 0.32f;
const int kMaxSprites = 4096;

struct Sprite { float p0[2], p1[2], col[4], w, tail, pad[2]; };
static_assert(sizeof(Sprite) == 48, "Sprite は HLSL 側と同じ 48 バイト");

class GpuSpace : public GpuEffect {
    int W = 0, H = 0;
    float cx = 0, cy = 0, rs = 1, kk = 0.25f, GM = 1, rin = 1, rout = 1, time = 0;
    Rng rng;
    Tex bg, hdr, polar, a1, b1, a2, b2;
    Com<ID3D11PixelShader> psBake, psScene, psSprite, psDown, psBlur, psFinal;
    Com<ID3D11VertexShader> vsSprite;
    Com<ID3D11Buffer> spriteBuf;
    Com<ID3D11ShaderResourceView> spriteSrv;
    struct Star { float x, y, br, ph, cr, cg, cb; };
    std::vector<Star> stars;
    struct Dust { float u, v, vu, vv, tint, life; };
    std::vector<Dust> dust;
    size_t dnext = 0;
    std::vector<Sprite> sprites;

    bool Lens(float dx, float dy, float& ox, float& oy) const {
        float r2 = dx * dx + dy * dy, r = std::sqrt(r2);
        if (r < std::sqrt(kk)) return false;
        float f = 1.f + kk / r2;
        ox = dx * f; oy = dy * f;
        return true;
    }
    bool Project(float u, float v, float& x, float& y) const {
        x = u; y = v * kTilt;
        if (v < 0) { float ox, oy; if (!Lens(x, y, ox, oy)) return false; x = ox; y = oy; }
        x += cx; y += cy;
        return true;
    }
    void Add(const float p0[2], const float p1[2], float r, float g, float b, float a, float w, float tail) {
        if (sprites.size() >= (size_t)kMaxSprites) return;
        Sprite s = {{p0[0], p0[1]}, {p1[0], p1[1]}, {r, g, b, a}, w, tail, {0, 0}};
        sprites.push_back(s);
    }

    void Post(Gfx& g) {
        float p[24 * 4] = {};
        auto set = [&](int k, float a, float b, float c, float d) { p[k * 4] = a; p[k * 4 + 1] = b; p[k * 4 + 2] = c; p[k * 4 + 3] = d; };
        // 明るい部分を 1/4 に縮小してぼかす
        set(0, 1.f / W, 1.f / H, 0, 0); set(1, 0.55f, 0, 0, 0);
        g.SetCB(p, 2); g.Draw(psDown.get(), a1.rtv.get(), a1.w, a1.h, {hdr.srv.get()});
        set(0, 1.f / a1.w, 1.f / a1.h, 1, 0); g.SetCB(p, 2); g.Draw(psBlur.get(), b1.rtv.get(), a1.w, a1.h, {a1.srv.get()});
        set(0, 1.f / a1.w, 1.f / a1.h, 0, 1); g.SetCB(p, 2); g.Draw(psBlur.get(), a1.rtv.get(), a1.w, a1.h, {b1.srv.get()});
        // さらに 1/4 (全体の 1/16) に縮小してぼかし、広いにじみを作る
        set(0, 1.f / a1.w, 1.f / a1.h, 0, 0); set(1, 0, 0, 0, 0);
        g.SetCB(p, 2); g.Draw(psDown.get(), a2.rtv.get(), a2.w, a2.h, {a1.srv.get()});
        set(0, 1.f / a2.w, 1.f / a2.h, 1, 0); g.SetCB(p, 2); g.Draw(psBlur.get(), b2.rtv.get(), a2.w, a2.h, {a2.srv.get()});
        set(0, 1.f / a2.w, 1.f / a2.h, 0, 1); g.SetCB(p, 2); g.Draw(psBlur.get(), a2.rtv.get(), a2.w, a2.h, {b2.srv.get()});
        // HDR + ブルーム → トーンマップ → ディザ
        set(2, 0.9f, 1.2f, 1.0f, 0);
        g.SetCB(p, 3); g.Draw(psFinal.get(), g.backRTV.get(), g.w, g.h, {hdr.srv.get(), a1.srv.get(), a2.srv.get()});
    }

public:
    const wchar_t* Name() const override { return L"space"; }

    bool Init(Gfx& g, int w, int h) override {
        W = w; H = h;
        cx = W * 0.5f; cy = H * 0.5f;
        rs = std::min(W, H) * 0.07f;
        kk = rs * rs * 0.25f;
        GM = 7.4f * rs * rs * rs;
        rin = rs * 1.7f; rout = rs * 7.f;

        if (!g.MakePS("space_bake.hlsl", "ps_bake", psBake) || !g.MakePS("space_scene.hlsl", "ps_scene", psScene) ||
            !g.MakeVS("space_sprite.hlsl", "vs_sprite", vsSprite) || !g.MakePS("space_sprite.hlsl", "ps_sprite", psSprite) ||
            !g.MakePS("post.hlsl", "ps_down", psDown) || !g.MakePS("post.hlsl", "ps_blur", psBlur) ||
            !g.MakePS("post.hlsl", "ps_final", psFinal)) return false;

        const DXGI_FORMAT hf = DXGI_FORMAT_R16G16B16A16_FLOAT;
        if (!g.MakeTex(bg, W, H, hf, true) || !g.MakeTex(hdr, W, H, hf, true)) return false;
        int w1 = std::max(1, W / 4), h1 = std::max(1, H / 4), w2 = std::max(1, w1 / 4), h2 = std::max(1, h1 / 4);
        if (!g.MakeTex(a1, w1, h1, hf, true) || !g.MakeTex(b1, w1, h1, hf, true) ||
            !g.MakeTex(a2, w2, h2, hf, true) || !g.MakeTex(b2, w2, h2, hf, true)) return false;

        // 円盤の筋状のむら (U: 角度に周期的、V: 半径の対数)。値を 1/4 にして R16_UNORM に格納
        const int TP = 1024, TR = 256;
        std::vector<uint16_t> data((size_t)TP * TR);
        for (int i = 0; i < TR; i++)
            for (int j = 0; j < TP; j++) {
                float a = (float)j / TP;
                float n = Fbm(a * 24, i * 0.045f, 5, 3, 24);
                float m = Fbm(a * 6 + i * 0.012f, i * 0.02f, 3, 9, 6);
                float arm = 0.5f + 0.5f * std::sin(2 * kPi * (a * 2 + i * 0.006f));
                float v = std::max(0.08f, 0.25f + 1.5f * n * (0.55f + 0.9f * m) + 0.35f * arm);
                data[(size_t)i * TP + j] = (uint16_t)(std::min(1.f, v / 4.f) * 65535.f);
            }
        if (!g.MakeTex(polar, TP, TR, DXGI_FORMAT_R16_UNORM, false, false, data.data(), TP * 2)) return false;

        D3D11_BUFFER_DESC bd = {};
        bd.ByteWidth = sizeof(Sprite) * kMaxSprites; bd.Usage = D3D11_USAGE_DYNAMIC; bd.BindFlags = D3D11_BIND_SHADER_RESOURCE;
        bd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE; bd.MiscFlags = D3D11_RESOURCE_MISC_BUFFER_STRUCTURED; bd.StructureByteStride = sizeof(Sprite);
        if (FAILED(g.dev->CreateBuffer(&bd, nullptr, spriteBuf.put()))) return false;
        D3D11_SHADER_RESOURCE_VIEW_DESC sv = {};
        sv.Format = DXGI_FORMAT_UNKNOWN; sv.ViewDimension = D3D11_SRV_DIMENSION_BUFFER; sv.Buffer.FirstElement = 0; sv.Buffer.NumElements = kMaxSprites;
        if (FAILED(g.dev->CreateShaderResourceView(spriteBuf.get(), &sv, spriteSrv.put()))) return false;

        // 背景を 1 回だけ焼き込む
        float p[8] = {cx, cy, rs, kk, (float)W, (float)H, 0, 0};
        g.SetCB(p, 2);
        g.Draw(psBake.get(), bg.rtv.get(), W, H, {});

        stars.resize(std::min(1500, std::max(150, W * H / 3500)));
        for (auto& s : stars) {
            float t = rng.f();
            float c[3] = {1, 1, 1};
            if (t < 0.2f) { c[0] = 1.f; c[1] = 0.78f; c[2] = 0.55f; } else if (t >= 0.7f) { c[0] = 0.7f; c[1] = 0.82f; c[2] = 1.f; }
            s = {rng.range(0, (float)W), rng.range(0, (float)H), std::pow(rng.f(), 2.5f), rng.range(0, 6.28f), c[0], c[1], c[2]};
        }
        dust.assign(500, Dust{0, 0, 0, 0, 0, 0});
        sprites.reserve(kMaxSprites);
        return true;
    }

    void Click(float wx, float wy) override {
        float x = wx - cx, y = wy - cy;
        for (int i = 0; i < 70; i++) {  // クリック位置から塵を投げ込む
            Dust& p = dust[dnext++ % dust.size()];
            float j = rs * 0.2f;
            float u = x + rng.range(-j, j), v = (y + rng.range(-j, j)) / kTilt;
            float r = std::max(std::hypot(u, v), rs * 1.8f);
            float vc = std::sqrt(GM / r) * rng.range(0.5f, 0.85f);
            float a = std::atan2(v, u);
            p = {u, v, -std::sin(a) * vc, std::cos(a) * vc, 1.f, 22.f};
        }
    }

    void Frame(Gfx& g, float dt) override {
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
        // スプライトを組み立てる (星: レンズで曲がる点、塵: 光の尾)
        sprites.clear();
        const float unit = H / 540.f;
        for (auto& s : stars) {
            float x = std::fmod(s.x + time * 2.f * unit, (float)W), ox, oy;
            if (!Lens(x - cx, s.y - cy, ox, oy)) continue;
            float tw = (0.75f + 0.25f * std::sin(time * 2.3f + s.ph)) * (0.35f + 0.65f * s.br);
            float pt[2] = {cx + ox, cy + oy};
            Add(pt, pt, s.cr, s.cg, s.cb, tw * (0.9f + 0.9f * s.br), 2.2f + 2.6f * s.br, 0);
        }
        for (auto& d : dust) {
            if (d.life <= 0) continue;
            float r = std::hypot(d.u, d.v);
            float hot = std::min(1.f, std::max(0.f, rs * 2.5f / r - 0.25f));
            float cr = 1.f + (0.85f - 1.f) * hot, cg = 0.55f + (0.92f - 0.55f) * hot, cb = 0.25f + (1.f - 0.25f) * hot;
            cr += (0.9f - cr) * d.tint; cg += (0.35f - cg) * d.tint; cb += (1.f - cb) * d.tint;
            float x0, y0, x1, y1, tl = 0.22f;
            if (!Project(d.u, d.v, x1, y1) || !Project(d.u - d.vu * tl, d.v - d.vv * tl, x0, y0)) continue;
            float p0[2] = {x0, y0}, p1[2] = {x1, y1};
            Add(p0, p1, cr, cg, cb, 1.5f * std::min(1.f, d.life * 0.5f), 2.2f, 1);
        }
        D3D11_MAPPED_SUBRESOURCE m;
        if (!sprites.empty() && SUCCEEDED(g.ctx->Map(spriteBuf.get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
            memcpy(m.pData, sprites.data(), sprites.size() * sizeof(Sprite));
            g.ctx->Unmap(spriteBuf.get(), 0);
        }

        // 1) 背景 + 円盤 → HDR
        float p[24 * 4] = {cx, cy, rs, kk, (float)W, (float)H, time, GM, rin, rout, kTilt, 0};
        g.SetCB(p, 3);
        g.Draw(psScene.get(), hdr.rtv.get(), W, H, {bg.srv.get(), polar.srv.get()});

        // 2) 星と塵を加算で重ねる
        if (!sprites.empty()) {
            float q[4] = {(float)W, (float)H, 0, 0};
            g.SetCB(q, 1);
            ID3D11RenderTargetView* r = hdr.rtv.get();
            g.ctx->OMSetRenderTargets(1, &r, nullptr);
            D3D11_VIEWPORT vp = {0, 0, (float)W, (float)H, 0, 1};
            g.ctx->RSSetViewports(1, &vp);
            g.ctx->OMSetBlendState(g.blendAdd.get(), nullptr, 0xffffffff);
            g.ctx->VSSetShader(vsSprite.get(), nullptr, 0);
            g.ctx->PSSetShader(psSprite.get(), nullptr, 0);
            ID3D11ShaderResourceView* sv = spriteSrv.get();
            g.ctx->VSSetShaderResources(0, 1, &sv);
            g.ctx->DrawInstanced(6, (UINT)sprites.size(), 0, 0);
            g.Unbind();
            g.ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
        }
        // 3) ブルームと仕上げ
        Post(g);
    }
};
}  // namespace

GpuEffect* CreateGpuSpace() { return new GpuSpace; }
