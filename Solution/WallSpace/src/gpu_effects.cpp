// GPU エフェクトの生成と、CPU 描画の画像を転送するだけのエフェクト
#include "gfx.h"

namespace {
class CpuBlit : public GpuEffect {
    Effect* fx;
    Tex tex;
    Com<ID3D11PixelShader> ps;
public:
    explicit CpuBlit(Effect* e) : fx(e) {}
    ~CpuBlit() override { delete fx; }
    const wchar_t* Name() const override { return fx->Name(); }
    int FrameMs() const override { return fx->FrameMs(); }
    bool Init(Gfx& g, int w, int h) override {
        fx->Init(w, h);
        const Buffer& b = fx->Pixels();
        D3D11_TEXTURE2D_DESC d = {};
        d.Width = b.w; d.Height = b.h; d.MipLevels = 1; d.ArraySize = 1; d.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
        d.SampleDesc.Count = 1; d.Usage = D3D11_USAGE_DYNAMIC; d.BindFlags = D3D11_BIND_SHADER_RESOURCE; d.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
        if (FAILED(g.dev->CreateTexture2D(&d, nullptr, tex.tex.put()))) return false;
        if (FAILED(g.dev->CreateShaderResourceView(tex.tex.get(), nullptr, tex.srv.put()))) return false;
        return g.MakePS("post.hlsl", "ps_blit", ps);
    }
    void Click(float x, float y) override { fx->Click(x, y); }
    void Frame(Gfx& g, float dt) override {
        fx->Update(dt);
        fx->Render();
        const Buffer& b = fx->Pixels();
        D3D11_MAPPED_SUBRESOURCE m;
        if (SUCCEEDED(g.ctx->Map(tex.tex.get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
            for (int y = 0; y < b.h; y++) memcpy((char*)m.pData + (size_t)y * m.RowPitch, &b.px[(size_t)y * b.w], (size_t)b.w * 4);
            g.ctx->Unmap(tex.tex.get(), 0);
        }
        float p[8] = {1.f / b.w, 1.f / b.h, 0, 0};
        g.SetCB(p, 1);
        g.Draw(ps.get(), g.backRTV.get(), g.w, g.h, {tex.srv.get()});
    }
};
}  // namespace

GpuEffect* CreateCpuBlit(Effect* e) { return new CpuBlit(e); }

GpuEffect* CreateGpuEffect(int index) {
    switch (((index % kEffectCount) + kEffectCount) % kEffectCount) {
    case 0: return CreateGpuSpace();
    case 1: return CreateGpuLenia();
    default: return CreateCpuBlit(CreateEffect(2));
    }
}
