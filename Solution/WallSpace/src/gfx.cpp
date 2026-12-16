#include "gfx.h"
#include <dxgi1_6.h>
#include <cstdio>
#include <cstring>
#include <cstdarg>
#include <vector>

static std::wstring g_logPath;
void SetLogPath(const std::wstring& path) { g_logPath = path; }
void Log(const char* fmt, ...) {
    if (g_logPath.empty()) return;
    FILE* f = _wfopen(g_logPath.c_str(), L"a");
    if (!f) return;
    SYSTEMTIME t; GetLocalTime(&t);
    fprintf(f, "[%02d:%02d:%02d] ", t.wHour, t.wMinute, t.wSecond);
    va_list ap; va_start(ap, fmt); vfprintf(f, fmt, ap); va_end(ap);
    fputc('\n', f);
    fclose(f);
}

std::string Gfx::Source(const char* file) {
    std::string out;
    for (const char* name : {"common.hlsl", file}) {
        std::wstring path = shaderDir + L"\\" + std::wstring(name, name + strlen(name));
        FILE* f = _wfopen(path.c_str(), L"rb");
        if (!f) { Log("shader not found: %s", name); return std::string(); }
        char buf[4096]; size_t n;
        while ((n = fread(buf, 1, sizeof buf, f)) > 0) out.append(buf, n);
        fclose(f);
        out += "\n";
    }
    return out;
}

bool Gfx::Compile(const char* file, const char* entry, const char* profile, ID3DBlob** blob) {
    std::string src = Source(file);
    if (src.empty()) return false;
    Com<ID3DBlob> err;
    HRESULT hr = D3DCompile(src.data(), src.size(), file, nullptr, nullptr, entry, profile,
                            D3DCOMPILE_OPTIMIZATION_LEVEL3, 0, blob, err.put());
    if (FAILED(hr)) {
        Log("shader compile failed: %s:%s (0x%08lx)\n%s", file, entry, (unsigned long)hr,
            err ? (const char*)err->GetBufferPointer() : "(no message)");
        return false;
    }
    return true;
}

bool Gfx::MakePS(const char* file, const char* entry, Com<ID3D11PixelShader>& out) {
    Com<ID3DBlob> b;
    if (!Compile(file, entry, "ps_5_0", b.put())) return false;
    return SUCCEEDED(dev->CreatePixelShader(b->GetBufferPointer(), b->GetBufferSize(), nullptr, out.put()));
}
bool Gfx::MakeVS(const char* file, const char* entry, Com<ID3D11VertexShader>& out) {
    Com<ID3DBlob> b;
    if (!Compile(file, entry, "vs_5_0", b.put())) return false;
    return SUCCEEDED(dev->CreateVertexShader(b->GetBufferPointer(), b->GetBufferSize(), nullptr, out.put()));
}

bool Gfx::Init(HWND wnd, int W, int H, const std::wstring& shaderDirectory) {
    w = W; h = H; shaderDir = shaderDirectory;
    if (W > 16384 || H > 16384) { Log("desktop too large for D3D11 texture: %dx%d", W, H); return false; }
    // 省電力のアダプタ (CPU 内蔵のグラフィックスがあればそれ) を選ぶ。壁紙は常時動くので、外付け GPU を起こさない
    Com<IDXGIFactory1> f1;
    Com<IDXGIAdapter1> pick;
    if (SUCCEEDED(CreateDXGIFactory1(__uuidof(IDXGIFactory1), (void**)f1.put()))) {
        Com<IDXGIFactory6> f6;
        if (SUCCEEDED(f1->QueryInterface(__uuidof(IDXGIFactory6), (void**)f6.put())))   // Windows 10 1803 以降
            f6->EnumAdapterByGpuPreference(0, DXGI_GPU_PREFERENCE_MINIMUM_POWER, __uuidof(IDXGIAdapter1), (void**)pick.put());
        if (!pick) {   // 古い Windows: ソフトウェアを除き、専用メモリが最も少ない (= 内蔵らしい) ものを選ぶ
            SIZE_T best = (SIZE_T)-1;
            for (UINT i = 0;; i++) {
                Com<IDXGIAdapter1> a;
                if (f1->EnumAdapters1(i, a.put()) == DXGI_ERROR_NOT_FOUND) break;
                DXGI_ADAPTER_DESC1 d; a->GetDesc1(&d);
                if (d.Flags & DXGI_ADAPTER_FLAG_SOFTWARE) continue;
                if (d.DedicatedVideoMemory < best) { best = d.DedicatedVideoMemory; pick.reset(); pick.p = a.p; a.p = nullptr; }
            }
        }
        if (pick) {
            DXGI_ADAPTER_DESC1 d; pick->GetDesc1(&d);
            char name[128]; WideCharToMultiByte(CP_UTF8, 0, d.Description, -1, name, sizeof name, nullptr, nullptr);
            Log("adapter: %s (dedicated VRAM %zu MB)", name, (size_t)(d.DedicatedVideoMemory >> 20));
        }
    }
    const D3D_FEATURE_LEVEL levels[] = {D3D_FEATURE_LEVEL_11_0};
    D3D_FEATURE_LEVEL got;
    HRESULT hr = D3D11CreateDevice(pick.get(), pick ? D3D_DRIVER_TYPE_UNKNOWN : D3D_DRIVER_TYPE_HARDWARE, nullptr,
                                   D3D11_CREATE_DEVICE_BGRA_SUPPORT, levels, 1, D3D11_SDK_VERSION, dev.put(), &got, ctx.put());
    if (FAILED(hr)) { Log("D3D11CreateDevice failed 0x%08lx", (unsigned long)hr); return false; }

    Com<IDXGIDevice> dxgiDev; Com<IDXGIAdapter> adapter; Com<IDXGIFactory2> factory;
    if (FAILED(dev->QueryInterface(__uuidof(IDXGIDevice), (void**)dxgiDev.put())) ||
        FAILED(dxgiDev->GetAdapter(adapter.put())) ||
        FAILED(adapter->GetParent(__uuidof(IDXGIFactory2), (void**)factory.put()))) { Log("DXGI factory failed"); return false; }
    DXGI_SWAP_CHAIN_DESC1 sd = {};
    sd.Width = W; sd.Height = H; sd.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
    sd.SampleDesc.Count = 1; sd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT; sd.BufferCount = 1;
    sd.SwapEffect = DXGI_SWAP_EFFECT_DISCARD; sd.Scaling = DXGI_SCALING_STRETCH; sd.AlphaMode = DXGI_ALPHA_MODE_IGNORE;
    hr = factory->CreateSwapChainForHwnd(dev.get(), wnd, &sd, nullptr, nullptr, sc.put());
    if (FAILED(hr)) { Log("CreateSwapChainForHwnd failed 0x%08lx", (unsigned long)hr); return false; }
    factory->MakeWindowAssociation(wnd, DXGI_MWA_NO_ALT_ENTER | DXGI_MWA_NO_WINDOW_CHANGES);

    Com<ID3D11Texture2D> back;
    if (FAILED(sc->GetBuffer(0, __uuidof(ID3D11Texture2D), (void**)back.put())) ||
        FAILED(dev->CreateRenderTargetView(back.get(), nullptr, backRTV.put()))) { Log("back buffer RTV failed"); return false; }

    if (!MakeVS("post.hlsl", "vs_full", vsFull)) return false;

    D3D11_BUFFER_DESC bd = {};
    bd.ByteWidth = 24 * 16; bd.Usage = D3D11_USAGE_DYNAMIC; bd.BindFlags = D3D11_BIND_CONSTANT_BUFFER; bd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    if (FAILED(dev->CreateBuffer(&bd, nullptr, cb.put()))) return false;
    ID3D11Buffer* b = cb.get();
    ctx->VSSetConstantBuffers(0, 1, &b);
    ctx->PSSetConstantBuffers(0, 1, &b);

    struct { D3D11_FILTER f; D3D11_TEXTURE_ADDRESS_MODE u, v; } sm[4] = {
        {D3D11_FILTER_MIN_MAG_MIP_LINEAR, D3D11_TEXTURE_ADDRESS_CLAMP, D3D11_TEXTURE_ADDRESS_CLAMP},
        {D3D11_FILTER_MIN_MAG_MIP_LINEAR, D3D11_TEXTURE_ADDRESS_WRAP, D3D11_TEXTURE_ADDRESS_WRAP},
        {D3D11_FILTER_MIN_MAG_MIP_POINT, D3D11_TEXTURE_ADDRESS_CLAMP, D3D11_TEXTURE_ADDRESS_CLAMP},
        {D3D11_FILTER_MIN_MAG_MIP_LINEAR, D3D11_TEXTURE_ADDRESS_WRAP, D3D11_TEXTURE_ADDRESS_CLAMP}};
    ID3D11SamplerState* ss[4];
    for (int i = 0; i < 4; i++) {
        D3D11_SAMPLER_DESC d = {};
        d.Filter = sm[i].f; d.AddressU = sm[i].u; d.AddressV = sm[i].v; d.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
        d.MaxLOD = D3D11_FLOAT32_MAX; d.ComparisonFunc = D3D11_COMPARISON_NEVER;
        if (FAILED(dev->CreateSamplerState(&d, samp[i].put()))) return false;
        ss[i] = samp[i].get();
    }
    ctx->VSSetSamplers(0, 4, ss);
    ctx->PSSetSamplers(0, 4, ss);

    D3D11_BLEND_DESC bl = {};
    bl.RenderTarget[0].BlendEnable = TRUE;
    bl.RenderTarget[0].SrcBlend = D3D11_BLEND_ONE; bl.RenderTarget[0].DestBlend = D3D11_BLEND_ONE; bl.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
    bl.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE; bl.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_ONE; bl.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
    bl.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
    if (FAILED(dev->CreateBlendState(&bl, blendAdd.put()))) return false;

    D3D11_RASTERIZER_DESC rd = {};
    rd.FillMode = D3D11_FILL_SOLID; rd.CullMode = D3D11_CULL_NONE; rd.DepthClipEnable = TRUE;
    if (FAILED(dev->CreateRasterizerState(&rd, rast.put()))) return false;
    ctx->RSSetState(rast.get());
    ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    Log("D3D11 ready: %dx%d", W, H);
    return true;
}

bool Gfx::Present() {
    HRESULT hr = sc->Present(1, 0);
    if (FAILED(hr)) { Log("Present failed 0x%08lx (removed reason 0x%08lx)", (unsigned long)hr, (unsigned long)dev->GetDeviceRemovedReason()); return false; }
    return true;
}

bool Gfx::MakeTex(Tex& t, int W, int H, DXGI_FORMAT fmt, bool rt, bool mips, const void* init, UINT pitch) {
    D3D11_TEXTURE2D_DESC d = {};
    d.Width = W; d.Height = H; d.MipLevels = mips ? 0 : 1; d.ArraySize = 1; d.Format = fmt; d.SampleDesc.Count = 1;
    d.Usage = D3D11_USAGE_DEFAULT; d.BindFlags = D3D11_BIND_SHADER_RESOURCE | (rt ? D3D11_BIND_RENDER_TARGET : 0);
    d.MiscFlags = mips ? D3D11_RESOURCE_MISC_GENERATE_MIPS : 0;
    D3D11_SUBRESOURCE_DATA sd = {init, pitch, 0};
    if (FAILED(dev->CreateTexture2D(&d, (init && !mips) ? &sd : nullptr, t.tex.put()))) { Log("CreateTexture2D failed %dx%d fmt=%d", W, H, (int)fmt); return false; }
    if (init && mips) ctx->UpdateSubresource(t.tex.get(), 0, nullptr, init, pitch, 0);
    D3D11_TEXTURE2D_DESC got; t.tex->GetDesc(&got);
    t.w = W; t.h = H; t.mips = got.MipLevels;
    if (FAILED(dev->CreateShaderResourceView(t.tex.get(), nullptr, t.srv.put()))) return false;
    if (rt && FAILED(dev->CreateRenderTargetView(t.tex.get(), nullptr, t.rtv.put()))) return false;
    return true;
}

void Gfx::SetCB(const float* v, int count) {
    D3D11_MAPPED_SUBRESOURCE m;
    if (SUCCEEDED(ctx->Map(cb.get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
        memset(m.pData, 0, 24 * 16);
        memcpy(m.pData, v, (size_t)std::min(count, 24) * 16);
        ctx->Unmap(cb.get(), 0);
    }
}

void Gfx::Unbind() {
    ID3D11ShaderResourceView* none[4] = {};
    ctx->PSSetShaderResources(0, 4, none);
    ctx->VSSetShaderResources(0, 1, none);
}

void Gfx::Draw(ID3D11PixelShader* ps, ID3D11RenderTargetView* rtv, int W, int H,
               std::initializer_list<ID3D11ShaderResourceView*> srvs, bool additive) {
    ID3D11RenderTargetView* r = rtv;
    ctx->OMSetRenderTargets(1, &r, nullptr);
    D3D11_VIEWPORT vp = {0, 0, (float)W, (float)H, 0, 1};
    ctx->RSSetViewports(1, &vp);
    ctx->OMSetBlendState(additive ? blendAdd.get() : nullptr, nullptr, 0xffffffff);
    ctx->VSSetShader(vsFull.get(), nullptr, 0);
    ctx->PSSetShader(ps, nullptr, 0);
    ID3D11ShaderResourceView* v[4] = {};
    int n = 0;
    for (auto s : srvs) if (n < 4) v[n++] = s;
    ctx->PSSetShaderResources(0, 4, v);
    ctx->Draw(3, 0);
    Unbind();
}
