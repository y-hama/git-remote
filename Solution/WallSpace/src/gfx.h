#pragma once
// Direct3D11 の薄いラッパ。壁紙ウィンドウにスワップチェーンを作り、全画面パスを描くための部品を提供する。
#ifndef NOMINMAX
#define NOMINMAX   // windows.h の min/max マクロが std::min/std::max を壊すのを防ぐ
#endif
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <d3d11.h>
#include <dxgi1_2.h>
#include <d3dcompiler.h>
#include <string>
#include <initializer_list>
#include "effect.h"

void SetLogPath(const std::wstring& path);
void Log(const char* fmt, ...);

template <class T> struct Com {
    T* p = nullptr;
    Com() = default;
    Com(const Com&) = delete;
    Com& operator=(const Com&) = delete;
    ~Com() { reset(); }
    void reset() { if (p) { p->Release(); p = nullptr; } }
    T** put() { reset(); return &p; }
    T* get() const { return p; }
    T* operator->() const { return p; }
    explicit operator bool() const { return p != nullptr; }
};

struct Tex {
    Com<ID3D11Texture2D> tex;
    Com<ID3D11ShaderResourceView> srv;
    Com<ID3D11RenderTargetView> rtv;
    int w = 0, h = 0, mips = 1;
};

struct Gfx {
    Com<ID3D11Device> dev;
    Com<ID3D11DeviceContext> ctx;
    Com<IDXGISwapChain1> sc;
    Com<ID3D11RenderTargetView> backRTV;
    Com<ID3D11VertexShader> vsFull;
    Com<ID3D11Buffer> cb;
    Com<ID3D11SamplerState> samp[4];  // 0:線形/クランプ 1:線形/周期 2:点/クランプ 3:線形/U周期・Vクランプ
    Com<ID3D11BlendState> blendAdd;
    Com<ID3D11RasterizerState> rast;
    int w = 0, h = 0;
    std::wstring shaderDir;

    bool Init(HWND wnd, int W, int H, const std::wstring& shaderDirectory);
    bool Present();  // 失敗 (デバイス消失など) なら false

    bool MakePS(const char* file, const char* entry, Com<ID3D11PixelShader>& out);
    bool MakeVS(const char* file, const char* entry, Com<ID3D11VertexShader>& out);
    // fmt のテクスチャ。rt: レンダーターゲットにする。mips: ミップ全段 (GenerateMips 用)。init: 初期データ
    bool MakeTex(Tex& t, int W, int H, DXGI_FORMAT fmt, bool rt, bool mips = false, const void* init = nullptr, UINT pitch = 0);

    void SetCB(const float* vec4s, int count);  // float4 を count 個 (最大 24)
    // 全画面パスを 1 回描く
    void Draw(ID3D11PixelShader* ps, ID3D11RenderTargetView* rtv, int W, int H,
              std::initializer_list<ID3D11ShaderResourceView*> srvs, bool additive = false);
    void Unbind();

private:
    std::string Source(const char* file);
    bool Compile(const char* file, const char* entry, const char* profile, ID3DBlob** blob);
};

// 描画ロジックを GPU 側に持つエフェクト
struct GpuEffect {
    virtual ~GpuEffect() {}
    virtual const wchar_t* Name() const = 0;
    virtual bool Init(Gfx& g, int worldW, int worldH) = 0;
    virtual void Click(float wx, float wy) = 0;
    virtual void Frame(Gfx& g, float dt) = 0;  // 更新して backRTV に描く (Present は呼び出し側)
    virtual int FrameMs() const { return 33; }
};

GpuEffect* CreateGpuEffect(int index);          // 0:space 1:lenia 2:ripple(CPU 描画を転送)
GpuEffect* CreateCpuBlit(Effect* cpuEffect);    // CPU で描いた画像を GPU で表示 (GPU 版が使えないときの代替)
GpuEffect* CreateGpuSpace();
GpuEffect* CreateGpuLenia();
