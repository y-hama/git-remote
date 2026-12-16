#pragma once
// エフェクト共通部。Windows に依存しないので、他 OS でもロジックを検証できる。
#include <cstdint>
#include <cmath>
#include <vector>
#include <algorithm>

struct Rng {
    uint32_t s = 2463534242u;
    uint32_t next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s; }
    float f() { return (next() >> 8) * (1.f / 16777216.f); }
    float range(float a, float b) { return a + (b - a) * f(); }
};

// 0x00RRGGBB の小さなピクセルバッファ。画面へは引き伸ばして表示する。
struct Buffer {
    int w = 0, h = 0;
    std::vector<uint32_t> px;
    void Resize(int W, int H) { w = W; h = H; px.assign((size_t)W * H, 0); }
    void Clear() { std::fill(px.begin(), px.end(), 0u); }
    void Fade(int num) {  // 各チャンネルに num/256 を掛ける (残像用)。R,B と G を 2 組でまとめて計算
        for (auto& p : px) {
            uint32_t rb = (((p & 0x00FF00FFu) * num) >> 8) & 0x00FF00FFu;
            uint32_t g = (((p & 0x0000FF00u) * num) >> 8) & 0x0000FF00u;
            p = rb | g;
        }
    }
    void Add(int x, int y, int r, int g, int b) {
        if ((unsigned)x >= (unsigned)w || (unsigned)y >= (unsigned)h) return;
        uint32_t& p = px[(size_t)y * w + x];
        int B = std::min(255, (int)(p & 255) + b), G = std::min(255, (int)((p >> 8) & 255) + g),
            R = std::min(255, (int)((p >> 16) & 255) + r);
        p = (R << 16) | (G << 8) | B;
    }
};

// 描画バッファの縮小率。通常は 1.0 (モニタの実解像度)。
// 複数枚の 4K など巨大なデスクトップでメモリが膨らまないよう、総画素数に上限を設ける。
inline float PickScale(int w, int h, float maxPixels = 4.2e6f) {
    float px = (float)w * h;
    return px <= maxPixels ? 1.f : std::sqrt(px / maxPixels);
}

struct Effect {
    virtual ~Effect() {}
    virtual const wchar_t* Name() const = 0;
    virtual void Init(int worldW, int worldH) = 0;      // 仮想デスクトップのピクセルサイズ
    virtual void Click(float wx, float wy) = 0;          // ワールド座標でのクリック
    virtual void Update(float dt) = 0;
    virtual void Render() = 0;
    virtual const Buffer& Pixels() const = 0;
    virtual int FrameMs() const { return 33; }           // 次フレームまでの間隔 (静止中は伸ばす)
};

enum { kEffectCount = 3 };
Effect* CreateEffect(int index);                         // 0:space 1:lenia 2:ripple
int FindEffect(const wchar_t* name);                     // 見つからなければ -1
