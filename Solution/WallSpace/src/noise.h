#pragma once
// 手続き的ノイズ (値ノイズと fbm) と小さな色ユーティリティ。CPU/GPU の両方の描画で共有する。
#include <cmath>
#include <cstdint>
#include <algorithm>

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
inline float VNoise(float x, float y, uint32_t seed, int wrapX) {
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
inline float Fbm(float x, float y, int oct, uint32_t seed, int wrapX = 0) {
    float s = 0, amp = 0.5f, norm = 0;
    for (int i = 0; i < oct; i++) {
        s += amp * VNoise(x, y, seed + i * 17, wrapX);
        norm += amp; amp *= 0.5f; x *= 2; y *= 2; wrapX *= 2;
    }
    return s / norm;
}
struct V3 { float r, g, b; };
inline V3 Mix(V3 a, V3 b, float t) { return {a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t}; }
