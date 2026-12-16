// 全シェーダ共通 (実行時に各シェーダの先頭へ連結してコンパイルする)
cbuffer CB : register(b0) { float4 P[24]; };

SamplerState sLin   : register(s0);  // 線形・クランプ
SamplerState sWrap  : register(s1);  // 線形・周期
SamplerState sPt    : register(s2);  // 点・クランプ
SamplerState sPolar : register(s3);  // 線形・U 周期 / V クランプ

static const float PI = 3.14159265;

struct VOut { float4 pos : SV_Position; float2 uv : TEXCOORD0; };

// 全画面三角形 (頂点バッファ不要)
VOut vs_full(uint id : SV_VertexID) {
    VOut o;
    float2 uv = float2((id << 1) & 2, id & 2);
    o.uv = uv;
    o.pos = float4(uv * float2(2, -2) + float2(-1, 1), 0, 1);
    return o;
}

float hash12(float2 p) {
    float3 p3 = frac(float3(p.xyx) * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return frac((p3.x + p3.y) * p3.z);
}
float vnoise(float2 p) {
    float2 i = floor(p), f = frac(p);
    f = f * f * (3.0 - 2.0 * f);
    float a = hash12(i), b = hash12(i + float2(1, 0)), c = hash12(i + float2(0, 1)), d = hash12(i + float2(1, 1));
    return lerp(lerp(a, b, f.x), lerp(c, d, f.x), f.y);
}
float fbm(float2 p, int oct) {
    float s = 0, amp = 0.5, n = 0;
    for (int i = 0; i < oct; i++) {
        s += amp * vnoise(p);
        n += amp; amp *= 0.5; p = p * 2.0 + 17.0;
    }
    return s / n;
}
// 出力直前のディザ (グラデーションの段差を消す)
float3 dither(float3 c, float2 pix) {
    return c + (hash12(pix) - 0.5) * (1.5 / 255.0);
}
