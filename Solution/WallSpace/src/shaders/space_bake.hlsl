// 宇宙の背景を 1 回だけ焼き込む: 重力レンズで歪めた天の川と星雲、細かな星、影とフォトンリング
// P[0] = (cx, cy, rs, kk)   P[1] = (幅, 高さ, 0, 0)
float3 nebula(float2 src, float2 res) {
    float inv = 1.0 / res.y;
    float2 q = src * inv * 2.4;
    float ba = 0.55;
    float t = (src.x * sin(ba) - src.y * cos(ba)) * inv;       // 天の川の帯からの距離
    float band = exp(-t * t / 0.07);
    float n1 = fbm(q * 1.6, 5), n2 = fbm(q * 3.1 + 7.0, 4);
    float cloud = smoothstep(0.38, 0.78, n1) * (0.25 + 0.75 * band);
    float lanes = 1.0 - 0.65 * smoothstep(0.5, 0.75, fbm(q * 4.0 + float2(0, 3), 4)) * band;  // 暗黒星雲
    float3 c = lerp(lerp(float3(0.05, 0.10, 0.38), float3(0.07, 0.45, 0.50), n2), float3(0.62, 0.13, 0.42), smoothstep(0.45, 0.8, n2) * 0.8);
    float I = (cloud * 0.55 + band * 0.10 * n1) * lanes;
    return c * I + float3(0.006, 0.0084, 0.012);
}

float4 ps_bake(VOut i) : SV_Target {
    float2 c = P[0].xy; float rs = P[0].z, kk = P[0].w; float2 res = P[1].xy;
    float2 d = i.pos.xy - c;
    float rp = length(d);
    if (rp < rs * 0.995) return float4(0, 0, 0, 1);       // ホライズン内は黒
    float r = (rp + sqrt(max(rp * rp - 4.0 * kk, 0.0))) * 0.5;   // レンズの逆変換
    float2 src = c + d * (r / rp);
    float3 col = nebula(src, res);
    // 細かな星 (元の空の座標でセルごとに生成。レンズで拡大される)
    float2 g = floor(src / 5.0);
    if (hash12(g) < 0.14) {
        float2 sp = (g + 0.2 + 0.6 * float2(hash12(g + 1.7), hash12(g + 5.3))) * 5.0;
        float br = pow(hash12(g + 9.1), 3.0);
        float dd = length(src - sp);
        col += (0.15 + 0.6 * br) * smoothstep(1.4, 0.0, dd) * float3(1.0, 1.0, 1.1);
    }
    // フォトンリングとホライズン周辺の光
    float ring = 0.8 * exp(-((rp - rs * 1.008) * (rp - rs * 1.008)) / (2.0 * (0.007 * rs) * (0.007 * rs)));
    float halo = 0.35 * exp(-(rp - rs) / (0.25 * rs));
    col += float3(0.9 * ring + halo * 0.5, 0.75 * ring + halo * 0.35, 0.5 * ring + halo * 0.25);
    return float4(col, 1);
}
