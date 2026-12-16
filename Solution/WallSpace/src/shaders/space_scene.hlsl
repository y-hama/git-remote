// 毎フレーム: 焼き込み済みの背景 + 降着円盤 (HDR)
// P[0] = (cx, cy, rs, kk)   P[1] = (幅, 高さ, 時間, GM)   P[2] = (rin, rout, tilt, 0)
Texture2D bgTex : register(t0);
Texture2D polarTex : register(t1);   // 円盤の周方向ノイズ (U: 角度, V: 半径の対数)

float3 tempColor(float t) {
    float3 c0 = float3(0.45, 0.07, 0.05), c1 = float3(1.0, 0.38, 0.10), c2 = float3(1.0, 0.74, 0.40),
           c3 = float3(1.0, 0.93, 0.82), c4 = float3(0.78, 0.88, 1.0);
    t = clamp(t, 0.0, 0.9999) * 4.0;
    if (t < 1.0) return lerp(c0, c1, t);
    if (t < 2.0) return lerp(c1, c2, t - 1.0);
    if (t < 3.0) return lerp(c2, c3, t - 2.0);
    return lerp(c3, c4, t - 3.0);
}

float4 ps_scene(VOut i) : SV_Target {
    float2 c = P[0].xy; float rs = P[0].z, kk = P[0].w;
    float2 res = P[1].xy; float time = P[1].z, GM = P[1].w;
    float rin = P[2].x, rout = P[2].y, tilt = P[2].z;
    float3 col = bgTex.Load(int3(int2(i.pos.xy), 0)).rgb;

    float2 d = i.pos.xy - c;
    float u = d.x, v = d.y / tilt, mag = 1.0;
    bool ok = true;
    if (d.y < 0.0) {   // 奥側は重力レンズで頭上にアーチを描く。赤道付近は直接像となめらかに混ぜる
        float rp = length(d);
        float disc2 = rp * rp - 4.0 * kk;
        if (disc2 < 0.0) { ok = false; }
        else {
            float r = (rp + sqrt(disc2)) * 0.5;
            float2 s = d * (r / rp);
            float w = smoothstep(0.0, 0.45 * rs, -d.y);
            u = lerp(d.x, s.x, w);
            v = lerp(d.y, s.y, w) / tilt;
            mag = 1.0 + 0.25 * w;
        }
    }
    float r = length(float2(u, v));
    if (ok && r > rin * 0.9 && r < rout * 1.05) {
        float edge = smoothstep(rin * 0.97, rin * 1.22, r) * (1.0 - smoothstep(rout * 0.45, rout, r));
        if (edge > 0.002) {
            float cosE = sqrt(1.0 - tilt * tilt);
            float beam = u / r * cosE * 0.33;                     // ドップラー: 近づく側が明るく青白い
            float I = pow(rin / r, 1.75) * edge * mag * pow(max(1.0 + beam, 0.0), 2.2);
            float t = pow(rin / r, 0.62) * (1.0 + 0.28 * beam);
            float3 cc = tempColor(t * 0.95 - 0.02);
            // 差動回転する筋状のむら
            float ri = log(max(r, rin) / rin) / log(rout / rin);
            float om = 0.5 * sqrt(GM / (r * r * r)) / (2.0 * PI);
            float ph = atan2(v, u) / (2.0 * PI) + 1.0 - om * time;
            float m = polarTex.SampleLevel(sPolar, float2(ph, ri), 0).r * 4.0;   // R16_UNORM に 1/4 して格納している
            col += cc * (I * 0.95 * m);
        }
    }
    return float4(col, 1);
}
