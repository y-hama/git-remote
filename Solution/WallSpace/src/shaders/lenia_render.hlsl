// 実解像度への描画: 陰影・縁の虹色・残像・発光。
// P[0] = (幅, 高さ, 0, gw)  P[1] = (gh, オフセットx, オフセットy, 時間)  P[2] = (FW, FH, 0, 0)
// 世界 (周期境界) は画面ぴったりに引き伸ばす。オフセットはセル単位
Texture2D ft : register(t0);      // 中間解像度 (R = A, G = H)
Texture2D stMip : register(t1);   // 格子の状態 (ミップ付き。発光に使う)
Texture2D bgTex : register(t2);   // 深海の背景

float4 ps_render(VOut i) : SV_Target {
    float gw = P[0].w, gh = P[1].x;
    float2 off = P[1].yz; float tt = P[1].w;
    float2 uv = i.pos.xy / P[0].xy - off / float2(gw, gh);
    float2 e = 1.0 / P[2].xy;
    float2 s0 = ft.SampleLevel(sWrap, uv, 0).rg;
    float v = s0.x, hv = s0.y;
    float3 col = 0;
    if (v > 0.01) {
        float gx = (ft.SampleLevel(sWrap, uv + float2(e.x, 0), 0).r - ft.SampleLevel(sWrap, uv - float2(e.x, 0), 0).r) * 3.2;
        float gy = (ft.SampleLevel(sWrap, uv + float2(0, e.y), 0).r - ft.SampleLevel(sWrap, uv - float2(0, e.y), 0).r) * 3.2;
        float nl = 1.0 / sqrt(gx * gx + gy * gy + 1.0);
        float3 n = float3(-gx * nl, -gy * nl, nl);
        float3 L = normalize(float3(cos(tt * 0.05 - 0.9) * 0.55, sin(tt * 0.05 - 0.9) * 0.55, 0.62));
        float3 H = normalize(L + float3(0, 0, 1));
        float diff = max(0.0, dot(n, L));
        float spec = pow(max(0.0, dot(n, H)), 28.0);
        float rim = 1.0 - n.z;
        float vv = min(1.0, v), vs = sqrt(vv);
        float3 base = float3(0.02 + 0.30 * vv * vv * vv, 0.12 + 0.78 * vv * (0.4 + 0.6 * vs), 0.24 + 0.62 * vs * (0.5 + 0.5 * vs));
        float ang = atan2(gy, gx) / (2.0 * PI) + tt * 0.03 + v * 0.6;
        float3 iri = 0.5 + 0.5 * cos(2.0 * PI * (ang + float3(0.0, 0.33, 0.67)));
        float a = smoothstep(0.01, 0.14, v);
        float k = 0.38 + 1.0 * diff;
        col = base * k * a + spec * float3(0.55, 0.60, 0.70) * a + rim * iri * float3(0.55, 0.40, 0.60) * a;
    }
    float tr = hv - v * 0.6 - 0.10;     // 残像 (青紫)
    if (tr > 0.0) col += tr * sqrt(tr) * float3(0.30, 0.14, 0.58);
    float hl = stMip.SampleLevel(sWrap, uv, 2.5).r;   // 発光
    col += hl * float3(0.10, 0.55, 0.65);
    col += bgTex.SampleLevel(sLin, i.pos.xy / P[0].xy, 0).rgb;
    return float4(saturate(dither(col, i.pos.xy)), 1);
}
