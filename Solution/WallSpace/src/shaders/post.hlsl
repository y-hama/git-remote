// ブルームと最終合成。 P[0] = (入力テクセル幅, 入力テクセル高さ, 方向x, 方向y)  P[1].x = 明るい部分の抽出しきい値 (0 なら無効)
Texture2D t0 : register(t0);
Texture2D t1 : register(t1);
Texture2D t2 : register(t2);

// 4x4 の箱フィルタ (双線形 4 回) + 明るい部分の抽出
float4 ps_down(VOut i) : SV_Target {
    float2 tx = P[0].xy;
    float3 c = t0.SampleLevel(sLin, i.uv + float2(-1, -1) * tx, 0).rgb + t0.SampleLevel(sLin, i.uv + float2(1, -1) * tx, 0).rgb
             + t0.SampleLevel(sLin, i.uv + float2(-1, 1) * tx, 0).rgb + t0.SampleLevel(sLin, i.uv + float2(1, 1) * tx, 0).rgb;
    c *= 0.25;
    float thr = P[1].x;
    if (thr > 0.0) c = max(c - thr, 0.0);
    return float4(c, 1);
}

// ガウスぼかし (双線形サンプルで 9 タップを 5 回に)
float4 ps_blur(VOut i) : SV_Target {
    float2 step = P[0].zw * P[0].xy;
    float3 c = t0.SampleLevel(sLin, i.uv, 0).rgb * 0.2270270270;
    c += (t0.SampleLevel(sLin, i.uv + step * 1.3846153846, 0).rgb + t0.SampleLevel(sLin, i.uv - step * 1.3846153846, 0).rgb) * 0.3162162162;
    c += (t0.SampleLevel(sLin, i.uv + step * 3.2307692308, 0).rgb + t0.SampleLevel(sLin, i.uv - step * 3.2307692308, 0).rgb) * 0.0702702703;
    return float4(c, 1);
}

// HDR + ブルーム → トーンマップ → ディザ。 P[2] = (ブルーム強度 近, 遠, 露出, 0)
float4 ps_final(VOut i) : SV_Target {
    float3 c = t0.SampleLevel(sLin, i.uv, 0).rgb;
    c += t1.SampleLevel(sLin, i.uv, 0).rgb * P[2].x + t2.SampleLevel(sLin, i.uv, 0).rgb * P[2].y;
    c = 1.0 - exp(-c * P[2].z);
    return float4(saturate(dither(c, i.pos.xy)), 1);
}

// そのまま表示 (CPU で描いた画像の転送用)
float4 ps_blit(VOut i) : SV_Target {
    return float4(t0.SampleLevel(sLin, i.uv, 0).rgb, 1);
}
