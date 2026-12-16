// 格子 → 中間解像度 (Catmull-Rom 双三次、周期境界)。 P[0] = (gw, gh, U, 0)
Texture2D st : register(t0);

void cr(float t, out float w[4]) {
    float t2 = t * t, t3 = t2 * t;
    w[0] = 0.5 * (-t3 + 2.0 * t2 - t);
    w[1] = 0.5 * (3.0 * t3 - 5.0 * t2 + 2.0);
    w[2] = 0.5 * (-3.0 * t3 + 4.0 * t2 + t);
    w[3] = 0.5 * (t3 - t2);
}
int wrapi(int a, int n) { return ((a % n) + n) % n; }

float4 ps_up(VOut i) : SV_Target {
    int gw = (int)P[0].x, gh = (int)P[0].y;
    float2 f = i.pos.xy / P[0].z - 0.5;
    int2 i0 = (int2)floor(f);
    float2 t = f - float2(i0);
    float wx[4], wy[4];
    cr(t.x, wx); cr(t.y, wy);
    float2 acc = 0;
    [unroll] for (int j = 0; j < 4; j++) {
        [unroll] for (int k = 0; k < 4; k++) {
            float2 s = st.Load(int3(wrapi(i0.x - 1 + k, gw), wrapi(i0.y - 1 + j, gh), 0)).rg;
            acc += s * (wx[k] * wy[j]);
        }
    }
    return float4(max(acc, 0.0), 0, 1);
}
