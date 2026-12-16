// Lenia を 1 ステップ進める。状態: R = 細胞の濃さ A, G = 残像 H
// P[0] = (gw, gh, mu, sigma)  P[1] = (dt, 1/カーネル総和, シフトx, シフトy)  P[2] = (fade, 時間, スタンプ数, 0)
// P[4..11] = スタンプ (x, y, 半径, 種)  種 > 0: ノイズの種を撒く  種 < 0: 光の波紋 (残像だけ点灯)
Texture2D st : register(t0);

int wrapi(int a, int n) { return ((a % n) + n) % n; }

float4 ps_step(VOut i) : SV_Target {
    int gw = (int)P[0].x, gh = (int)P[0].y;
    float mu = P[0].z, sg = P[0].w;
    float dt = P[1].x, invSum = P[1].y;
    int sx = (int)P[1].z, sy = (int)P[1].w;
    int2 x = int2(i.pos.xy);
    // 流れに乗せる: 整数セルだけ読み出し位置をずらす (補間によるぼけがない)
    int2 p = int2(wrapi(x.x - sx, gw), wrapi(x.y - sy, gh));
    float4 cur = st.Load(int3(p, 0));
    float u = 0;
    [loop] for (int dy = -9; dy <= 9; dy++) {
        [loop] for (int dx = -9; dx <= 9; dx++) {
            float r = sqrt((float)(dx * dx + dy * dy)) / 9.0;
            if (r > 0.0 && r < 1.0) {
                float w = exp(4.0 - 1.0 / (r * (1.0 - r)));
                u += w * st.Load(int3(wrapi(p.x + dx, gw), wrapi(p.y + dy, gh), 0)).r;
            }
        }
    }
    u *= invSum;
    float g = 2.0 * exp(-(u - mu) * (u - mu) / (2.0 * sg * sg)) - 1.0;
    float a = clamp(cur.r + dt * g, 0.0, 1.0);
    float h = max(cur.g * 0.975, a);
    a *= P[2].x;
    int n = (int)P[2].z;
    [loop] for (int k = 0; k < 8; k++) {
        if (k < n) {
            float4 s = P[4 + k];
            float2 d = float2(p) - s.xy;
            d.x -= gw * round(d.x / gw);
            d.y -= gh * round(d.y / gh);
            float dist = length(d);
            if (dist < s.z) {
                if (s.w > 0.0) a = hash12(float2(p) + s.w * 7.31);
                else h = max(h, 1.0 - dist / s.z);
            }
        }
    }
    return float4(a, h, 0, 1);
}
