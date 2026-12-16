// 星と塵を加算で描く。1 つのスプライトは p0 から p1 への細い帯 (星は p0 == p1 の点)
// P[0] = (幅, 高さ, 0, 0)
struct Sprite { float2 p0; float2 p1; float4 col; float w; float tail; float2 pad; };
StructuredBuffer<Sprite> sprites : register(t0);

struct SOut { float4 pos : SV_Position; float2 q : TEXCOORD0; float3 col : COLOR0; float tail : TEXCOORD1; };

SOut vs_sprite(uint vid : SV_VertexID, uint iid : SV_InstanceID) {
    static const float2 corner[6] = { float2(0, 0), float2(1, 0), float2(0, 1), float2(1, 0), float2(1, 1), float2(0, 1) };
    Sprite s = sprites[iid];
    float2 cn = corner[vid];
    float2 a = s.p1 - s.p0;
    float len = length(a);
    float2 dir = len > 1e-4 ? a / len : float2(1, 0);
    float2 nrm = float2(-dir.y, dir.x);
    float hw = s.w * 0.5;
    float2 p = lerp(s.p0, s.p1, cn.x) + dir * hw * (cn.x * 2.0 - 1.0) + nrm * hw * (cn.y * 2.0 - 1.0);
    SOut o;
    o.pos = float4(p.x / P[0].x * 2.0 - 1.0, 1.0 - p.y / P[0].y * 2.0, 0, 1);
    o.q = float2(cn.x, cn.y * 2.0 - 1.0);
    o.col = s.col.rgb * s.col.a;
    o.tail = s.tail;
    return o;
}

float4 ps_sprite(SOut i) : SV_Target {
    float v;
    if (i.tail > 0.5) v = i.q.x * i.q.x * saturate(1.0 - i.q.y * i.q.y);   // 先端が明るい尾
    else { float ax = i.q.x * 2.0 - 1.0; v = exp(-(ax * ax + i.q.y * i.q.y) * 3.0); }     // やわらかい点
    return float4(i.col * v, 0);
}
