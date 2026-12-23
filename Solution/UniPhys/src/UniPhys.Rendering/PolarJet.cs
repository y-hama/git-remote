using ILGPU;
using ILGPU.Algorithms;

namespace UniPhys.Rendering;

/// <summary>
/// 回転するブラックホールの両極から噴き出すジェットの光。磁場が回転のエネルギーを引き出す理論（Blandford–Znajek 1977）の、放物面に近い磁場の形を使う。
/// 長さは GM/c² を1とする。
/// </summary>
/// <remarks>
/// 磁場の束 ψ = r^0.75 (1 − |cosθ|) が一定の面に沿って磁力線が伸び、地平面の回る速さの半分で回る。ガスは、電場と磁場から決まる速さ E × B / B² で動く。
/// 光は、磁場の中を回る電子のシンクロトロン放射。光る電子のエネルギーは、その場所を流れる磁場のエネルギーの一定の割合とみなす。
/// </remarks>
public static class PolarJet
{
    /// <summary>磁力線の形を決める指数。流れの計算と、M87 のジェットの観測された形に近い値（Broderick と Loeb 2009、Nakamura ほか 2018）。</summary>
    public const float Shape = 0.75f;
    /// <summary>電子のエネルギーの分布が E^(−2.2) の時の、放射の磁場への依存と、周波数への依存。</summary>
    private const float field = 1.6f, slope = 0.6f;
    /// <summary>外へ流れ始める高さと、描くのをやめる半径。</summary>
    private const float low = 2.5f, high = 200f;
    /// <summary>見える光の範囲で、強さが周波数の −0.6 乗に比例する光の色。明るさを1とする。</summary>
    private static Float3 Blue => new(0.87f, 0.99f, 1.29f);

    /// <summary>磁場と流れ。Away、Along、Around は、動きの速さの r、θ、φ の成分。Power は、流れる磁場のエネルギー。Still は、ガスと一緒に動く人が測る磁場の強さ。</summary>
    public readonly struct State(float away, float along, float around, float still, float power)
    {
        public readonly float Away = away, Along = along, Around = around, Still = still, Power = power;
    }

    /// <param name="cos">|cosθ|。</param>
    /// <param name="turn">磁力線の回る速さ。</param>
    public static State At(float r, float cos, float turn)
    {
        var sin = XMath.Sqrt(XMath.Max(1f - cos * cos, 1e-8f));
        var strength = XMath.Exp((Shape - 2f) * XMath.Log(r));
        // 1 − cos を、桁落ちしない形にする。
        var open = sin * sin / (1f + cos);
        var (br, bt, bp) = (strength, -Shape * strength * open / sin, -2f * turn * strength * r * open / sin);
        var poloidal = br * br + bt * bt;
        var all = poloidal + bp * bp;
        var spun = turn * r * sin;
        var slide = -spun * bp / all;
        // 電場と磁場に垂直な動き。磁力線と一緒に回る速さから、磁力線に沿う分を引いたもの。
        return new(slide * br, slide * bt, spun + slide * bp, XMath.Sqrt(XMath.Max(all - spun * spun * poloidal, 0f)), -spun * XMath.Sqrt(poloidal) * bp);
    }

    /// <summary>光線の1歩の間に、ジェットの光を足す。ガスはとても薄いので、奥の光は遮らない。</summary>
    public static DiskLight Through(DiskLight sum, KerrRay a, KerrRay b, float step, float arriving, float begin, float jitter, KerrData hole, ArrayView<float> table)
    {
        var m = hole.Mass;
        if (XMath.Min(a.Radius, b.Radius) > high * m || XMath.Max(a.Radius, b.Radius) < low * m)
            return sum;
        var (u, v) = (KerrRay.Velocity(a, hole) * step, KerrRay.Velocity(b, hole) * step);
        var length = (b.X - a.X).Length();
        // ジェットの幅に合わせて区切る。
        var middle = XMath.Max((a.Radius + b.Radius) * 0.5f / m, 1f);
        var count = (int)XMath.Clamp(length / m / (0.25f * XMath.Exp(0.625f * XMath.Log(middle))) + 1f, 1f, 16f);
        var part = 1f / count;
        var glow = 0f;
        for (var k = 0; k < count; k++)
        {
            var s = (k + jitter) * part;
            var t = 1f - s;
            var x = a.X * (t * t * (1f + 2f * s)) + b.X * (s * s * (3f - 2f * s)) + u * (s * t * t) - v * (s * s * t);
            glow += Glow(x, a.P + (b.P - a.P) * s, a.Time + (b.Time - a.Time) * s, arriving, begin, hole);
        }
        return new(sum.Light + Blue * (glow * length * part / m * sum.Left), sum.Left, sum.Sheets);
    }

    /// <summary>1つの場所の、長さ GM/c² あたりの光。</summary>
    private static float Glow(Float3 x, Float3 p, float past, float arriving, float begin, KerrData hole)
    {
        var m = hole.Mass;
        var radius = KerrRay.RadiusAt(x, hole.Spin);
        var r = radius / m;
        if (r < low || r > high)
            return 0f;
        var cos = XMath.Min(XMath.Abs(x.Z) / radius, 1f);
        var share = XMath.Exp(Shape * XMath.Log(radius / hole.Horizon)) * (1f - cos);
        // 地平面を貫く磁力線の束の外側は、円盤から出る遅い風なので、光らないとみなす。
        var edge = XMath.Clamp((1f - share) * 5f, 0f, 1f);
        if (edge <= 0f)
            return 0f;
        // 時間の向きを逆にしているので、実際の回転と符号が逆になる。
        var spin = -hole.Spin / m;
        var turn = 0.25f * spin * m / hole.Horizon;
        var flow = At(r, cos, turn);
        var side = XMath.Max(XMath.Sqrt(x.X * x.X + x.Y * x.Y), 1e-6f * m);
        var (east, north) = (x.X / side, x.Y / side);
        var sin = XMath.Sqrt(XMath.Max(1f - cos * cos, 0f));
        var outward = flow.Away * sin + flow.Along * cos;
        var up = (flow.Away * cos - flow.Along * sin) * (x.Z < 0f ? -1f : 1f);
        // 止まっている人が見た動き。時間をさかのぼるので、逆向きにする。
        var moving = new Float3(outward * east - flow.Around * north, outward * north + flow.Around * east, up) * -1f;
        var sent = Sent(x, radius, p, moving, hole) / arriving;
        if (!(sent > 1e-3f))
            return 0f;
        var place = KerrRay.ToWorld(x, radius, hole);
        var spent = past - (KerrRay.Lag(radius, hole) - begin);
        // 磁力線は、外へ光の速さで伝わる回転に合わせて、らせんに巻く。
        var since = hole.Age - spent / m - r;
        var knots = 1f;
        if (hole.DiskDetail > 0f)
        {
            var around = (XMath.Atan2(place.Y, place.X) - turn * since) / (2f * XMath.PI);
            var seed = x.Z < 0f ? 911 : 907;
            var n = 0f;
            // 大きなむらから、磁力線に沿った細い筋まで。
            var (size, rings, spokes, along) = (0.75f, 4f, 6, 0.03f);
            for (var octave = 0; octave < 4; octave++)
            {
                n += size * (DiskGas.Noise(share * rings, around * spokes, since * along, spokes, seed + 7 * octave) - 0.5f);
                size *= 0.85f;
                rings *= 2.3f;
                spokes = spokes * 9 / 4;
                along *= 2.5f;
            }
            var spread = 5f * hole.DiskDetail;
            // むらがあっても、平均の明るさは変えない。0.05 は n の分散。
            knots = XMath.Exp(spread * n - 0.5f * spread * spread * 0.05f);
        }
        var start = XMath.Clamp((r - low) / low, 0f, 1f);
        return hole.JetGlow * knots * edge * start * start * (3f - 2f * start) * flow.Power * XMath.Exp(field * XMath.Log(flow.Still) - (2f + slope) * XMath.Log(sent));
    }

    /// <summary>ガスと一緒に動く人が見る振動数 ÷ 遠くの人が見る振動数。</summary>
    /// <param name="moving">その場で止まっている人が測るガスの速さ（光の速さを1とする）。</param>
    public static float Sent(Float3 x, float radius, Float3 p, Float3 moving, KerrData hole)
    {
        var (a, w) = (hole.Spin, 1f / (radius * radius + hole.Spin * hole.Spin));
        var l = new Float3((radius * x.X + a * x.Y) * w, (radius * x.Y - a * x.X) * w, x.Z / radius);
        var f = KerrRay.Depth(x, radius, hole);
        // Kerr–Schild 座標の時間一定の面に垂直に動く人から見ると、止まっている人は、外へ f の速さで動く。
        var gamma = 1f / XMath.Sqrt(XMath.Max(1f - f * f, 1e-6f));
        var along = f * Float3.Dot(l, moving);
        var seen = (moving * (1f / gamma) + l * (f * (1f + gamma / (1f + gamma) * along))) * (1f / (1f + along));
        var fast = 1f / XMath.Sqrt(XMath.Max(1f - seen.LengthSquared(), 1e-6f));
        var root = XMath.Sqrt(1f + f);
        var flow = seen - l * (Float3.Dot(l, seen) * (1f - 1f / root) + f / root);
        return fast * (hole.Energy * root - Float3.Dot(p, flow));
    }
}
