using ILGPU.Algorithms;

namespace UniPhys.Rendering;

/// <summary>面の色の模様の種類。</summary>
public enum PatternKind
{
    None,
    /// <summary>年輪（木目）。物体の一番長い軸に沿って伸びる、同心の筒の縞。</summary>
    Rings,
    /// <summary>粒（コンクリート、舗装、石）。大小2つの大きさの、不規則な斑。</summary>
    Speckle,
}

/// <summary>
/// 面の色の模様。物体の中の位置で決まる立体の模様なので、切り口のどの面にもつながって現れ、物体と一緒に動く。
/// 色の平均は、模様が無い時の色（測った反射率）のままで、明暗だけを与える。
/// </summary>
/// <remarks>
/// 模様の形は現実の統計をまねた代わりの物で、実物の写しではない。画素より細かい模様は、ちらつきになるので、平均の色へ寄せて消す
/// （平均が変わらないので、遠くの面の明るさは正しい）。
/// </remarks>
internal static class SurfacePattern
{
    /// <summary>年輪の1周の中で、暗い晩材（夏から秋に育つ所）の量の平均。</summary>
    private const float LateShare = 0.31f;

    /// <summary>p にある面の色。footprint は、p の所で1画素が覆う長さ（カメラ中心の座標）。</summary>
    public static Float3 Painted(ShapeData shape, Float3 p, float length, float footprint)
    {
        if (shape.Pattern == 0)
            return shape.Color;
        // 模様の大きさを1とする、物体に固定した座標。
        var unit = shape.From(p, length);
        var at = new Float3(unit.X * shape.Extent.X, unit.Y * shape.Extent.Y, unit.Z * shape.Extent.Z);
        // 模様の大きさが4画素以上ならそのまま、1画素以下なら消す。年輪は暗い筋が細いので、1.5倍の大きさが要る。
        var finer = shape.Pattern == (int)PatternKind.Rings ? 1.5f : 1f;
        var seen = XMath.Clamp((1f - finer * footprint * shape.Fineness) * (4f / 3f), 0f, 1f);
        if (seen == 0f)
            return shape.Color;
        var value = shape.Pattern == (int)PatternKind.Rings ? Rings(at, shape.Extent) : Speckle(at);
        return shape.Color * XMath.Max(0f, 1f + shape.Contrast * seen * value);
    }

    /// <summary>年輪の明暗。平均は 0、明暗の幅は 1。</summary>
    private static float Rings(Float3 at, Float3 extent)
    {
        // 一番長い軸を、木の幹の向きとする。髄（中心）は、製材した板と同じく、断面の外に置く。
        var (u, v, along, wide, tall) = extent.X >= extent.Y && extent.X > extent.Z ? (at.Y, at.Z, at.X, extent.Y, extent.Z)
            : extent.Y > extent.Z ? (at.Z, at.X, at.Y, extent.Z, extent.X)
            : (at.X, at.Y, at.Z, extent.X, extent.Y);
        var (du, dv) = (u - 1.3f * wide, v - 1.9f * tall);
        // 幹に沿ってゆっくり、横には少し細かく波打たせる。
        var radius = XMath.Sqrt(du * du + dv * dv) + 0.6f * Noise(new(u * 0.25f, v * 0.25f, along * 0.04f));
        var phase = radius - XMath.Floor(radius);
        var late = Step(0.55f, 0.75f, phase) - Step(0.92f, 1f, phase);
        return LateShare - late;
    }

    /// <summary>粒の明暗。平均はほぼ 0、幅は 1。</summary>
    private static float Speckle(Float3 at) => (Noise(at) + 0.5f * Noise(at * 2.7f)) * (1f / 3f);

    private static float Step(float from, float to, float x)
    {
        var t = XMath.Clamp((x - from) / (to - from), 0f, 1f);
        return t * t * (3f - 2f * t);
    }

    /// <summary>格子の点の乱数を滑らかにつないだ値（−1〜1、平均 0）。</summary>
    private static float Noise(Float3 p)
    {
        var (x, y, z) = (XMath.Floor(p.X), XMath.Floor(p.Y), XMath.Floor(p.Z));
        var (i, j, k) = ((int)x, (int)y, (int)z);
        var (a, b, c) = (Ease(p.X - x), Ease(p.Y - y), Ease(p.Z - z));
        var near = Mix(Mix(Random(i, j, k), Random(i + 1, j, k), a), Mix(Random(i, j + 1, k), Random(i + 1, j + 1, k), a), b);
        var far = Mix(Mix(Random(i, j, k + 1), Random(i + 1, j, k + 1), a), Mix(Random(i, j + 1, k + 1), Random(i + 1, j + 1, k + 1), a), b);
        return Mix(near, far, c);

        static float Ease(float t) => t * t * (3f - 2f * t);
        static float Mix(float from, float to, float share) => from + (to - from) * share;
        static float Random(int i, int j, int k) =>
            (AreaLight.Mixed((uint)i * 0x8DA6B343u + (uint)j * 0xD8163841u + (uint)k * 0xCB1AB31Fu) >> 8) * (2f / (1 << 24)) - 1f;
    }
}
