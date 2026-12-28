using System.Numerics;
using MulDimen.Core;

namespace MulDimen.Backend;

/// <summary>点の色の決め方（F-07、F-13）。図形が持つ点ごとの値と、今の姿勢から求める値を、同じように扱う。</summary>
public static class Coloring
{
    public const string Plain = "plain", Hidden = "hidden";

    private static readonly Vector3 PlainColor = new(0.45f, 0.88f, 0.84f);

    /// <summary>小さい値から大きい値へ。明るさも一方向に変わり、色の見え方によらず大小が分かる。</summary>
    private static readonly Vector3[] Scale =
        [new(0.36f, 0.33f, 0.78f), new(0.22f, 0.53f, 0.83f), new(0.16f, 0.70f, 0.66f), new(0.48f, 0.84f, 0.42f), new(0.98f, 0.91f, 0.36f)];

    public static IReadOnlyList<string> ScaleColors { get; } = [.. Scale.Select(c => $"rgb({c.X * 255:0} {c.Y * 255:0} {c.Z * 255:0})")];

    public static IEnumerable<(string Key, string Name)> Choices(Shape shape)
    {
        yield return (Plain, "1色");
        if (shape.Dimension > 3)
            yield return (Hidden, shape.Dimension == 4 ? "見えない軸 W の位置" : "見えない方向への隔たり");
        foreach (var values in shape.Values)
            yield return (values.Key, values.Name);
    }

    /// <param name="points">回した後の、投影する前の点。</param>
    public static (Vector3[] Colors, double Low, double High) Paint(Shape shape, string key, IReadOnlyList<double[]> points)
    {
        if (key == Plain)
            return ([.. points.Select(_ => PlainColor)], 0, 0);
        double low, high;
        IEnumerable<double> values;
        if (key == Hidden)
        {
            // 図形は半径 1 の球に収まる。回しても、同じ位置は同じ色にする。
            (low, high) = shape.Dimension == 4 ? (-1, 1) : (0, 1);
            values = points.Select(p => shape.Dimension == 4 ? p[3] : Math.Sqrt(p.Skip(3).Sum(v => v * v)));
        }
        else
        {
            var given = shape.Values.First(v => v.Key == key).Values;
            (low, high) = (given.Min(), given.Max());
            values = given;
        }
        return ([.. values.Select(v => At((v - low) / Math.Max(high - low, 1e-12)))], low, high);
    }

    private static Vector3 At(double part)
    {
        var at = (float)Math.Clamp(part, 0, 1) * (Scale.Length - 1);
        var i = Math.Min((int)at, Scale.Length - 2);
        return Vector3.Lerp(Scale[i], Scale[i + 1], at - i);
    }
}
