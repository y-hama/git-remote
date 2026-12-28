namespace MulDimen.Core;

/// <param name="Error">平均の誤差の目安（標準誤差）。</param>
public sealed record ShadowAverage(double Mean, double Error, int Directions);

/// <summary>
/// 点の集まりを1つの向きの直線に映した、影の長さ（F-14）。
/// 線分の平均がちょうどその長さになるように倍率を決め、図形の線1本の長さを 1 として表す。
/// </summary>
public static class Shadow
{
    private const int Directions = 20_000;

    /// <param name="direction">長さ 1 の向き。</param>
    public static double Length(IReadOnlyList<double[]> points, double[] direction, double unit)
    {
        double low = double.MaxValue, high = double.MinValue;
        foreach (var p in points)
        {
            var at = 0.0;
            for (var i = 0; i < p.Length; i++)
                at += p[i] * direction[i];
            low = Math.Min(low, at);
            high = Math.Max(high, at);
        }
        return (high - low) / (unit * MeanCosine(direction.Length));
    }

    /// <summary>かたよりなく選んだ向きの平均。乱数の種を決めてあり、いつも同じ値になる。</summary>
    public static ShadowAverage Average(IReadOnlyList<double[]> points, double unit)
    {
        var random = new Random(1);
        double sum = 0, squares = 0;
        var direction = new double[points[0].Length];
        for (var k = 0; k < Directions; k++)
        {
            // 座標ごとに正規分布の乱数を取ると、向きはすべて同じ確からしさになる。
            var length = 0.0;
            for (var i = 0; i < direction.Length; i++)
            {
                direction[i] = Math.Sqrt(-2 * Math.Log(1 - random.NextDouble())) * Math.Cos(2 * Math.PI * random.NextDouble());
                length += direction[i] * direction[i];
            }
            for (var i = 0; i < direction.Length; i++)
                direction[i] /= Math.Sqrt(length);
            var shadow = Length(points, direction, unit);
            sum += shadow;
            squares += shadow * shadow;
        }
        var mean = sum / Directions;
        return new(mean, Math.Sqrt(Math.Max(0, squares / Directions - mean * mean) / Directions), Directions);
    }

    /// <summary>n 次元のでたらめな向きと、決めた向きの間の角度の、余弦の大きさの平均。Γ(n/2) / (√π Γ((n+1)/2))。</summary>
    private static double MeanCosine(int n) => n switch
    {
        1 => 1,
        2 => 2 / Math.PI,
        _ => MeanCosine(n - 2) * (n - 2) / (n - 1),
    };
}
