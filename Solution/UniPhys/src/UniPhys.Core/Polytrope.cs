namespace UniPhys.Core;

/// <summary>圧力と重力がつり合った気体の球（ポリトロープ）。質量、半径、重力定数を1とする。圧力 = Stiffness × 密度^Gamma。</summary>
/// <remarks>Lane–Emden 方程式を、中心から4次の Runge–Kutta 法で積分する。</remarks>
public sealed class Polytrope
{
    private const double step = 1e-3;
    /// <summary>中心からの距離ごとの、内側の質量。表面で 1。</summary>
    private readonly double[] inside;
    private readonly double width, index;
    private readonly double[] shape;

    /// <param name="gamma">気体の比熱比。4/3 より大きくないと、球はつぶれる。</param>
    public Polytrope(double gamma)
    {
        (Gamma, index) = (gamma, 1 / (gamma - 1));
        // θ'' + 2θ'/x + θⁿ = 0。中心の近くは、級数で始める。
        var (theta, slope, x) = (1 - step * step / 6, -step / 3, step);
        var (depth, slopes) = (new List<double> { 1, theta }, new List<double> { 0, slope });
        while (theta > 0)
        {
            (double, double) Rate(double at, double t, double s) => (s, -2 * s / at - Math.Pow(Math.Max(t, 0), index));
            var (a, b) = Rate(x, theta, slope);
            var (c, d) = Rate(x + step / 2, theta + a * step / 2, slope + b * step / 2);
            var (e, f) = Rate(x + step / 2, theta + c * step / 2, slope + d * step / 2);
            var (g, h) = Rate(x + step, theta + e * step, slope + f * step);
            (theta, slope, x) = (theta + (a + 2 * c + 2 * e + g) * step / 6, slope + (b + 2 * d + 2 * f + h) * step / 6, x + step);
            depth.Add(Math.Max(theta, 0));
            slopes.Add(slope);
        }
        var edge = x + theta / -slope;
        width = step / edge;
        shape = [.. depth];
        var whole = -edge * edge * slope;
        inside = [.. slopes.Select((s, i) => Math.Min(1, -(i * step) * (i * step) * s / whole))];
        // 質量 = 4π ρc a³ (−x² θ')、a = 半径 ÷ x の端。
        Center = edge * edge * edge / (4 * Math.PI * whole);
        // a² = (n + 1) K ρc^(1/n − 1) ÷ 4πG。
        Stiffness = 4 * Math.PI / (edge * edge * (index + 1)) * Math.Pow(Center, 1 - 1 / index);
    }

    public double Gamma { get; }
    /// <summary>中心の密度。</summary>
    public double Center { get; }
    public double Stiffness { get; }

    public double Density(double r)
    {
        var place = r / width;
        var i = (int)place;
        return i + 1 >= shape.Length ? 0 : Center * Math.Pow(shape[i] + (shape[i + 1] - shape[i]) * (place - i), index);
    }

    /// <summary>内側の質量が share になる半径。</summary>
    public double Radius(double share)
    {
        var at = Array.BinarySearch(inside, share);
        if (at >= 0)
            return at * width;
        at = ~at;
        if (at >= inside.Length)
            return 1;
        // 中心の近くの質量は、半径の3乗に比例する。
        var (low, high) = (Math.Cbrt(inside[at - 1]), Math.Cbrt(inside[at]));
        return Math.Min(1, (at - 1 + (Math.Cbrt(share) - low) / (high - low)) * width);
    }

    /// <summary>およそ count 個の、同じ質量の点の並び。最も密に詰まる格子を、密度に合わせて半径の向きに伸び縮みさせる。</summary>
    public Vector3D[] Points(int count)
    {
        // 面心立方格子。1点の占める体積は side³ / 4。
        var side = Math.Cbrt(4 * (4 * Math.PI / 3) / count);
        var points = new List<Vector3D>(count + 100);
        var most = (int)(1 / side) + 1;
        ReadOnlySpan<Vector3D> corners = [new(0.25, 0.25, 0.25), new(0.75, 0.75, 0.25), new(0.75, 0.25, 0.75), new(0.25, 0.75, 0.75)];
        for (var i = -most; i < most; i++)
            for (var j = -most; j < most; j++)
                for (var k = -most; k < most; k++)
                    foreach (var c in corners)
                    {
                        var p = (new Vector3D(i, j, k) + c) * side;
                        if (p.Length < 1)
                            points.Add(p * (Radius(p.Length * p.Length * p.Length) / p.Length));
                    }
        return [.. points];
    }
}
