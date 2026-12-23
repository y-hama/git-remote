namespace UniPhys.Core;

/// <summary>自分の重力と圧力が釣り合った、回らない星（Tolman–Oppenheimer–Volkoff の解）。単位は G = c = 太陽の質量 = 1。</summary>
/// <remarks>圧力 = Stiffness × 密度^Index。中の値は、中心から外へ積分して求める。</remarks>
public sealed class RelativisticStar
{
    /// <summary>この単位の長さ [m]、時間 [s]、密度 [kg/m³]。</summary>
    public const double Meter = StarField.Sun * Units.GravitationalRadius, Second = Meter / 299_792_458.0, Dense = StarField.Sun / (Meter * Meter * Meter);

    private const int steps = 20_000;

    /// <summary>中心から表面までの、等しい間隔の値。Even は、空間が曲がっていない時と同じ角の測り方になる座標（等方座標）での半径。</summary>
    private readonly (double Radius, double Even, double Mass, double Pressure, double Slowing)[] layers;

    public RelativisticStar(double density, double stiffness = 100, double index = 2)
    {
        (Density, Stiffness, Index) = (density, stiffness, index);
        // 大まかな半径を先に求めてから、表面までを等分する。
        var step = 1e-3 / Math.Sqrt(density);
        var edge = Integrate(step, int.MaxValue).Radius;
        for (var i = 0; i < 3; i++)
            edge = Integrate(edge / steps, int.MaxValue).Radius;
        List<(double Radius, double Even, double Mass, double Pressure, double Slowing)> all = [];
        Integrate(edge / steps, steps, all);
        (Radius, Mass) = (all[^1].Radius, all[^1].Mass);
        // 表面で、外の真空の解につなぐ。
        var outside = Math.Sqrt(1 - 2 * Mass / Radius);
        var even = Radius / 2 * (1 - Mass / Radius + outside) / all[^1].Even;
        var slowing = Math.Log(outside) - all[^1].Slowing;
        layers = [.. all.Select(l => l with { Even = l.Even * even, Slowing = l.Slowing + slowing })];
    }

    /// <summary>質量が mass の、つぶれない星。</summary>
    /// <exception cref="ArgumentOutOfRangeException">支えられる最も重い星より重い。</exception>
    public static RelativisticStar Of(double mass)
    {
        // 質量は、中心の密度が 3.1e-3 までは、密度とともに増える。その先の星は、つぶれる。
        var (low, high) = (new RelativisticStar(1e-5), new RelativisticStar(3.1e-3));
        ArgumentOutOfRangeException.ThrowIfGreaterThan(mass, high.Mass);
        ArgumentOutOfRangeException.ThrowIfLessThan(mass, low.Mass);
        while (true)
        {
            // 両端を結ぶ直線と、真ん中とを、交互に使って狭める。
            var guess = low.Density + (high.Density - low.Density) * Math.Clamp((mass - low.Mass) / (high.Mass - low.Mass), 0.05, 0.95);
            foreach (var density in new[] { guess, 0 })
            {
                var star = new RelativisticStar(density > 0 ? density : (low.Density + high.Density) / 2);
                if (Math.Abs(star.Mass / mass - 1) < 1e-6)
                    return star;
                (low, high) = star.Mass < mass ? (star, high) : (low, star);
            }
        }
    }

    public double Density { get; }
    public double Stiffness { get; }
    public double Index { get; }
    public double Mass { get; }
    /// <summary>表面積 ÷ 4π の平方根。</summary>
    public double Radius { get; }
    /// <summary>等方座標での半径。</summary>
    public double Even => layers[^1].Even;

    /// <summary>圧力から求めた、粒子の質量の密度。</summary>
    private double Thick(double pressure) => Math.Pow(Math.Max(pressure, 0) / Stiffness, 1 / Index);

    private double Energy(double pressure) => Thick(pressure) + pressure / (Index - 1);

    /// <summary>中心から外へ積分する。圧力が 0 になる所か、count 回で止める。</summary>
    private (double Radius, double Mass) Integrate(double h, int count, List<(double Radius, double Even, double Mass, double Pressure, double Slowing)>? all = null)
    {
        var top = Stiffness * Math.Pow(Density, Index);
        double[] y = [4 * Math.PI / 3 * Energy(top) * h * h * h, top - 2 * Math.PI * (Energy(top) + top) * (Energy(top) / 3 + top) * h * h, 0, 0];
        all?.Add((0, 0, 0, top, -2 * Math.PI * (Energy(top) / 3 + top) * h * h));
        all?.Add((h, 1, y[0], y[1], 0));
        double[] Slope(double r, double[] v)
        {
            var (m, p) = (v[0], v[1]);
            var pull = (m + 4 * Math.PI * r * r * r * p) / (r * (r - 2 * m));
            // Even は対数で積分する。等しい間隔の刻みでは、1/r の特異点を除いた分だけを解く。
            return [4 * Math.PI * r * r * Energy(p), -(Energy(p) + p) * pull, pull, (1 / Math.Sqrt(1 - 2 * m / r) - 1) / r];
        }
        var radius = h;
        for (var i = 1; i < count; i++)
        {
            var a = Slope(radius, y);
            var b = Slope(radius + h / 2, [.. y.Zip(a, (u, d) => u + d * h / 2)]);
            var c = Slope(radius + h / 2, [.. y.Zip(b, (u, d) => u + d * h / 2)]);
            var e = Slope(radius + h, [.. y.Zip(c, (u, d) => u + d * h)]);
            double[] next = [.. y.Select((u, q) => u + (a[q] + 2 * b[q] + 2 * c[q] + e[q]) * h / 6)];
            if (count == int.MaxValue && next[1] <= 0)
                // 表面の近くでは、圧力は表面までの距離の Index ÷ (Index − 1) 乗。
                return (radius - y[1] / a[1] * Index / (Index - 1), y[0]);
            (y, radius) = (next, radius + h);
            all?.Add((radius, radius / h * Math.Exp(y[3]), y[0], Math.Max(y[1], 0), y[2]));
        }
        return (radius, y[0]);
    }

    /// <summary>等方座標での半径 even の、長さの伸び ψ、時計の進み、密度、圧力。</summary>
    public (double Stretch, double Lapse, double Density, double Pressure) At(double even)
    {
        if (even >= Even)
        {
            var half = Mass / (2 * even);
            return (1 + half, (1 - half) / (1 + half), 0, 0);
        }
        int low = 0, high = layers.Length - 1;
        while (high - low > 1)
        {
            var middle = (low + high) / 2;
            (low, high) = layers[middle].Even <= even ? (middle, high) : (low, middle);
        }
        var (a, b) = (layers[low], layers[high]);
        var t = (even - a.Even) / (b.Even - a.Even);
        double Mix(double x, double y) => x + (y - x) * t;
        var pressure = Mix(a.Pressure, b.Pressure);
        // 中心では、半径の比 r ÷ even が一定になる。
        var ratio = Mix(low == 0 ? b.Radius / b.Even : a.Radius / a.Even, b.Radius / b.Even);
        return (Math.Sqrt(ratio), Math.Exp(Mix(a.Slowing, b.Slowing)), Thick(pressure), pressure);
    }

    /// <summary>膨らんだり縮んだりする揺れの角振動数の2乗。小さな揺れの式（Chandrasekhar）の解。負なら、つぶれる。</summary>
    /// <param name="nodes">星の中で揺れが 0 になる面の数。0 が最も遅い揺れ。</param>
    public double Pulse(int nodes = 0)
    {
        // 表面で圧力の変化が 0 になる値を探す。節の数は、角振動数の2乗とともに増える。
        var (low, high) = (-0.1 * Density * 40, 40 * Density * 40 * (nodes + 1));
        for (var i = 0; i < 60; i++)
        {
            var middle = (low + high) / 2;
            (low, high) = Crossings(middle) > nodes ? (low, middle) : (middle, high);
        }
        return (low + high) / 2;
    }

    /// <summary>圧力の変化が、中心から表面までに 0 を横切る回数。</summary>
    private int Crossings(double square)
    {
        var (shift, press) = (1.0, -3 * Index * layers[0].Pressure);
        var count = 0;
        (double, double) Slope(int i, double x, double q)
        {
            var (r, _, m, p, slowing) = layers[i];
            var whole = Energy(p) + p;
            var stretch = 1 / (1 - 2 * m / r);
            var pull = -whole * (m + 4 * Math.PI * r * r * r * p) * stretch / (r * r);
            return (-(3 * x + q / (Index * p)) / r - pull * x / whole,
                x * (square * stretch * Math.Exp(-2 * slowing) * whole * r - 4 * pull + pull * pull * r / whole - 8 * Math.PI * stretch * whole * p * r) + q * (pull / whole - 4 * Math.PI * whole * r * stretch));
        }
        // 層を2つずつ進めば、間の値も層の上にある。
        for (var i = 2; i + 2 < layers.Length - 1; i += 2)
        {
            var h = layers[i + 2].Radius - layers[i].Radius;
            var (ax, aq) = Slope(i, shift, press);
            var (bx, bq) = Slope(i + 1, shift + ax * h / 2, press + aq * h / 2);
            var (cx, cq) = Slope(i + 1, shift + bx * h / 2, press + bq * h / 2);
            var (dx, dq) = Slope(i + 2, shift + cx * h, press + cq * h);
            var before = press;
            (shift, press) = (shift + (ax + 2 * bx + 2 * cx + dx) * h / 6, press + (aq + 2 * bq + 2 * cq + dq) * h / 6);
            if (before * press < 0)
                count++;
        }
        return count;
    }
}
