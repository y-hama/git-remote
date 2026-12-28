using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>熱に関わる材料の性質。</summary>
/// <param name="Conductivity">熱伝導率 [W/(m·K)]。</param>
/// <param name="Capacity">1 kg を 1 K 温めるのに要る熱 [J/(kg·K)]。</param>
/// <param name="Emissivity">放射率。黒体なら 1、放射しないなら 0。</param>
public readonly record struct HeatMaterial(double Density, double Conductivity, double Capacity, double Emissivity = 0)
{
    /// <summary>ステファン–ボルツマン定数 [W/(m²·K⁴)]。</summary>
    public const double Radiation = 5.670374419e-8;

    /// <summary>融ける温度 [K] と、1 kg を融かすのに要る熱 [J/kg]。融けない物では、熱を 0 とする。</summary>
    public double Melting { get; init; }
    public double Latent { get; init; }

    /// <summary>線膨張率 [1/K]。</summary>
    public double Expansion { get; init; }

    /// <summary>温度のむらが広がる速さ [m²/s]。</summary>
    public double Diffusivity => Conductivity / (Density * Capacity);
}

/// <summary>物体の外側。一様な温度の壁に囲まれているとみなす。</summary>
/// <param name="Temperature">壁と、触れている気体や液体の温度 [K]。</param>
/// <param name="Transfer">触れている気体や液体が運ぶ熱の、温度差 1 K、面積 1 m² あたりの大きさ [W/(m²·K)]。真空なら 0。</param>
public readonly record struct HeatSurroundings(double Temperature, double Transfer = 0);

/// <summary>物体を覆う直方体の格子。座標の原点は格子の角。</summary>
/// <param name="Cell">格子1つの、軸ごとの幅。</param>
public readonly record struct HeatGrid(int X, int Y, int Z, Vector3D Cell)
{
    public HeatGrid(int x, int y, int z, double cellSize) : this(x, y, z, Vector3D.One * cellSize) { }

    public int Cells => X * Y * Z;
    public int Index(int x, int y, int z) => (z * Y + y) * X + x;
    public Vector3D Center(int i) => At(new Vector3D(i % X + 0.5, i / X % Y + 0.5, i / (X * Y) + 0.5));
    /// <summary>格子の数で表した位置を、長さに直す。</summary>
    public Vector3D At(Vector3D p) => new(p.X * Cell.X, p.Y * Cell.Y, p.Z * Cell.Z);
}

/// <summary>熱を解く1つの物体。</summary>
/// <param name="Material">その点を占める物の性質。物が無ければ null。</param>
/// <param name="Temperature">時刻0の温度 [K]。</param>
public sealed record HeatBody(HeatGrid Grid, Func<Vector3D, HeatMaterial?> Material, Func<Vector3D, double> Temperature, HeatSurroundings Outside)
{
    /// <summary>温度で変わる性質。null なら、Material の値のまま。</summary>
    public HeatCurves? Curves { get; init; }
}

/// <summary>温度で変わる熱の性質。Material の値は Reference の温度のもので、ほかの温度では、表の比を掛ける。</summary>
/// <param name="Reference">Material の値を読んだ温度 [K]。</param>
public sealed record HeatCurves(double Reference, HeatCurve? Conductivity, HeatCurve? Capacity);

/// <summary>温度の表。表の間は直線、外は端の値。</summary>
public sealed class HeatCurve
{
    private readonly double[] at, value;

    public HeatCurve(IEnumerable<(double Temperature, double Value)> table)
    {
        var rows = table.ToArray();
        (at, value) = (Array.ConvertAll(rows, r => r.Temperature), Array.ConvertAll(rows, r => r.Value));
        if (at.Length == 0 || at.Zip(at.Skip(1)).Any(p => !(p.First < p.Second)) || value.Any(v => !(v > 0)))
            throw new ArgumentException("温度は小さい順、値は正にしてください", nameof(table));
    }

    /// <summary>表の点。</summary>
    public IEnumerable<(double Temperature, double Value)> Rows => at.Zip(value);

    /// <summary>表の温度の下端と上端 [K]。</summary>
    public (double Low, double High) Span => (at[0], at[^1]);

    public double At(double temperature)
    {
        var i = Array.BinarySearch(at, temperature);
        if (i >= 0)
            return value[i];
        i = ~i;
        return i == 0 ? value[0] : i == at.Length ? value[^1] : value[i - 1] + (value[i] - value[i - 1]) * (temperature - at[i - 1]) / (at[i] - at[i - 1]);
    }

    /// <summary>from から to までの積分。比熱の表なら、1 kg をその間だけ温めるのに要る熱 [J/kg]。</summary>
    public double Integral(double from, double to)
    {
        if (to < from)
            return -Integral(to, from);
        var (sum, low) = (0.0, from);
        foreach (var point in at)
            if (point > low && point < to)
            {
                sum += (At(low) + At(point)) / 2 * (point - low);
                low = point;
            }
        return sum + (At(low) + At(to)) / 2 * (to - low);
    }

    /// <summary>Integral(from, to) が amount になる to。</summary>
    public double Raise(double from, double amount)
    {
        var up = amount >= 0;
        var (low, left) = (from, Math.Abs(amount));
        while (true)
        {
            // 次の表の点まで（表の外は、値が一定）。
            var next = up ? at.FirstOrDefault(p => p > low, double.PositiveInfinity) : at.LastOrDefault(p => p < low, double.NegativeInfinity);
            var (first, width) = (At(low), Math.Abs(next - low));
            var last = double.IsInfinity(next) ? first : At(next);
            var whole = double.IsInfinity(next) ? double.PositiveInfinity : (first + last) / 2 * width;
            if (left <= whole)
            {
                var slope = double.IsInfinity(next) ? 0 : (last - first) / width;
                // first x + slope x² / 2 = left を、桁落ちしない形で解く。
                var x = 2 * left / (first + Math.Sqrt(first * first + 2 * slope * left));
                return up ? low + x : low - x;
            }
            (low, left) = (next, left - whole);
        }
    }
}
