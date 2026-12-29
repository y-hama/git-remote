using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>等方的な弾性体（SI 単位）。</summary>
public sealed record ElasticMaterial(double Density, double Young, double Poisson)
{
    /// <summary>ラメの第1定数と、せん断弾性率。</summary>
    public double Lambda => Young * Poisson / ((1 + Poisson) * (1 - 2 * Poisson));
    public double Shear => Young / (2 * (1 + Poisson));

    /// <summary>縦波と横波の速さ。</summary>
    public double LongitudinalSpeed => Math.Sqrt((Lambda + 2 * Shear) / Density);
    public double ShearSpeed => Math.Sqrt(Shear / Density);

    /// <summary>降伏して、曲がったまま戻らなくなる性質。null なら、どれだけ変形しても戻る。</summary>
    public Plasticity? Plasticity { get; init; }

    /// <summary>ひびが入り、割れる性質。null なら割れない。</summary>
    public Fracture? Fracture { get; init; }

    /// <summary>温度で硬さと降伏応力が変わる性質。null なら、温度によらない。</summary>
    public Softening? Softening { get; init; }
}

/// <summary>温度で変わる、ヤング率と降伏応力の表。</summary>
/// <param name="Reference">材料の値（<see cref="ElasticMaterial.Young"/> と降伏応力）を決めた温度 [K]。</param>
/// <param name="Young">ヤング率 [Pa] の表。null なら温度で変えない。</param>
/// <param name="Yield">降伏応力 [Pa] の表。null なら温度で変えない。硬化係数と引張強さの上限にも、同じ倍率を掛ける。</param>
public sealed record Softening(double Reference, HeatCurve? Young, HeatCurve? Yield)
{
    /// <summary>倍率の下限。0 にすると、降伏しない（弾性体の）扱いになるため。</summary>
    private const double Least = 0.02;

    /// <summary>温度 temperature [K] での、ヤング率の倍率と降伏応力の倍率。</summary>
    public (double Stiffness, double Strength) At(double temperature) => (Factor(Young, temperature), Factor(Yield, temperature));

    /// <summary>どの温度まで冷えても、または温まっても超えない、波の速さの倍率。</summary>
    public double Fastest => Young is null ? 1 : Math.Sqrt(Math.Max(1, Young.Rows.Max(r => r.Value) / Young.At(Reference)));

    private double Factor(HeatCurve? curve, double temperature) => curve is null ? 1 : Math.Max(Least, curve.At(temperature) / curve.At(Reference));
}

/// <summary>引っ張りで割れる性質（SI 単位）。</summary>
/// <param name="Strength">引張強さ [Pa]。最大の引っ張りの主応力がこれに達すると、ひびが進み始める。</param>
/// <param name="Energy">破壊エネルギー [J/m²]。割れた面の 1 m² を作るのに要るエネルギー。</param>
/// <param name="Elongation">塑性ひずみがこれを超えると傷み始める（延性破壊）。0 なら塑性では傷まない。</param>
public sealed record Fracture(double Strength, double Energy, double Elongation = 0);

/// <summary>ミーゼスの降伏条件と、等方硬化（SI 単位）。</summary>
/// <param name="Yield">降伏応力 [Pa]。引っ張りで、この応力を超えると塑性変形が始まる。</param>
/// <param name="Hardening">塑性ひずみ 1 あたりの、降伏応力の増え方 [Pa]。0 なら完全塑性。</param>
/// <param name="Limit">硬化が止まる降伏応力 [Pa]（引張強さ）。0 なら上限なし。</param>
public sealed record Plasticity(double Yield, double Hardening = 0, double Limit = 0);

/// <summary>剛体が触れた時の性質。既定は、エネルギーを失わず、滑らかに滑る。</summary>
/// <param name="Friction">摩擦係数（静止と動で同じ）。</param>
/// <param name="Restitution">反発係数。</param>
public sealed record ContactRule(double Friction = 0, double Restitution = 1)
{
    /// <summary>材質の名前。指定が無ければ空。</summary>
    public string Material { get; init; } = "";
    /// <summary>材質の組ごとの摩擦係数。鍵は名前の順に並べた組。値の無い組は、2つの摩擦係数の相乗平均にする。</summary>
    public IReadOnlyDictionary<(string, string), double>? Pairs { get; init; }

    /// <summary>静止している時の摩擦係数。滑る時の値より小さければ、同じとする。</summary>
    public double Static { get; init; }
    /// <summary><see cref="Pairs"/> の組の、静止している時の値。無い組は、滑る時の値と同じ。</summary>
    public IReadOnlyDictionary<(string, string), double>? StaticPairs { get; init; }

    private (string, string) Key(ContactRule other) => string.CompareOrdinal(Material, other.Material) <= 0 ? (Material, other.Material) : (other.Material, Material);

    private bool Paired(ContactRule other, out double value)
    {
        value = 0;
        return Material.Length > 0 && other.Material.Length > 0 && Pairs is not null && Pairs.TryGetValue(Key(other), out value);
    }

    /// <summary>滑っている時の摩擦係数。</summary>
    public double FrictionWith(ContactRule other) => Paired(other, out var value) ? value : Math.Sqrt(Friction * other.Friction);

    /// <summary>静止している点が滑り出すまでの摩擦係数。</summary>
    public double StaticWith(ContactRule other) =>
        Paired(other, out var value)
            ? Math.Max(value, StaticPairs?.GetValueOrDefault(Key(other)) ?? 0)
            : Math.Sqrt(Math.Max(Friction, Static) * Math.Max(other.Friction, other.Static));
}

/// <summary>時刻0の物体。位置と速度は SI 単位で、速度は位置の関数として与える。</summary>
/// <param name="Contains">点が物体の内側にあるか。</param>
/// <param name="Min">物体を囲む直方体の角。</param>
/// <param name="Max">物体を囲む直方体の、反対側の角。</param>
public sealed record ContinuumBody(ElasticMaterial Material, Func<Vector3D, bool> Contains, Vector3D Min, Vector3D Max, Func<Vector3D, Vector3D> Velocity)
{
    /// <summary>形を厳密に表す式と、その置き方。剛体の接触に使う。無ければ、格子で表した表面を使う。</summary>
    public (SolidShape Shape, Pose Pose)? Exact { get; init; }
    /// <summary>表面の三角形。あれば、格子で表した形でも、表面までの距離はここから正確に求める。</summary>
    public NearestSurface? Faces { get; init; }
    public ContactRule Contact { get; init; } = new();
    /// <summary>
    /// この物体（直方体）の内側に other が丸ごと入っているか。同じ「一体」の中で入っていれば、other は中の重りなどで、
    /// 水や空気には触れない。
    /// </summary>
    public bool Encloses(ContinuumBody other)
    {
        if (Exact is not { } box || box.Shape.Form.Kind != SolidKind.Box || other.Exact is null)
            return false;
        var (half, back) = (box.Shape.Form.Size, box.Pose.Inverse());
        var (shape, pose) = other.Exact.Value;
        for (var corner = 0; corner < 8; corner++)
        {
            // 直方体は、回した向きのままの角で調べる。ほかの形は、囲む直方体の角で調べる。
            Vector3D Pick(Vector3D low, Vector3D high) => new((corner & 1) == 0 ? low.X : high.X, (corner & 2) == 0 ? low.Y : high.Y, (corner & 4) == 0 ? low.Z : high.Z);
            var at = shape.Form.Kind == SolidKind.Box ? pose.Transform(Pick(shape.Form.Size * -1, shape.Form.Size)) : Pick(other.Min, other.Max);
            var p = back.Transform(at);
            if (Math.Abs(p.X) > half.X * (1 + 1e-9) || Math.Abs(p.Y) > half.Y * (1 + 1e-9) || Math.Abs(p.Z) > half.Z * (1 + 1e-9))
                return false;
        }
        return true;
    }
    /// <summary>動かない（質量 → ∞ の極限）。</summary>
    public bool Fixed { get; init; }
    /// <summary>電荷 [C]。物体の中に一様に分布し、物体の中を動かない。</summary>
    public double Charge { get; init; }
    /// <summary>空間に留める点（支点）。物体はこの点のまわりに回る。</summary>
    public Vector3D? Pivot { get; init; }

    /// <summary>一辺 size の小さな立方体のうち物体の内側にある部分の、重心と割合。</summary>
    public (Vector3D Center, double Fill) Share(Vector3D corner, double size)
    {
        const int samples = 6;
        Vector3D At(double x, double y, double z) => corner + new Vector3D(x, y, z) * size;
        bool Inside(Vector3D p) => p.X >= Min.X && p.Y >= Min.Y && p.Z >= Min.Z && p.X <= Max.X && p.Y <= Max.Y && p.Z <= Max.Z && Contains(p);
        if (corner.X > Max.X || corner.Y > Max.Y || corner.Z > Max.Z || corner.X + size < Min.X || corner.Y + size < Min.Y || corner.Z + size < Min.Z)
            return (Vector3D.Zero, 0);
        // 8つの角がすべて内側なら、全体が内側とみなす。面が角とちょうど重なる時のため、わずかに内側で調べる。
        var corners = 0;
        for (var i = 0; i < 8; i++)
            corners += Inside(At(0.001 + 0.998 * (i & 1), 0.001 + 0.998 * (i >> 1 & 1), 0.001 + 0.998 * (i >> 2))) ? 1 : 0;
        if (corners == 8)
            return (At(0.5, 0.5, 0.5), 1);
        var (sum, count) = (Vector3D.Zero, 0);
        for (var k = 0; k < samples; k++)
        for (var j = 0; j < samples; j++)
        for (var i = 0; i < samples; i++)
        {
            var p = At((i + 0.5) / samples, (j + 0.5) / samples, (k + 0.5) / samples);
            if (!Inside(p))
                continue;
            sum += p;
            count++;
        }
        return count == 0 ? (Vector3D.Zero, 0) : (sum * (1.0 / count), (double)count / (samples * samples * samples));
    }
}

/// <summary>計算領域の端の扱い。</summary>
public enum Edge
{
    /// <summary>何も無い空間。物体が端に達する前に計算を終える必要がある。</summary>
    Open,
    /// <summary>下側の端を対称面とする。同じ形の片側だけを解く時に使う。</summary>
    Mirror,
    /// <summary>反対側の端とつながる。</summary>
    Periodic,
}

/// <summary>計算領域。原点が下側の角で、一辺 CellSize の立方体の格子に分ける。</summary>
public sealed record ContinuumGrid(int X, int Y, int Z, double CellSize, Edge EdgeX = Edge.Open, Edge EdgeY = Edge.Open, Edge EdgeZ = Edge.Open);

/// <summary>
/// 計算の中で使う単位。格子の幅、最も速い弾性波、最も重い物体の密度を1とし、値を1の近くにそろえて FP32 の桁を有効に使う。
/// </summary>
public sealed record ContinuumUnits(double Length, double Speed, double Density)
{
    public double Time => Length / Speed;
    public double Mass => Density * Length * Length * Length;
    public double Stress => Density * Speed * Speed;

    public static ContinuumUnits For(ContinuumGrid grid, IReadOnlyList<ContinuumBody> bodies) =>
        new(grid.CellSize, bodies.Max(b => b.Material.LongitudinalSpeed), bodies.Max(b => b.Material.Density));
}

/// <summary>保存量（SI 単位）。角運動量は原点のまわり。</summary>
public readonly record struct ConservedTotals(double Mass, Vector3D Momentum, Vector3D AngularMomentum, double KineticEnergy, double ElasticEnergy)
{
    /// <summary>重力の位置エネルギー。</summary>
    public double Potential { get; init; }
    public double Energy => KineticEnergy + ElasticEnergy + Potential;

    public static ConservedTotals operator -(ConservedTotals a, ConservedTotals b) =>
        new(a.Mass - b.Mass, a.Momentum - b.Momentum, a.AngularMomentum - b.AngularMomentum, a.KineticEnergy - b.KineticEnergy, a.ElasticEnergy - b.ElasticEnergy) { Potential = a.Potential - b.Potential };

    public static ConservedTotals operator +(ConservedTotals a, ConservedTotals b) =>
        new(a.Mass + b.Mass, a.Momentum + b.Momentum, a.AngularMomentum + b.AngularMomentum, a.KineticEnergy + b.KineticEnergy, a.ElasticEnergy + b.ElasticEnergy) { Potential = a.Potential + b.Potential };
}
