using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>気体で満ちた、動かない領域。物体が入り込んだ分だけ、気体は押し縮められる。</summary>
/// <param name="Pose">領域の真ん中と向き。</param>
/// <param name="Half">直方体では辺の半分。円柱では X が半径、Z が高さの半分。</param>
/// <param name="IsRound">円柱か。軸は Z。</param>
/// <param name="Pressure">時刻0の圧力 [Pa]。</param>
/// <param name="Temperature">時刻0の温度 [K]。</param>
/// <param name="Ratio">比熱比。単原子の気体は 5/3、空気は 1.4。</param>
/// <param name="Outside">領域の外の圧力 [Pa]。</param>
public sealed record GasRegion(Pose Pose, Vector3D Half, bool IsRound, double Pressure, double Temperature, double Ratio, double Outside)
{
    public double Volume => IsRound ? Math.PI * Half.X * Half.X * 2 * Half.Z : 8 * Half.X * Half.Y * Half.Z;
    /// <summary>領域の端の面の数。</summary>
    public int Faces => IsRound ? 3 : 6;

    /// <summary>一辺1の立方体の中の点を、体積の比を変えずに領域へ移す。</summary>
    public Vector3D Inside(double a, double b, double c) => Pose.Transform(IsRound ? Disk(a, b, 2 * c - 1) : new((2 * a - 1) * Half.X, (2 * b - 1) * Half.Y, (2 * c - 1) * Half.Z));

    /// <summary>端の面の広さ。</summary>
    public double Area(int face) => IsRound ? face < 2 ? Math.PI * Half.X * Half.X : 4 * Math.PI * Half.X * Half.Z
        : 4 * (face / 2) switch { 0 => Half.Y * Half.Z, 1 => Half.Z * Half.X, _ => Half.X * Half.Y };

    /// <summary>一辺1の正方形の中の点を、面積の比を変えずに端の面へ移した位置と、外向きの法線。</summary>
    public (Vector3D At, Vector3D Normal) Edge(int face, double a, double b)
    {
        var (side, u, v) = (face % 2 * 2 - 1, 2 * a - 1, 2 * b - 1);
        var (at, normal) = IsRound
            ? face < 2 ? (Disk(a, b, side), Vector3D.UnitZ * side)
                : (new(Half.X * Math.Cos(2 * Math.PI * a), Half.X * Math.Sin(2 * Math.PI * a), v * Half.Z), new Vector3D(Math.Cos(2 * Math.PI * a), Math.Sin(2 * Math.PI * a), 0))
            : (face / 2) switch
            {
                0 => (new Vector3D(side * Half.X, u * Half.Y, v * Half.Z), Vector3D.UnitX * side),
                1 => (new(u * Half.X, side * Half.Y, v * Half.Z), Vector3D.UnitY * side),
                _ => (new(u * Half.X, v * Half.Y, side * Half.Z), Vector3D.UnitZ * side),
            };
        return (Pose.Transform(at), Pose.Rotation.Rotate(normal));
    }

    private Vector3D Disk(double a, double b, double z) => new(Half.X * Math.Sqrt(a) * Math.Cos(2 * Math.PI * b), Half.X * Math.Sqrt(a) * Math.Sin(2 * Math.PI * b), z * Half.Z);
}

/// <summary>
/// 領域に閉じ込めた気体が、剛体を押す力。物体は音よりずっと遅いので、圧力がどこでも同じになる極限（音速 → ∞）を解く。
/// 熱の出入りは無いとする（断熱）ので、圧力 × 体積^比熱比 が変わらない。
/// </summary>
/// <remarks>
/// 領域の端を横切る物体（ピストンなど）は、端との間にすき間が無いとみなす。気体が物体を押す力は、端での断面積 × 圧力の差になる。
/// 体積の変化も同じ断面から求めるので、気体が失ったエネルギーは、物体が受けた仕事に等しい。
/// </remarks>
public sealed class GasField : IRemoteForces
{
    /// <summary>断面と体積を調べる時の、初めの分け方と、境目をさらに半分に分ける回数。</summary>
    private const int parts = 16, halvings = 4, depth = 5;

    private readonly GasRegion[] regions;
    private readonly (int Index, BodyShape Shape)[] movers;
    private readonly RigidSolver solids;
    private readonly Pose[] places;
    /// <summary>動く物体が、前に調べた時にあったか。</summary>
    private readonly bool[] present;
    private readonly double[] volumes, starts;
    /// <summary>領域と動く物体の組ごとの、端を横切る断面。</summary>
    private List<(Vector3D At, Vector3D Area)>[,] cuts;

    /// <param name="bodies">すべての剛体。形は、時刻0の配置での内外で表す。</param>
    public GasField(IReadOnlyList<GasRegion> regions, IReadOnlyList<BodyShape> bodies, RigidSolver solids)
    {
        (this.regions, this.solids) = ([.. regions], solids);
        movers = [.. bodies.Select((b, i) => (i, b)).Where(b => solids.Movable(b.i))];
        present = [.. movers.Select(m => solids.Present(m.Index))];
        starts = [.. regions.Select(r => r.Volume * (1 - Filled(r, p => bodies.Index().Any(b => solids.Present(b.Index) && b.Item.Contains(p)))))];
        volumes = [.. starts];
        places = [.. movers.Select(m => solids.Placement(m.Index))];
        cuts = Cut();
        Crossed = [.. regions.Select((_, r) => Open(r) > 0)];
        solids.Remote = solids.Remote is { } other ? new RemoteForces(other, this) : this;
    }

    public int Count => regions.Length;
    /// <summary>気体が占める体積 [m³]。</summary>
    public IReadOnlyList<double> Volumes => volumes;
    public double Pressure(int gas) => regions[gas].Pressure * Math.Pow(starts[gas] / volumes[gas], regions[gas].Ratio);
    public double Temperature(int gas) => regions[gas].Temperature * Math.Pow(starts[gas] / volumes[gas], regions[gas].Ratio - 1);
    /// <summary>気体の内部エネルギーと、外の圧力に逆らって広がった分 [J]。</summary>
    public double Energy => regions.Select((r, i) => volumes[i] * (Pressure(i) / (r.Ratio - 1) + r.Outside)).Sum();
    /// <summary>端を横切る物体が、今までにあったか。</summary>
    public bool[] Crossed { get; }
    /// <summary>端を横切る断面の広さ [m²]。</summary>
    public double Open(int gas) => Enumerable.Range(0, movers.Length).Sum(m => cuts[gas, m].Sum(c => c.Area.Length));
    /// <summary>端を横切る物体の、最も速い速さ [m/s]。</summary>
    public double Fastest => (from g in Enumerable.Range(0, regions.Length) from m in Enumerable.Range(0, movers.Length) where cuts[g, m].Count > 0 select solids.VelocityAt(movers[m].Index, Middle(cuts[g, m])).Length).DefaultIfEmpty(0).Max();

    /// <summary>気体のばねで物体が揺れる周期と、体積が変わる速さに合わせる。</summary>
    public double LongestStep
    {
        get
        {
            var step = double.PositiveInfinity;
            for (var g = 0; g < regions.Length; g++)
                for (var m = 0; m < movers.Length; m++)
                    if (cuts[g, m] is { Count: > 0 } cut)
                    {
                        var (area, hold) = (cut.Aggregate(Vector3D.Zero, (sum, c) => sum + c.Area).Length, solids.Hold(movers[m].Index));
                        var pace = area * Math.Sqrt(regions[g].Ratio * Pressure(g) * hold.Lightness / volumes[g]);
                        var rate = area * solids.VelocityAt(movers[m].Index, Middle(cut)).Length / volumes[g];
                        step = Math.Min(step, 0.05 / Math.Max(pace, rate));
                    }
            return step;
        }
    }

    public IReadOnlyList<(int Body, Vector3D Force, Vector3D At, Vector3D Moment)> Act(double time)
    {
        var now = movers.Select(m => solids.Placement(m.Index)).ToArray();
        var before = (Pose[])places.Clone();
        now.CopyTo(places, 0);
        var old = cuts;
        // 現れたり消えたりした物体の分は、押しのけた体積を足し引きする。動いたとはみなさない。
        var changed = new bool[movers.Length];
        for (var m = 0; m < movers.Length; m++)
        {
            if (solids.Present(movers[m].Index) == present[m])
                continue;
            changed[m] = true;
            present[m] = !present[m];
            var (back, shape) = ((present[m] ? now[m] : before[m]).Inverse(), movers[m].Shape);
            for (var g = 0; g < regions.Length; g++)
                volumes[g] += regions[g].Volume * Filled(regions[g], p => shape.Contains(back.Transform(p))) * (present[m] ? -1 : 1);
        }
        cuts = Cut();
        var pushes = new List<(int, Vector3D, Vector3D, Vector3D)>();
        for (var g = 0; g < regions.Length; g++)
        {
            for (var m = 0; m < movers.Length; m++)
            {
                if (changed[m])
                    continue;
                // 断面の所の物体が、外へ動いた分だけ気体が広がる。断面は、前と後の平均を使う。
                double Swept(List<(Vector3D At, Vector3D Area)> cut, Pose at)
                {
                    var back = at.Inverse();
                    return cut.Sum(c => back.Transform(c.At) is var p ? Vector3D.Dot(now[m].Transform(p) - before[m].Transform(p), c.Area) : 0);
                }
                volumes[g] += (Swept(old[g, m], before[m]) + Swept(cuts[g, m], now[m])) / 2;
            }
            Crossed[g] |= Open(g) > 0;
        }
        for (var g = 0; g < regions.Length; g++)
            for (var m = 0; m < movers.Length; m++)
                if (cuts[g, m] is { Count: > 0 } cut)
                {
                    var (at, over) = (Middle(cut), Pressure(g) - regions[g].Outside);
                    var (force, moment) = cut.Aggregate((Force: Vector3D.Zero, Moment: Vector3D.Zero), (sum, c) => (sum.Force + c.Area * over, sum.Moment + Vector3D.Cross(c.At - at, c.Area * over)));
                    pushes.Add((movers[m].Index, force, at, moment));
                    pushes.Add((RemoteForces.Outside, -force, at, -moment));
                }
        return pushes;
    }

    private static Vector3D Middle(List<(Vector3D At, Vector3D Area)> cut) => cut.Aggregate((Sum: Vector3D.Zero, Area: 0.0), (s, c) => (s.Sum + c.At * c.Area.Length, s.Area + c.Area.Length)) is var t ? t.Sum * (1 / t.Area) : default;

    private List<(Vector3D, Vector3D)>[,] Cut()
    {
        var made = new List<(Vector3D, Vector3D)>[regions.Length, movers.Length];
        for (var g = 0; g < regions.Length; g++)
            for (var m = 0; m < movers.Length; m++)
            {
                var (region, list, back, contains) = (regions[g], made[g, m] = [], places[m].Inverse(), movers[m].Shape.Contains);
                if (!present[m])
                    continue;
                var (low, high) = (movers[m].Shape.Min, movers[m].Shape.Max);
                Vector3D[] corners = [.. Enumerable.Range(0, 8).Select(k => places[m].Transform(new((k & 1) == 0 ? low.X : high.X, (k & 2) == 0 ? low.Y : high.Y, (k & 4) == 0 ? low.Z : high.Z)))];
                for (var face = 0; face < region.Faces; face++)
                {
                    // 物体を囲む直方体が、平らな面のどちらか一方の側にあれば、横切っていない。
                    var (on, normal) = region.Edge(face, 0.5, 0.5);
                    if ((!region.IsRound || face < 2) && Math.Abs(corners.Sum(c => Math.Sign(Vector3D.Dot(c - on, normal)))) == corners.Length)
                        continue;
                    bool In(double a, double b) => contains(back.Transform(region.Edge(face, a, b).At));
                    void Look(double a, double b, double size, int left)
                    {
                        var middle = In(a + size / 2, b + size / 2);
                        var near = size * 1e-6;
                        if (left == 0 || middle == In(a + near, b + near) && middle == In(a + size - near, b + near) && middle == In(a + near, b + size - near) && middle == In(a + size - near, b + size - near))
                        {
                            if (middle && region.Edge(face, a + size / 2, b + size / 2) is var (at, n))
                                list.Add((at, n * (region.Area(face) * size * size)));
                            return;
                        }
                        for (var k = 0; k < 4; k++)
                            Look(a + (k & 1) * size / 2, b + (k >> 1) * size / 2, size / 2, left - 1);
                    }
                    for (var k = 0; k < parts * parts; k++)
                        Look((double)(k % parts) / parts, (double)(k / parts) / parts, 1.0 / parts, halvings);
                }
            }
        return made;
    }

    /// <summary>領域のうち、物体が占める割合。</summary>
    private static double Filled(GasRegion region, Func<Vector3D, bool> contains)
    {
        double Look(Vector3D corner, double size, int left)
        {
            bool In(double a, double b, double c) => contains(region.Inside(corner.X + a * size, corner.Y + b * size, corner.Z + c * size));
            const double near = 1e-6;
            var middle = In(0.5, 0.5, 0.5);
            var same = true;
            for (var k = 0; k < 8 && same && left > 0; k++)
                same = middle == In((k & 1) == 0 ? near : 1 - near, (k >> 1 & 1) == 0 ? near : 1 - near, k >> 2 == 0 ? near : 1 - near);
            if (left == 0 || same)
                return middle ? size * size * size : 0;
            return Enumerable.Range(0, 8).Sum(k => Look(corner + new Vector3D(k & 1, k >> 1 & 1, k >> 2) * (size / 2), size / 2, left - 1));
        }
        var shares = new double[parts];
        Parallel.For(0, parts, z => shares[z] = Enumerable.Range(0, parts * parts).Sum(k => Look(new Vector3D(k % parts, k / parts, z) * (1.0 / parts), 1.0 / parts, depth)));
        return shares.Sum();
    }
}

/// <summary>離れた所からの力を、いくつかまとめたもの。</summary>
public sealed class RemoteForces(params IRemoteForces[] parts) : IRemoteForces
{
    /// <summary>力を受ける相手がシーンの物体でない（気体の容器など）時の番号。</summary>
    public const int Outside = -1;

    public double LongestStep => parts.Min(p => p.LongestStep);
    public IReadOnlyList<(int Body, Vector3D Force, Vector3D At, Vector3D Moment)> Act(double time) => [.. parts.SelectMany(p => p.Act(time))];
}
