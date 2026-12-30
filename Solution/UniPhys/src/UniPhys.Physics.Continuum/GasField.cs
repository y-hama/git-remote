using UniPhys.Core;
using UniPhys.Physics.Common;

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
    /// <summary>比熱が温度で変わる気体の断熱の式。null なら、比熱比 <see cref="Ratio"/> が一定。</summary>
    public GasAdiabat? Law { get; init; }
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
/// 面をふさいでいた物が抜けると、その面は口になり、気体が出入りする。
/// </remarks>
public sealed class GasField : IRemoteForces
{
    /// <summary>断面と体積を調べる時の、初めの分け方と、境目をさらに半分に分ける回数。</summary>
    private const int parts = 16, halvings = 4, depth = 5;

    private readonly GasRegion[] regions;
    private readonly (int Index, BodyShape Shape)[] movers;
    private readonly IRigidBodies solids;
    private readonly Pose[] places;
    /// <summary>動く物体が、前に調べた時にあったか。</summary>
    private readonly bool[] present;
    private readonly double[] volumes, starts;
    /// <summary>弾性体の表面が動いて、気体が広がった体積 [m³] と、前に調べた時の広がる速さ [m³/s]。</summary>
    private readonly double[] swept, sweeping;
    /// <summary>領域の中で、水が占める体積の、時刻0からの変化 [m³]。</summary>
    private readonly double[] flooded, soaked;
    /// <summary>容器から弾性体に働く力と、原点のまわりのモーメント。</summary>
    private (Vector3D Force, Vector3D Moment) soft;
    /// <summary>圧力を受けた弾性体の、最も速い速さ [m/s]。</summary>
    private double softFastest;
    /// <summary>始めに対する気体の質量の比と、始めに対する p (V)^γ の比。開いた口が無ければ、どちらも 1 のまま。</summary>
    private readonly double[] amount, entropy;
    /// <summary>口の面を今ふさいでいるか（剛体と弾性体）、開いているか。</summary>
    private readonly bool[,] rigidOn, softOn, open;
    /// <summary>面をふさいでいた物が、最後に面の外側にいたか。</summary>
    private readonly bool[,] leaving;
    /// <summary>面を今ふさいでいる剛体の番号 + 1。</summary>
    private readonly int[,] coveredBy;
    /// <summary>開いた口から出ていった内部エネルギー [J]。入った分は負。</summary>
    private double vented;
    /// <summary>空気の気体定数 [J/(kg·K)]。口から出入りする速さを求めるのに使う。</summary>
    private const double gasConstant = 287;
    /// <summary>領域と動く物体の組ごとの、端を横切る断面。</summary>
    private List<(Vector3D At, Vector3D Area)>[,] cuts;

    /// <param name="bodies">すべての剛体。形は、時刻0の配置での内外で表す。</param>
    public GasField(IReadOnlyList<GasRegion> regions, IReadOnlyList<BodyShape> bodies, IRigidBodies solids)
    {
        (this.regions, this.solids) = ([.. regions], solids);
        movers = [.. bodies.Select((b, i) => (i, b)).Where(b => solids.Movable(b.i))];
        present = [.. movers.Select(m => solids.Present(m.Index))];
        starts = [.. regions.Select(r => r.Volume * (1 - Filled(r, p => bodies.Index().Any(b => solids.Present(b.Index) && b.Item.Contains(p)))))];
        volumes = [.. starts];
        (swept, sweeping) = (new double[this.regions.Length], new double[this.regions.Length]);
        (flooded, soaked, held) = (new double[this.regions.Length], new double[this.regions.Length], new double[this.regions.Length]);
        (amount, entropy) = ([.. this.regions.Select(_ => 1.0)], [.. this.regions.Select(_ => 1.0)]);
        (rigidOn, softOn) = (new bool[this.regions.Length, 6], new bool[this.regions.Length, 6]);
        (open, leaving) = (new bool[this.regions.Length, 6], new bool[this.regions.Length, 6]);
        coveredBy = new int[this.regions.Length, 6];
        places = [.. movers.Select(m => solids.Placement(m.Index))];
        cuts = Cut();
        Crossed = [.. regions.Select((_, r) => Open(r) > 0)];
        solids.Remote = solids.Remote is { } other ? new RemoteForces(other, this) : this;
    }

    public int Count => regions.Length;
    /// <summary>弾性体が水に浸っているか。浸っていれば、始めに弾性体が占めた体積を覚えておく。</summary>
    private bool dipped;
    private readonly double[] held;
    /// <summary>気体が占める体積 [m³]。</summary>
    public IReadOnlyList<double> Volumes => Enumerable.Range(0, regions.Length).Select(Volume).ToArray();
    private double Volume(int gas) => volumes[gas] + swept[gas] - flooded[gas];

    /// <summary>水のあるシーンか。水があれば、気体の力は水の圧力の計算が剛体に伝えるので、ここでは加えない。</summary>
    public bool Submerged { get; set; }

    /// <summary>
    /// 中心 at、1辺 size の立方体に働く気体の圧力と外の圧力の差。少しでも領域にかかれば、その気体の圧力とする
    /// （中心だけで決めると、壁ぎわの升が外の圧力になり、水が壁ぎわへ押し込まれる）。どの領域にもかからなければ 0。
    /// </summary>
    public double Gauge(Vector3D at, double size = 0)
    {
        var (sum, total) = (0.0, 0.0);
        for (var g = 0; g < regions.Length; g++)
            if (Share(regions[g], at, size) is > 0 and var share)
                (sum, total) = (sum + share * (Pressure(g) - regions[g].Outside), total + share);
        return total > 0 ? sum / total : 0;
    }

    /// <summary>外の圧力との差が最も大きい領域の、差の大きさ。</summary>
    public double Furthest => Enumerable.Range(0, regions.Length).Max(g => Math.Abs(Pressure(g) - regions[g].Outside));

    /// <summary>最初の領域の、外の圧力との差。水の圧力は、この値を基準にして解く。</summary>
    public double Base => Pressure(0) - regions[0].Outside;

    /// <summary>水が動いた後に呼ぶ。水が占める分だけ、気体の体積は小さい。</summary>
    /// <param name="start">時刻0。水が占める分を、気体の始めの体積から除く。</param>
    public void Flood(IReadOnlyList<(Vector3D At, double Volume)> water, double size, bool start = false)
    {
        for (var g = 0; g < regions.Length; g++)
        {
            var filling = 0.0;
            foreach (var (at, volume) in water)
                filling += volume * Share(regions[g], at, size);
            if (start)
                (soaked[g], starts[g], volumes[g]) = (filling, starts[g] - filling, volumes[g] - filling);
            flooded[g] = filling - soaked[g];
            if (starts[g] <= 0)
                throw new InvalidOperationException("気体の領域が、水で埋まっています");
        }
    }
    /// <summary>直前の <see cref="Press"/> で弾性体に加えた力と、原点のまわりのモーメント。容器が受け持つ。</summary>
    public (Vector3D Force, Vector3D Moment) Given => soft;
    // 比熱が変わる気体の entropy は、断熱の式に渡す体積の比に掛ける値（外から入った気体で変わる）。
    public double Pressure(int gas) => regions[gas] is { Law: not null } r
        ? r.Pressure * amount[gas] * (starts[gas] / Volume(gas)) * (Temperature(gas) / r.Temperature)
        : regions[gas].Pressure * entropy[gas] * Math.Pow(starts[gas] / Volume(gas), regions[gas].Ratio);
    public double Temperature(int gas) => regions[gas].Law is { } law
        ? law.Temperature(entropy[gas] * amount[gas] * starts[gas] / Volume(gas))
        : regions[gas].Temperature * Pressure(gas) * Volume(gas) / (regions[gas].Pressure * starts[gas] * amount[gas]);
    /// <summary>今の温度での比熱比。</summary>
    public double Ratio(int gas) => regions[gas].Law?.Ratio(Temperature(gas)) ?? regions[gas].Ratio;

    /// <summary>時刻0に領域にあった気体の質量 [kg]（比熱が変わる気体。空気）。</summary>
    private double StartMass(int gas) => regions[gas].Pressure * starts[gas] / (GasAdiabat.Air * regions[gas].Temperature);

    /// <summary>内部エネルギー。比熱が変わる気体では、0 K から初めの温度までは初めの比熱とする（差だけが意味を持つ）。</summary>
    private double Internal(int gas)
    {
        var region = regions[gas];
        return region.Law is { } law
            ? StartMass(gas) * amount[gas] * (law.Constant(region.Temperature) * region.Temperature + law.Gain(Temperature(gas)))
            : Volume(gas) * Pressure(gas) / (region.Ratio - 1);
    }
    /// <summary>開いた口の面積 [m²]。</summary>
    public double Mouth(int gas) => Enumerable.Range(0, regions[gas].Faces).Where(f => open[gas, f]).Sum(f => regions[gas].Area(f));
    /// <summary>気体の内部エネルギーと、外の圧力に逆らって広がった分 [J]。</summary>
    public double Energy => regions.Select((r, i) => Internal(i) + Volume(i) * r.Outside).Sum() + vented;
    /// <summary>端を横切る物体が、今までにあったか。</summary>
    public bool[] Crossed { get; }
    /// <summary>端を横切る断面の広さ [m²]。</summary>
    public double Open(int gas) => Enumerable.Range(0, movers.Length).Sum(m => cuts[gas, m].Sum(c => c.Area.Length));
    /// <summary>端を横切る物体の、最も速い速さ [m/s]。</summary>
    public double Fastest => Math.Max(softFastest, (from g in Enumerable.Range(0, regions.Length) from m in Enumerable.Range(0, movers.Length) where cuts[g, m].Count > 0 select solids.VelocityAt(movers[m].Index, Middle(cuts[g, m])).Length).DefaultIfEmpty(0).Max());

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
                        var pace = area * Math.Sqrt(Ratio(g) * Pressure(g) * hold.Lightness / Volume(g));
                        var rate = area * solids.VelocityAt(movers[m].Index, Middle(cut)).Length / Volume(g);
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
        Mouths();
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
                if (!Submerged && cuts[g, m] is { Count: > 0 } cut)
                {
                    var (at, over) = (Middle(cut), Pressure(g) - regions[g].Outside);
                    var (force, moment) = cut.Aggregate((Force: Vector3D.Zero, Moment: Vector3D.Zero), (sum, c) => (sum.Force + c.Area * over, sum.Moment + Vector3D.Cross(c.At - at, c.Area * over)));
                    pushes.Add((movers[m].Index, force, at, moment));
                    pushes.Add((RemoteForces.Outside, -force, at, -moment));
                }
        return pushes;
    }

    /// <summary>
    /// 弾性体の表面の動きで気体が広がった分を足し、気体の圧力が弾性体の表面に与える加速度を返す。
    /// 体積の割合 χ の傾きが表面なので、力の密度は (p − 外の圧力) ∇χ。密度で重みを付けた 2(p − 外の圧力)∇χ/ρ を加速度とする
    /// （格子の力を足すと、表面の形によらず、差圧 × 断面積になる）。
    /// 広がる速さは、この力の向きの重み 2∇χ と表面の速度の積の和で求める。力がする仕事と気体が失うエネルギーが一致し、縮んだ弾性体の表面の動きも数えられる。
    /// </summary>
    /// <param name="pieces">弾性体の一片。</param>
    /// <param name="solid">剛体の中か。剛体と触れている面には、気体が入らない。</param>
    /// <param name="elapsed">前に呼んでから進んだ時間 [s]。0 は時刻0で、弾性体が占める分を気体の始めの体積から除く。</param>
    /// <param name="wet">水の中か。水に接する面の動きは、水の量（<see cref="Flood"/>）が数えるので、気体の体積の変化には数えない。
    /// 水が無いシーンでは null。水に浸る物には、その水の上の気体の圧力からの差だけを加える。</param>
    public Func<Vector3D, double, Vector3D> Press(IReadOnlyList<MatterPiece> pieces, Func<Vector3D, bool> solid, double elapsed, Func<Vector3D, bool>? wet = null)
    {
        if (elapsed == 0)
            for (var g = 0; g < regions.Length; g++)
            {
                var filling = pieces.Sum(p => p.Volume * Share(regions[g], p.Position, p.Size));
                (starts[g], volumes[g]) = (starts[g] - filling, volumes[g] - filling);
            }
        (soft, softFastest) = (default, 0);
        // 移流で残る、ごく薄い分は、口をふさいでいるとはみなさない。
        MatterPiece[] dense = [.. pieces.Where(p => p.Volume > 0.1 * p.Size * p.Size * p.Size)];
        for (var g = 0; g < regions.Length; g++)
            for (var f = 0; f < regions[g].Faces; f++)
            {
                var covering = dense.Any(piece => Straddles(regions[g], f, piece));
                // 面から離れた時に、面の外側の方に一片が多ければ、抜けたとみなす。
                if (softOn[g, f] && !covering)
                {
                    var (outside, inside) = (0, 0);
                    var (on, outward) = regions[g].Edge(f, 0.5, 0.5);
                    foreach (var piece in dense)
                        if (Over(regions[g], f, piece.Position))
                            (outside, inside) = Vector3D.Dot(piece.Position - on, outward) > 0 ? (outside + 1, inside) : (outside, inside + 1);
                    leaving[g, f] = outside > inside;
                }
                softOn[g, f] = covering;
            }
        Mouths();
        if (pieces.Count == 0)
            return (_, _) => default;
        var (size, origin) = (pieces[0].Size, pieces[0].Position);
        var filled = new Dictionary<(int, int, int), double>();
        foreach (var piece in pieces)
            Spread((piece.Position - origin) * (1 / size), (at, weight) => filled[at] = filled.GetValueOrDefault(at) + weight * piece.Volume / (size * size * size));
        // 剛体と水の中の点は、埋まっているとみなす。水に接する面の圧力は、水の圧力の計算が伝える。
        double Fill(int x, int y, int z)
        {
            if (filled.TryGetValue((x, y, z), out var own) && own >= 1)
                return 1;
            var at = origin + new Vector3D(x, y, z) * size;
            return solid(at) || wet?.Invoke(at) == true ? 1 : own;
        }
        var slopes = new Dictionary<(int, int, int), Vector3D>();
        foreach (var piece in pieces)
            Spread((piece.Position - origin) * (1 / size), (at, _) =>
            {
                var (x, y, z) = at;
                if (!slopes.ContainsKey(at))
                    slopes[at] = new Vector3D(Fill(x + 1, y, z) - Fill(x - 1, y, z), Fill(x, y + 1, z) - Fill(x, y - 1, z), Fill(x, y, z + 1) - Fill(x, y, z - 1)) * (1 / (2 * size));
            });
        Vector3D Slope(Vector3D position)
        {
            var slope = Vector3D.Zero;
            Spread((position - origin) * (1 / size), (at, weight) => slope += slopes.GetValueOrDefault(at) * weight);
            return slope;
        }
        var rates = new double[regions.Length];
        foreach (var piece in pieces)
        {
            var normal = Slope(piece.Position) * (2 * piece.Volume);
            for (var g = 0; g < regions.Length; g++)
            {
                var inside = normal * Share(regions[g], piece.Position, piece.Size);
                rates[g] += Vector3D.Dot(inside, piece.Velocity);
            }
        }
        // 物に接する水の格子点。水に浸る物の中には水が無いので、物の一片の隣を調べる。
        List<Vector3D> shore = wet is null ? [] : [.. slopes.Keys.SelectMany(k => new[] { (k.Item1 + 1, k.Item2, k.Item3), (k.Item1 - 1, k.Item2, k.Item3), (k.Item1, k.Item2 + 1, k.Item3), (k.Item1, k.Item2 - 1, k.Item3), (k.Item1, k.Item2, k.Item3 + 1), (k.Item1, k.Item2, k.Item3 - 1) })
            .Distinct().Select(k => origin + new Vector3D(k.Item1, k.Item2, k.Item3) * size).Where(wet)];
        double Filling(int g) => pieces.Sum(p => p.Volume * Share(regions[g], p.Position, p.Size));
        if (elapsed == 0)
            dipped = shore.Count > 0;
        for (var g = 0; g < regions.Length; g++)
        {
            // 水に浸った物があれば、気体の体積は、領域から水と物の体積を引いた残りである。乾いた面の動きを積むと、
            // 水の中へ沈んだ分を気体が広がったと数えてしまう。
            if (dipped)
            {
                if (elapsed == 0)
                    held[g] = Filling(g);
                swept[g] = held[g] - Filling(g);
            }
            else
                swept[g] += (sweeping[g] + rates[g]) / 2 * elapsed;
            sweeping[g] = rates[g];
        }
        double[] over = [.. regions.Select((r, g) => Pressure(g) - r.Outside)];
        double Within(Vector3D position)
        {
            var within = 0.0;
            for (var g = 0; g < regions.Length; g++)
                within += over[g] * Share(regions[g], position, size);
            return within;
        }
        // 水に接する面に、水の圧力の計算が伝えるのは、その水の上の気体の圧力からの差だけである。
        // 同じ物の乾いた面も、同じ値からの差にする。一様な圧力は閉じた面への合計が 0 なので、動きは変わらない。
        var reference = shore.Count > 0 ? shore.Average(Within) : 0;
        Vector3D Push(Vector3D position)
        {
            var within = Within(position);
            return within == reference ? default : Slope(position) * (2 * (within - reference));
        }
        foreach (var piece in pieces)
        {
            var force = Push(piece.Position) * piece.Volume;
            soft = (soft.Force + force, soft.Moment + Vector3D.Cross(piece.Position, force));
            if (force != default)
                softFastest = Math.Max(softFastest, piece.Velocity.Length);
        }
        return (position, density) => Push(position) * (1 / density);
    }

    /// <summary>点が、領域の面 face を法線の向きに延ばした柱の中にあるか。</summary>
    private static bool Over(GasRegion region, int face, Vector3D at)
    {
        var q = region.Pose.Inverse().Transform(at);
        if (region.IsRound)
            return face < 2 ? q.X * q.X + q.Y * q.Y < region.Half.X * region.Half.X && Math.Sign(q.Z) == face * 2 - 1
                : Math.Abs(q.Z) < region.Half.Z;
        var axis = face / 2;
        return Math.Sign(axis == 0 ? q.X : axis == 1 ? q.Y : q.Z) == face % 2 * 2 - 1
            && (axis == 0 || Math.Abs(q.X) < region.Half.X) && (axis == 1 || Math.Abs(q.Y) < region.Half.Y) && (axis == 2 || Math.Abs(q.Z) < region.Half.Z);
    }

    /// <summary>一片が、領域の面 face をまたいでいるか。</summary>
    private static bool Straddles(GasRegion region, int face, MatterPiece piece)
    {
        // 面に接する一片（中心がちょうど半分の幅だけ離れる）も数える。
        var (q, half) = (region.Pose.Inverse().Transform(piece.Position), piece.Size / 2);
        if (region.IsRound)
        {
            var radius = Math.Sqrt(q.X * q.X + q.Y * q.Y);
            return face < 2 ? Math.Abs(q.Z - (face == 0 ? -region.Half.Z : region.Half.Z)) < half && radius < region.Half.X
                : Math.Abs(radius - region.Half.X) < half && Math.Abs(q.Z) < region.Half.Z;
        }
        var (_, outward) = region.Edge(face, 0.5, 0.5);
        var n = region.Pose.Rotation.Conjugate().Rotate(outward);
        for (var axis = 0; axis < 3; axis++)
        {
            var (x, limit, normal) = axis == 0 ? (q.X, region.Half.X, n.X) : axis == 1 ? (q.Y, region.Half.Y, n.Y) : (q.Z, region.Half.Z, n.Z);
            if (Math.Abs(normal) > 0.5 ? Math.Abs(x - limit * Math.Sign(normal)) > 1.01 * half : Math.Abs(x) >= limit)
                return false;
        }
        return true;
    }

    /// <summary>格子の座標の点を、まわりの8点に直線で配る。</summary>
    private static void Spread(Vector3D at, Action<(int, int, int), double> visit)
    {
        var (x, y, z) = ((int)Math.Floor(at.X), (int)Math.Floor(at.Y), (int)Math.Floor(at.Z));
        var (a, b, c) = (at.X - x, at.Y - y, at.Z - z);
        for (var k = 0; k < 8; k++)
        {
            var weight = ((k & 1) == 0 ? 1 - a : a) * ((k & 2) == 0 ? 1 - b : b) * ((k & 4) == 0 ? 1 - c : c);
            if (weight > 1e-9)
                visit((x + (k & 1), y + (k >> 1 & 1), z + (k >> 2)), weight);
        }
    }

    /// <summary>中心 at、1辺 size の立方体のうち、領域の中にある割合。立方体は領域の向きにそろえて数える。</summary>
    private static double Share(GasRegion region, Vector3D at, double size)
    {
        var q = region.Pose.Inverse().Transform(at);
        double Along(double half, double x) => size > 0 ? Math.Clamp((Math.Min(x + size / 2, half) - Math.Max(x - size / 2, -half)) / size, 0, 1) : Math.Abs(x) < half ? 1 : 0;
        return region.IsRound
            ? (size > 0 ? Math.Clamp((region.Half.X - Math.Sqrt(q.X * q.X + q.Y * q.Y)) / size + 0.5, 0, 1) : Along(region.Half.X, Math.Sqrt(q.X * q.X + q.Y * q.Y))) * Along(region.Half.Z, q.Z)
            : Along(region.Half.X, q.X) * Along(region.Half.Y, q.Y) * Along(region.Half.Z, q.Z);
    }

    /// <summary>
    /// 面をふさいでいた物が外へ抜けると、その面は開いた口になる。物が中へ沈んで面から離れただけなら、口は開かない。
    /// 再びふさげば閉じる。
    /// </summary>
    private void Mouths()
    {
        for (var g = 0; g < regions.Length; g++)
            for (var f = 0; f < regions[g].Faces; f++)
                open[g, f] = !rigidOn[g, f] && !softOn[g, f] && leaving[g, f];
    }

    /// <summary>開いた口を通る、断熱の流れ（損失の無いノズル）。上流の圧力が下流の約 1.9 倍より高ければ、口で音速になって流量が頭打ちになる。</summary>
    public void Flow(double time)
    {
        for (var g = 0; g < regions.Length; g++)
        {
            var (region, area) = (regions[g], Mouth(g));
            if (area <= 0 || time <= 0)
                continue;
            // 空になる時間（体積 ÷ 口の面積 ÷ 音速）より十分短く分けて進める。
            var parts = (int)Math.Min(1000, Math.Ceiling(time * area * Math.Sqrt(Ratio(g) * gasConstant * Temperature(g)) / (0.05 * Volume(g))));
            for (var part = 0; part < parts; part++)
                Flow(g, area, time / parts);
        }
    }

    private void Flow(int g, double area, double time)
    {
        var region = regions[g];
        var (ratio, pressure, volume) = (Ratio(g), Pressure(g), Volume(g));
        var outward = pressure > region.Outside;
        var (up, down) = outward ? (pressure, region.Outside) : (region.Outside, pressure);
        if (up - down <= 1e-9 * up)
            return;
        var temperature = outward ? Temperature(g) : region.Temperature;
        var critical = Math.Pow(2 / (ratio + 1), ratio / (ratio - 1));
        var across = Math.Max(down / up, critical);
        var shape = across <= critical ? Math.Pow(2 / (ratio + 1), (ratio + 1) / (2 * (ratio - 1)))
            : Math.Sqrt(2 / (ratio - 1) * Math.Max(0, Math.Pow(across, 2 / ratio) - Math.Pow(across, (ratio + 1) / ratio)));
        // 始めの質量に対する、流れた質量の比。外の圧力を通り越さないようにする。
        var start = region.Pressure * starts[g];
        var flowed = area * time * up * Math.Sqrt(ratio * gasConstant / temperature) * shape * region.Temperature / start;
        var before = Internal(g);
        if (outward)
        {
            flowed = Math.Min(flowed, amount[g] * (1 - Math.Pow(region.Outside / pressure, 1 / ratio)));
            // 残った気体は、外へ出る分だけ断熱で膨らむ。比熱が変わる気体では、amount が減ることがそのまま表す。
            if (region.Law is null)
                entropy[g] *= Math.Pow(1 - flowed / amount[g], ratio);
            amount[g] -= flowed;
        }
        else
        {
            flowed = Math.Min(flowed, (region.Outside - pressure) * volume / (ratio * start));
            if (region.Law is { } law)
            {
                // 外の気体（初めの温度）が持ち込むエンタルピーと、中の内部エネルギーの和から、混ざった後の温度を求める。
                var gain = (amount[g] * law.Gain(Temperature(g)) + flowed * GasAdiabat.Air * region.Temperature) / (amount[g] + flowed);
                var mixed = law.AtGain(gain);
                amount[g] += flowed;
                entropy[g] = law.Squeeze(mixed) / (amount[g] * starts[g] / volume);
            }
            else
            {
                var after = pressure + (ratio - 1) * (ratio / (ratio - 1) * start * flowed) / volume;
                entropy[g] *= after / pressure;
                amount[g] += flowed;
            }
        }
        vented += before - Internal(g);
    }

    private static Vector3D Middle(List<(Vector3D At, Vector3D Area)> cut) => cut.Aggregate((Sum: Vector3D.Zero, Area: 0.0), (s, c) => (s.Sum + c.At * c.Area.Length, s.Area + c.Area.Length)) is var t ? t.Sum * (1 / t.Area) : default;

    private List<(Vector3D, Vector3D)>[,] Cut()
    {
        var made = new List<(Vector3D, Vector3D)>[regions.Length, movers.Length];
        var covering = new bool[regions.Length, 6];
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
                            {
                                list.Add((at, n * (region.Area(face) * size * size)));
                                covering[g, face] = true;
                                coveredBy[g, face] = m + 1;
                            }
                            return;
                        }
                        for (var k = 0; k < 4; k++)
                            Look(a + (k & 1) * size / 2, b + (k >> 1) * size / 2, size / 2, left - 1);
                    }
                    for (var k = 0; k < parts * parts; k++)
                        Look((double)(k % parts) / parts, (double)(k / parts) / parts, 1.0 / parts, halvings);
                }
            }
        for (var g = 0; g < regions.Length; g++)
            for (var f = 0; f < regions[g].Faces; f++)
            {
                rigidOn[g, f] = covering[g, f];
                // 面から離れた時は、ふさいでいた物が外側にいれば、抜けたとみなす。
                if (!covering[g, f] && coveredBy[g, f] is > 0 and var m)
                {
                    var (on, outward) = regions[g].Edge(f, 0.5, 0.5);
                    leaving[g, f] = Vector3D.Dot(places[m - 1].Transform((movers[m - 1].Shape.Min + movers[m - 1].Shape.Max) * 0.5) - on, outward) > 0;
                    coveredBy[g, f] = 0;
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
