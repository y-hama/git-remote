using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>温度を計算する物体。</summary>
/// <param name="Index">RigidSolver での番号。弾性体では、剛体の数 + IElasticField での番号。</param>
/// <param name="Shape">物体に固定した座標での形。</param>
/// <param name="Elastic">熱による変形と応力を求めるための、硬さ。</param>
/// <param name="Start">時刻0の位置と向き。</param>
public sealed record HeatedBody(int Index, BodyShape Shape, Pose Start, HeatMaterial Material, double Temperature, HeatSurroundings Outside, ElasticMaterial Elastic)
{
    public HeatCurves? Curves { get; init; }
}

/// <summary>シーンの剛体と弾性体の温度。物体に固定した格子で解き、触れ合う所の伝導と、摩擦や衝突で出た熱を加える。</summary>
public sealed class HeatField : IDisposable
{
    /// <summary>物体の厚さの半分を、幾つの格子に分けるか。</summary>
    private const int cellsAcross = 8;
    /// <summary>表面がこれより近ければ、触れているとみなす。格子の幅を1とする。</summary>
    private const double near = 0.02;
    /// <summary>熱を進める間隔 [s]。熱が広がるのは動きよりずっと遅いので、動きの1ステップごとには解かない。</summary>
    private const double interval = 1.0 / 60;

    /// <summary>熱による変形を解く時に許す、残りの割合。</summary>
    private const double precision = 3e-4;
    /// <summary>熱による変形を求め直す間隔 [s]。</summary>
    private const double renewal = 0.1;

    private readonly HeatedBody[] bodies;
    private readonly HeatGrid[] grids;
    private readonly HeatSolver<float, Fp32> solver;
    private readonly IRigidBodies solids;
    private readonly Dictionary<int, int> places;
    private readonly Dictionary<(int, int), (Pose Pose, List<(int, int, double)> Touching)> pairs = [];
    private readonly WaterField? water;
    /// <summary>弾性体の計算と、その初めの重心。剛体の数 rigid から先の番号が、弾性体を表す。</summary>
    private readonly IElasticField? soft;
    private readonly int rigid;
    private readonly Vector3D[] middles;
    /// <summary>弾性体の摩擦で出て、まだ加えていない熱。物体の番号と、最も近い格子の番号で分ける。</summary>
    private readonly Dictionary<(int Body, int Cell), double> rubbed = [];
    private readonly Dictionary<(int Body, int Cell), int> skins = [];
    /// <summary>物体ごとの、熱による変形。求めない物体では null。</summary>
    private readonly ThermalStress<float, Fp32>?[] stresses;
    private (double, double)?[]? strains;
    /// <summary>熱による変形を、最後に求めた時刻。</summary>
    private double judged;
    /// <summary>水に覆われた表面の、格子の番号、水の格子の番号、面積、間の熱の通りにくさ [m²·K/W]。</summary>
    private List<(int Cell, int Wet, double Area, double Away)> wet = [];
    private double waiting;
    /// <summary>物体ごとに、格子の値を求めるのに使う2つの格子の番号（すべての物体を通した番号）を引く表。</summary>
    private readonly (int Near, int Far)[][] sources;

    /// <param name="maxCells">すべての物体の、格子の数の目安。</param>
    public HeatField(Accelerator accelerator, IReadOnlyList<HeatedBody> bodies, IRigidBodies solids, long maxCells, WaterField? water = null, IElasticField? soft = null, int rigid = int.MaxValue)
    {
        (this.soft, this.rigid) = (soft, rigid);
        middles = [.. bodies.Select(b => b.Index >= rigid ? soft!.Place(b.Index - rigid).Center : default)];
        if (soft is not null)
            soft.KeepsHeat = true;
        (this.bodies, this.solids, this.water) = ([.. bodies], solids, water?.Heat is null ? null : water);
        places = bodies.Index().ToDictionary(b => b.Item.Index, b => b.Index);
        grids = [.. bodies.Select(b => Divide(b.Shape, (double)maxCells / bodies.Count))];
        solver = new(accelerator, [.. bodies.Select((b, i) => new HeatBody(grids[i], p => b.Shape.Contains(b.Shape.Min + p) ? b.Material : null, _ => b.Temperature, b.Outside) { Curves = b.Curves })]);
        stresses = [.. bodies.Select((b, i) =>
        {
            if (b.Material.Expansion <= 0)
                return null;
            var full = b.Material.Density * b.Material.Capacity * grids[i].Cell.X * grids[i].Cell.Y * grids[i].Cell.Z;
            double[] fill = [.. Enumerable.Range(0, grids[i].Cells).Select(c => solver.Find(i, grids[i].Center(c)) is >= 0 and var own ? Math.Min(1, solver.Skin(own).Capacity / full) : 0)];
            return new ThermalStress<float, Fp32>(accelerator, grids[i], fill, b.Elastic, b.Material.Expansion, tolerance: precision);
        })];
        solids.KeepsHeat = true;
        sources = [.. grids.Select((g, b) => Extend(g, b))];
        Meet();
        (Low, High) = (double.PositiveInfinity, double.NegativeInfinity);
        Read();
    }

    /// <summary>始めてから今までで、最も低い温度と高い温度 [K]。</summary>
    public double Low { get; private set; }
    public double High { get; private set; }

    /// <summary>物体ごとの、今の温度の分布。</summary>
    public TemperatureGrid[] Maps { get; private set; } = [];

    /// <summary>物体ごとの、平均と最高の温度 [K]。</summary>
    public (double Mean, double Highest)[] States { get; private set; } = [];
    /// <summary>物体ごとの、融けた割合。融けない物体では null。</summary>
    public double?[] Melted { get; private set; } = [];
    /// <summary>物体ごとの、熱による最も大きい動き [m] と相当応力 [Pa]。求めない物体では null。</summary>
    /// <remarks>力のつり合いは今の温度だけで決まるので、見る時にだけ、0.1 秒ごとに解く。</remarks>
    public (double Move, double Stress)?[] Strains => strains ??= Judge();

    private (double, double)?[] Judge()
    {
        judged = solver.Time;
        return [.. stresses.Select((s, b) =>
        {
            if (s is null)
                return ((double, double)?)null;
            s.Solve(Array.ConvertAll(solver.Temperatures(b), t => double.IsNaN(t) ? 0 : t - bodies[b].Temperature));
            return (s.Bend(), s.Highest());
        })];
    }

    /// <summary>熱による変形を求める物体で、弾性波が物体を横切る時間 ÷ 熱が格子1つに広がる時間。最も大きい値。無ければ 0。</summary>
    public double Slowness => bodies.Where(b => b.Material.Expansion > 0).Select(b => (b.Shape.Max - b.Shape.Min).Length / b.Elastic.ShearSpeed / FastestSpread).DefaultIfEmpty(0).Max();
    public double MeanTemperature => solver.MeanTemperature();
    /// <summary>すべての物体を 1 K 温めるのに要る熱 [J/K]。</summary>
    public double Capacity => solver.Capacity;
    /// <summary>時刻0から増えた、物体が持つ熱 [J]。</summary>
    public double Gained => solver.Heat();
    public long Cells => solver.CellCount;
    /// <summary>反復の上限に達し、目標まで解けなかった回数（温度と、熱による変形）。</summary>
    public long Unfinished => solver.Unfinished + stresses.Sum(s => s?.Unfinished ?? 0);
    /// <summary>最も粗い物体の格子の幅 [m]。</summary>
    public double CellSize => grids.Max(g => Math.Cbrt(g.Cell.X * g.Cell.Y * g.Cell.Z));
    /// <summary>熱が格子1つに広がる時間のうち、最も短いもの [s]。</summary>
    public double FastestSpread => bodies.Select((b, i) => Math.Pow(Math.Min(grids[i].Cell.X, Math.Min(grids[i].Cell.Y, grids[i].Cell.Z)), 2) / b.Material.Diffusivity).Min();
    /// <summary>触れ合っている面の広さの合計 [m²]。</summary>
    public double TouchingArea => pairs.Values.Sum(p => p.Touching.Sum(t => t.Item3));

    /// <summary>今は無い物体の番号（温度を計算する物の中の番号）。</summary>
    private readonly HashSet<int> gone = [];
    /// <summary>弾性体に前に渡した、格子ごとの温度。</summary>
    private readonly Dictionary<int, double[]> softened = [];

    /// <summary>物体（剛体と弾性体を通した番号）が現れたか消えたかを知らせる。無い間は、熱のやり取りをしない。</summary>
    public void Show(int index, bool present)
    {
        if (!places.TryGetValue(index, out var b) || present != gone.Contains(b))
            return;
        if (present)
            gone.Remove(b);
        else
            gone.Add(b);
        solver.Show(b, present);
        // 触れ合いと水に浸かる所は、次の Meet で調べ直す。
        foreach (var key in pairs.Keys.Where(k => k.Item1 == b || k.Item2 == b).ToArray())
            pairs.Remove(key);
        stale = true;
    }

    private bool stale;

    /// <summary>剛体が time だけ進んだ後に呼ぶ。</summary>
    public void Run(double time)
    {
        waiting += time;
        foreach (var (body, solid, other, point, heat) in soft?.TakeHeat() ?? [])
        {
            // 塑性変形の熱は、相手がなく、その物体の中で出る。
            if (solid < 0 && other == body)
            {
                Keep(rigid + body, point, heat);
                continue;
            }
            var (first, second) = (rigid + body, solid >= 0 ? solid : rigid + other);
            var share = Share(first, second);
            Keep(first, point, heat * share.First);
            Keep(second, point, heat * share.Second);
        }
        // 水の動きの変化は速いので、熱が進む間隔ごとに調べ直す。
        if (waiting < interval * (1 - 1e-9))
            return;
        Meet();
        foreach (var (a, b, point, heat) in solids.TakeHeat())
        {
            var share = Share(a, b);
            Give(a, point, heat * share.First);
            Give(b, point, heat * share.Second);
        }
        foreach (var (at, heat) in rubbed)
        {
            // 摩擦の熱は表面で出る。最も近い表面の格子に加える。
            if (!skins.TryGetValue(at, out var skin))
                skins[at] = skin = solver.Patches(at.Body).MinBy(s => (s.Point - grids[at.Body].Center(at.Cell)).Length).Cell;
            solver.Add(solver.Start(at.Body) + skin, heat);
        }
        rubbed.Clear();
        Bathe(waiting);
        solver.Step(waiting);
        Soften();
        waiting = 0;
        Read();
    }

    public void Dispose()
    {
        solver.Dispose();
        foreach (var s in stresses)
            s?.Dispose();
    }

    private void Read()
    {
        States = solver.Look();
        if (solver.Time - judged >= renewal * (1 - 1e-9))
            strains = null;
        Melted = solver.Molten();
        var now = solver.Temperatures();
        (Low, High) = (Math.Min(Low, now.Min()), Math.Max(High, now.Max()));
        Maps = [.. grids.Select((g, b) => new TemperatureGrid(g.X, g.Y, g.Z, bodies[b].Shape.Min, g.Cell, Array.ConvertAll(sources[b], s => (float)(2 * now[s.Near] - now[s.Far]))))];
    }

    /// <summary>物の無い格子の値を、隣の2つの格子 near と far を通る直線を延ばした 2×near−far とする。表面の温度を、格子の間を補って求めるため。</summary>
    /// <remarks>2つ並んでいなければ、最も近い格子の値をそのまま使う（near と far を同じにする）。</remarks>
    private (int Near, int Far)[] Extend(HeatGrid grid, int body)
    {
        var own = Enumerable.Range(0, grid.Cells).Select(i => solver.Find(body, grid.Center(i))).ToArray();
        var found = Array.ConvertAll(own, i => (Near: i, Far: i));
        int At(int x, int y, int z) => x < 0 || y < 0 || z < 0 || x >= grid.X || y >= grid.Y || z >= grid.Z ? -1 : grid.Index(x, y, z);
        var line = new Queue<int>(Enumerable.Range(0, own.Length).Where(i => own[i] >= 0));
        while (line.TryDequeue(out var i))
        {
            var (x, y, z) = (i % grid.X, i / grid.X % grid.Y, i / (grid.X * grid.Y));
            foreach (var (a, b, c) in Sides)
            {
                if (At(x + a, y + b, z + c) is not (>= 0 and var next) || own[next] >= 0)
                    continue;
                var straight = own[i] >= 0 && At(x - a, y - b, z - c) is >= 0 and var back && own[back] >= 0 ? own[back] : -1;
                if (found[next].Near < 0)
                    line.Enqueue(next);
                else if (straight < 0 || found[next].Near != found[next].Far)
                    continue;
                found[next] = straight >= 0 ? (own[i], straight) : found[next].Near < 0 ? (found[i].Near, found[i].Near) : found[next];
            }
        }
        return found;
    }

    private static readonly (int, int, int)[] Sides = [(-1, 0, 0), (1, 0, 0), (0, -1, 0), (0, 1, 0), (0, 0, -1), (0, 0, 1)];

    private double Pull(int index) => places.TryGetValue(index, out var b) ? Math.Sqrt(bodies[b].Material.Conductivity * bodies[b].Material.Density * bodies[b].Material.Capacity) : 0;

    private Pose Place(int b)
    {
        if (bodies[b].Index < rigid)
            return solids.Placement(bodies[b].Index) * bodies[b].Start;
        var (center, turn) = soft!.Place(bodies[b].Index - rigid);
        return new Pose(center - turn.Rotate(middles[b]), turn) * bodies[b].Start;
    }

    /// <summary>物体を囲む球。</summary>
    private (Vector3D Center, double Radius) Bounds(int b)
    {
        var (low, high) = (bodies[b].Shape.Min, bodies[b].Shape.Max);
        return bodies[b].Index < rigid ? solids.Bounds(bodies[b].Index) : (Place(b).Transform((low + high) * 0.5), (high - low).Length / 2);
    }

    /// <summary>触れた所で出た熱の、2つの物体の取り分。熱の染み込みやすさ √(kρc) の割合。温度を計算しない相手との間では、半分だけを受け取る。</summary>
    private (double First, double Second) Share(int a, int b)
    {
        var (ka, kb) = (Pull(a), Pull(b));
        return (ka == 0 ? 0 : kb == 0 ? 0.5 : ka / (ka + kb), kb == 0 ? 0 : ka == 0 ? 0.5 : kb / (ka + kb));
    }

    /// <summary>弾性体の摩擦で出た熱を、物体に固定した格子の番号で覚える。物体は、まとめて加える時までに動くため。</summary>
    /// <remarks>熱は弾性体の格子1つの広さから出る。真ん中だけに加えると、2つの格子の幅の違いで縞ができるので、27点に分ける。</remarks>
    private void Keep(int index, Vector3D point, double heat)
    {
        if (heat == 0 || !places.TryGetValue(index, out var b))
            return;
        var (back, g) = (Place(b).Inverse(), grids[b]);
        for (var k = 0; k < 27; k++)
        {
            var p = back.Transform(point + new Vector3D(k % 3 - 1, k / 3 % 3 - 1, k / 9 - 1) * (soft!.CellSize / 3)) - bodies[b].Shape.Min;
            var cell = g.Index(Math.Clamp((int)(p.X / g.Cell.X), 0, g.X - 1), Math.Clamp((int)(p.Y / g.Cell.Y), 0, g.Y - 1), Math.Clamp((int)(p.Z / g.Cell.Z), 0, g.Z - 1));
            rubbed[(b, cell)] = rubbed.GetValueOrDefault((b, cell)) + heat / 27;
        }
    }

    private void Give(int index, Vector3D point, double heat)
    {
        if (heat == 0 || !places.TryGetValue(index, out var b))
            return;
        var p = Place(b).Inverse().Transform(point) - bodies[b].Shape.Min;
        var cell = solver.Find(b, p);
        // 点は表面にあるので、丸めで格子の外に出ることがある。その時は、最も近い表面に加える。
        if (cell < 0)
            cell = solver.Start(b) + solver.Patches(b).MinBy(s => (s.Point - p).Length).Cell;
        solver.Add(cell, heat);
    }

    /// <summary>触れ合っている表面を探す。</summary>
    private void Meet()
    {
        var changed = stale;
        stale = false;
        for (var a = 0; a < bodies.Length; a++)
            for (var b = a + 1; b < bodies.Length; b++)
            {
                if (gone.Contains(a) || gone.Contains(b))
                    continue;
                var ((ca, ra), (cb, rb)) = (Bounds(a), Bounds(b));
                if ((ca - cb).Length > (ra + rb) * 1.01)
                {
                    changed |= pairs.Remove((a, b));
                    continue;
                }
                // 細かい格子の側の表面から、相手の中を調べる。
                var (from, to) = Size(a) <= Size(b) ? (a, b) : (b, a);
                var relative = Place(to).Inverse() * Place(from);
                if (pairs.TryGetValue((a, b), out var last) && Same(last.Pose, relative, Size(from), ra + rb))
                    continue;
                var touching = new List<(int, int, double)>();
                foreach (var s in solver.Patches(from))
                {
                    var p = relative.Transform(s.Point + bodies[from].Shape.Min + s.Normal * (near * Size(from)));
                    if (!bodies[to].Shape.Contains(p))
                        continue;
                    if (solver.Find(to, p - bodies[to].Shape.Min) is >= 0 and var other)
                        touching.Add((solver.Start(from) + s.Cell, other, s.Area));
                }
                changed |= touching.Count > 0 || last.Touching is { Count: > 0 };
                pairs[(a, b)] = (relative, touching);
            }
        if (water is not null)
        {
            var found = Soak();
            changed |= !found.SequenceEqual(wet);
            wet = found;
        }
        if (changed)
            solver.Touch([.. pairs.Values.SelectMany(p => p.Touching)], wet.Select(w => (w.Cell, w.Area)));
    }

    /// <summary>水に覆われた表面を探す。表面から水の格子の半分だけ外へ出た点が、水の中にあればよい。</summary>
    private List<(int, int, double, double)> Soak()
    {
        var found = new List<(int, int, double, double)>();
        for (var b = 0; b < bodies.Length; b++)
        {
            if (gone.Contains(b))
                continue;
            var place = Place(b);
            foreach (var s in solver.Patches(b))
            {
                var (p, normal) = (place.Transform(s.Point + bodies[b].Shape.Min), place.Rotation.Rotate(s.Normal));
                if (water!.Find(p + normal * (0.5 * water.CellSize)) is not (>= 0 and var cell))
                    continue;
                // 水の格子の真ん中までの距離。表面が格子を横切る所では、残った水の真ん中が表面から離れる。
                var away = Math.Max(0.25 * water.CellSize, Vector3D.Dot(water.Center(cell) - p, normal));
                var own = solver.Start(b) + s.Cell;
                found.Add((own, cell, s.Area, away));
            }
        }
        return found;
    }

    /// <summary>水に覆われた表面を通る熱を、固体と水に、等しく逆向きに加える。</summary>
    private void Bathe(double time)
    {
        if (wet.Count == 0)
            return;
        var (hot, liquid) = (solver.Temperatures(), water!.Warmth);
        var (ours, theirs) = (new Dictionary<int, double>(), new Dictionary<int, double>());
        // 固体の表面までと、水の格子の真ん中までの、熱の通りにくさ。水の熱伝導率は、その格子の今の温度で読む。
        double Depth(int cell, int other, double away) => solver.Skin(cell).Depth + away / water.Heat!.ConductivityAt(liquid[other].Temperature);
        foreach (var (cell, other, area, away) in wet)
        {
            var through = area / Depth(cell, other, away);
            ours[cell] = ours.GetValueOrDefault(cell) + through;
            theirs[other] = theirs.GetValueOrDefault(other) + through;
        }
        foreach (var (cell, other, area, away) in wet)
        {
            var (mass, temperature) = liquid[other];
            var depth = Depth(cell, other, away);
            if (!(mass > 0))
                continue;
            // 熱容量の小さい格子で、1回に渡す熱が行き過ぎないようにする。
            var most = Math.Min(solver.Skin(cell).Capacity / ours[cell], mass * water.Heat!.Capacity / theirs[other]) / 2;
            var heat = (hot[cell] - temperature) * area / depth * Math.Min(time, most);
            solver.Add(cell, -heat);
            water.Warm(other, heat);
        }
    }

    /// <summary>温度で硬さと降伏応力が変わる弾性体へ、温度を渡す。前に渡した温度から 1 K より大きく変わった物体だけを渡す。</summary>
    private void Soften()
    {
        for (var b = 0; b < bodies.Length; b++)
        {
            if (bodies[b].Index < rigid || bodies[b].Elastic.Softening is not { } softening || gone.Contains(b))
                continue;
            var now = solver.Temperatures()[solver.Start(b)..solver.Start(b + 1)];
            if (!softened.TryGetValue(b, out var last))
                softened[b] = last = [.. now.Select(_ => softening.Reference)];
            if (!now.Zip(last).Any(p => Math.Abs(p.First - p.Second) > 1))
                continue;
            softened[b] = now;
            var (back, shape, at) = (bodies[b].Start.Inverse(), bodies[b].Shape, b);
            soft!.Warm(bodies[b].Index - rigid, point =>
            {
                var p = back.Transform(point) - shape.Min;
                var cell = solver.Find(at, p);
                // 表面の近くの点は、丸めで熱の格子の外に出ることがある。その時は、最も近い表面の温度。
                return now[cell >= 0 ? cell - solver.Start(at) : solver.Patches(at).MinBy(s => (s.Point - p).Length).Cell];
            });
        }
    }

    private double Size(int b) => Math.Min(grids[b].Cell.X, Math.Min(grids[b].Cell.Y, grids[b].Cell.Z));

    /// <summary>前に調べた時から、格子の幅の 1/1000 も動いていないか。</summary>
    private static bool Same(Pose a, Pose b, double size, double reach) =>
        (a.Position - b.Position).Length < 1e-3 * size && (a.Rotation.Rotate(Vector3D.UnitX) - b.Rotation.Rotate(Vector3D.UnitX)).Length * reach < 1e-3 * size
        && (a.Rotation.Rotate(Vector3D.UnitY) - b.Rotation.Rotate(Vector3D.UnitY)).Length * reach < 1e-3 * size;

    /// <summary>形をちょうど覆う格子。平らな面が格子の面に重なるので、直方体は誤差なく表せる。</summary>
    private static HeatGrid Divide(BodyShape shape, double most)
    {
        var side = shape.Max - shape.Min;
        // 薄い板でも、厚さの向きに2つは置く。
        var size = Math.Min(shape.HalfThickness, Math.Max(shape.HalfThickness / cellsAcross, Math.Cbrt(side.X * side.Y * side.Z / most)));
        int Count(double length) => Math.Max(2, (int)Math.Round(length / size));
        var (x, y, z) = (Count(side.X), Count(side.Y), Count(side.Z));
        return new(x, y, z, new Vector3D(side.X / x, side.Y / y, side.Z / z));
    }
}
