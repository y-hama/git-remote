using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>シーンの中の水。水と、触れる剛体を含む領域を1つの格子で覆い、剛体と一緒に進める。</summary>
public sealed class WaterField : IDisposable
{
    private const int parts = 4;
    private WaterSolver<float, Fp32> solver;
    private RigidWaterBodies? bodies;
    private FluidGrid grid;
    private Vector3D origin;
    private readonly Vector3D gravity;
    private readonly Func<Vector3D, Vector3D, Vector3D?, RigidWaterBodies?, RigidWaterBodies>? surround;
    /// <summary>領域を広げる範囲の下側と上側の限り。動かない物と、始めの領域を囲む直方体から、水の最も短い辺の長さだけ外まで。上には限りが無い。</summary>
    private readonly Vector3D floor, ceiling;
    /// <summary>領域を広げてよい格子の数の上限。</summary>
    private readonly long most;
    private readonly IRigidBodies? solids;
    private readonly double density, viscosity;

    /// <param name="sources">時刻0に水が占める所と、その速度。剛体と重なる所は除く。重なる水は1つの水になる。</param>
    /// <param name="boxes">剛体ごとの、時刻0に物体を囲む直方体と、動かないか。</param>
    /// <param name="wholes">まとまって動く剛体の番号。</param>
    /// <param name="maxCells">格子の数の目安。</param>
    /// <param name="step">Run に渡す時間。</param>
    public WaterField(Accelerator accelerator, FluidMaterial material, IReadOnlyList<(BodyShape Shape, Vector3D Velocity)> sources, Vector3D gravity, IRigidBodies? solids, IReadOnlyList<(Vector3D Min, Vector3D Max, bool Fixed)> boxes, IReadOnlyList<int[]> wholes, long maxCells, double step, WaterHeat? heat = null, IReadOnlySet<int>? held = null, IMatter? soft = null, IReadOnlyList<ContinuumBody>? softBodies = null)
    {
        (Heat, this.soft) = (heat, soft);
        (this.gravity, this.solids, density, viscosity) = (gravity, solids, material.Density, material.Viscosity);
        Tension = material.SurfaceTension;
        // 今は無い固体は、水を押しのけない。条件で出入りする固体は、領域を削る理由にしない。
        double Outside(Vector3D p) => Enumerable.Range(0, boxes.Count).Where(solids!.Present).Select(b => solids.Distance(b, p)).DefaultIfEmpty(1).Min();
        double Lasting(Vector3D p) => Enumerable.Range(0, boxes.Count).Where(b => held?.Contains(b) != true).Select(b => solids!.Distance(b, p)).DefaultIfEmpty(1).Min();
        // 水ごとに領域と格子の幅を決め、全体を囲む領域を、最も細かい幅で分ける。離れた所に水を足しても、粗くならない。
        var (low, high) = (Vector3D.Zero, Vector3D.Zero);
        var reach = 0.0;
        for (var n = 0; n < sources.Count; n++)
        {
            var shape = sources[n].Shape;
            var (a, b) = Domain(shape, boxes);
            var size = Math.Cbrt((b.X - a.X) * (b.Y - a.Y) * (b.Z - a.Z) / maxCells);
            // 固体だけの層を外側から除く。除いた分だけ、格子を細かくできる。
            for (var k = 0; k < 2; k++)
            {
                (a, b) = Trim(a, b, size, p => Lasting(p) < 0);
                size = Math.Cbrt((b.X - a.X) * (b.Y - a.Y) * (b.Z - a.Z) / maxCells);
            }
            (low, high) = n == 0 ? (a, b) : (Least(low, a), Most(high, b));
            CellSize = n == 0 ? size : Math.Min(CellSize, size);
            var side = shape.Max - shape.Min;
            reach = Math.Max(reach, Math.Min(side.X, Math.Min(side.Y, side.Z)));
        }
        int Count(double length) => Math.Max(4, (int)Math.Round(length / CellSize));
        grid = new(Count(high.X - low.X), Count(high.Y - low.Y), Count(high.Z - low.Z), CellSize, FluidEdge.Wall, FluidEdge.Wall, FluidEdge.Wall);
        Size = new Vector3D(grid.X, grid.Y, grid.Z) * CellSize;
        // 端数は、底を合わせて、上と左右に分ける。
        origin = new((low.X + high.X - Size.X) / 2, (low.Y + high.Y - Size.Y) / 2, low.Z);
        if (solids is not null)
        {
            surround = (at, size, given, previous) => new(solids, wholes, [.. boxes.Select(b => (b.Min, b.Max))], gravity, at, size, held) { DrivenElsewhere = soft is not null, Previous = previous };
            bodies = surround(origin, Size, null, null);
        }
        var (below, above) = (origin, origin + Size);
        foreach (var (min, max, still) in boxes)
            if (still)
                (below, above) = (Least(below, min), Most(above, max));
        (floor, ceiling) = (below - new Vector3D(reach, reach, reach), above + new Vector3D(reach, reach, reach));
        most = Math.Max(grid.Cells, Math.Min(MostCells, maxCells * Growth));

        double Fill(Vector3D center)
        {
            // 流体の形を囲む箱の外の格子には、水が無い。中の点を調べなくても答えは同じ。
            var (near, far) = (origin + center - new Vector3D(CellSize, CellSize, CellSize) * 0.5, origin + center + new Vector3D(CellSize, CellSize, CellSize) * 0.5);
            if (sources.All(q => far.X <= q.Shape.Min.X || far.Y <= q.Shape.Min.Y || far.Z <= q.Shape.Min.Z || near.X >= q.Shape.Max.X || near.Y >= q.Shape.Max.Y || near.Z >= q.Shape.Max.Z))
                return 0;
            var (wet, open, within) = (0, 0, 0);
            // 固体の表面から格子2つぶんより離れた格子は、中のどの点も同じ側にある。点ごとの距離は調べない（固体の距離は時間がかかる）。
            var clear = Outside(origin + center);
            for (var k = 0; k < parts * parts * parts; k++)
            {
                var p = origin + center + (new Vector3D(k % parts, k / parts % parts, k / (parts * parts)) + new Vector3D(0.5, 0.5, 0.5) - new Vector3D(parts, parts, parts) * 0.5) * (CellSize / parts);
                var inside = sources.Any(q => q.Shape.Contains(p)) ? 1 : 0;
                within += inside;
                if ((clear > 2 * CellSize ? 1 : clear < -2 * CellSize ? -1 : Outside(p)) <= 0 || softBodies?.Any(b => b.Contains(p)) == true)
                    continue;
                open++;
                wet += inside;
            }
            // 触れ合う固体の間のわずかなすき間も、初めから水に浸かっているとみなす。
            return open > 0 ? (double)wet / open : (double)within / (parts * parts * parts);
        }
        // 速度は、その点を含む水の値。どれにも入らない点は、近い水の値とする。
        Vector3D Start(Vector3D center) => sources.Count == 1 ? sources[0].Velocity
            : sources.OrderBy(q => q.Shape.Contains(origin + center) ? 0 : (origin + center - (q.Shape.Min + q.Shape.Max) * 0.5).Length).First().Velocity;
        solver = new(accelerator, grid, material, Fill, Start, gravity, bodies, longest: step, heat: heat, soft: soft, softOrigin: origin);
        // 水を作る時に、初めの速度を縮まないようにそろえる力積は、時刻0の状態に含める。
        (initial, started) = (Totals(), solver.SoftGiven);
        Feel();
    }

    /// <summary>熱の性質。温度を計算しなければ null。</summary>
    public WaterHeat? Heat { get; }
    /// <summary>今までで最も冷えた所の粘性率 ÷ 計算で表せる最も大きい粘性率。1 を超える所は、実際より流れやすい。</summary>
    /// <summary>表面張力 [N/m]。</summary>
    public double Tension { get; }

    public double Thickness => Heat?.Thickening is { } law ? viscosity * Math.Pow(10, (law.Temperature - Range.Low) / law.Tenfold) * solver.TimeStep / (density * CellSize * CellSize) / WaterSolver<float, Fp32>.Thickest : 0;
    /// <summary>格子ごとの、水の質量 [kg] と温度 [K]。</summary>
    public (double Mass, double Temperature)[] Warmth
    {
        get
        {
            Feel();
            return warmth;
        }
    }
    /// <summary>始めてから今までで、最も低い温度と高い温度 [K]。わずかな水しか無い格子は数えない。</summary>
    public (double Low, double High) Range
    {
        get
        {
            Feel();
            return range;
        }
    }
    public (double Mean, double Highest) Temperature
    {
        get
        {
            Feel();
            return temperature;
        }
    }

    /// <summary>ワールドの点 p を含み、水が半分以上を占める格子の番号。無ければ −1。</summary>
    public int Find(Vector3D p)
    {
        if (Absent)
            return -1;
        Feel();
        var q = (p - origin) * (1 / CellSize);
        var (x, y, z) = ((int)Math.Floor(q.X), (int)Math.Floor(q.Y), (int)Math.Floor(q.Z));
        if (x < 0 || y < 0 || z < 0 || x >= grid.X || y >= grid.Y || z >= grid.Z)
            return -1;
        var i = (z * grid.Y + y) * grid.X + x;
        return fill[i] >= 0.5 ? i : -1;
    }

    /// <summary>格子の真ん中の、ワールドの位置。</summary>
    public Vector3D Center(int cell) => origin + grid.Center(cell);

    /// <summary>格子の水に熱を加える [J]。</summary>
    public void Warm(int cell, double joules)
    {
        solver.Warm(cell, joules);
        felt = false;
    }

    private double[] fill = [];
    private (double Mass, double Temperature)[] warmth = [];
    private (double Low, double High) range = (double.PositiveInfinity, double.NegativeInfinity);
    private (double Mean, double Highest) temperature;
    /// <summary>読み取った温度が、今のものか。</summary>
    private bool felt;

    private void Feel()
    {
        if (Heat is null || felt)
            return;
        felt = true;
        (warmth, fill) = (solver.Temperatures(), solver.Fill());
        var (mass, sum, highest) = (0.0, 0.0, double.NegativeInfinity);
        for (var i = 0; i < fill.Length; i++)
        {
            if (!(warmth[i].Mass > 0))
                continue;
            (mass, sum) = (mass + warmth[i].Mass, sum + warmth[i].Mass * warmth[i].Temperature);
            if (fill[i] < 0.5)
                continue;
            highest = Math.Max(highest, warmth[i].Temperature);
            range.Low = Math.Min(range.Low, warmth[i].Temperature);
        }
        range.High = Math.Max(range.High, highest);
        temperature = (sum / mass, highest);
    }

    /// <summary>描画のための温度の分布。水の無い格子には、周りの水の温度の平均を入れる。</summary>
    public TemperatureGrid Map()
    {
        var known = Array.ConvertAll(Warmth, w => w.Mass > 0 ? (float)w.Temperature : float.NaN);
        for (var i = 0; i < known.Length; i++)
            if (fill[i] < 0.5)
                known[i] = float.NaN;
        for (var pass = 0; pass < 2; pass++)
        {
            var from = known;
            known = [.. from];
            Parallel.For(0, grid.Z, z =>
            {
                for (var i = z * grid.X * grid.Y; i < (z + 1) * grid.X * grid.Y; i++)
                {
                    if (!float.IsNaN(from[i]))
                        continue;
                    var (sum, count) = (0f, 0);
                    for (var k = 0; k < 27; k++)
                    {
                        var (x, y, w) = (i % grid.X + k % 3 - 1, i / grid.X % grid.Y + k / 3 % 3 - 1, z + k / 9 - 1);
                        if (x < 0 || y < 0 || w < 0 || x >= grid.X || y >= grid.Y || w >= grid.Z || float.IsNaN(from[(w * grid.Y + y) * grid.X + x]))
                            continue;
                        sum += from[(w * grid.Y + y) * grid.X + x];
                        count++;
                    }
                    if (count > 0)
                        known[i] = sum / count;
                }
            });
        }
        return new(grid.X, grid.Y, grid.Z, origin, Vector3D.One * CellSize, Array.ConvertAll(known, t => float.IsNaN(t) ? (float)Temperature.Mean : t)) { IsWorld = true };
    }

    private readonly ConservedTotals initial;
    private readonly (Vector3D Momentum, Vector3D Angular) started;
    private readonly IMatter? soft;
    public double CellSize { get; }
    public long Cells => grid.Cells;
    /// <summary>今、計算している領域の大きさ。水が近づくと広がる。</summary>
    public Vector3D Size { get; private set; }
    /// <summary>計算が壊れて、値が有限でなくなったか、時間刻みが極端に短くなったか。</summary>
    public bool Failed { get; private set; }
    /// <summary>水が、固体の接触のほかから受けた、運動量と原点のまわりの角運動量。固体に渡した分も、水から見て外からの分に数える。</summary>
    public (Vector3D Momentum, Vector3D Angular) Outside
    {
        get
        {
            var (now, given, shoved) = (Totals(), bodies?.Given ?? default, solver.SoftGiven);
            return (now.Momentum - initial.Momentum + given.Momentum + shoved.Momentum - started.Momentum,
                now.AngularMomentum - initial.AngularMomentum + given.Angular + shoved.Angular - started.Angular);
        }
    }

    /// <summary>条件で、水が今は無い。</summary>
    public bool Absent { get; set; }
    private bool stale;

    /// <summary>剛体も一緒に time だけ進める。水が無い間は、剛体だけを進める。</summary>
    /// <summary>水の外の気体の圧力と外の圧力の差 [Pa]。引数はワールド座標。水面に働く。</summary>
    public Func<double>? AirBase
    {
        set => solver.AirBase = value;
    }

    /// <summary>ワールド座標の点の、気体の圧力と外の圧力の差。</summary>
    public Func<Vector3D, double>? Air
    {
        set => solver.Air = value is null ? null : p => value(origin + p);
    }

    /// <summary>水の入っている格子の中心と体積 [m³]、格子の幅 [m]。気体の体積を求めるのに使う。</summary>
    public (IReadOnlyList<(Vector3D At, double Volume)> Parts, double Size) Wetness()
    {
        var cells = solver.Temperatures();
        var parts = new List<(Vector3D, double)>();
        for (var i = 0; i < cells.Length; i++)
            if (cells[i].Mass > 0)
                parts.Add((origin + grid.Center(i), cells[i].Mass / density));
        return (parts, CellSize);
    }

    /// <summary>点が、半分より多く水の入った升の中にあるか。今の水の姿を写し取る。</summary>
    public Func<Vector3D, bool> Filled()
    {
        var half = density * CellSize * CellSize * CellSize / 2;
        var cells = solver.Temperatures();
        var full = new HashSet<(long, long, long)>();
        (long, long, long) Cell(Vector3D p)
        {
            var q = (p - origin - grid.Center(0)) * (1 / CellSize);
            return ((long)Math.Round(q.X), (long)Math.Round(q.Y), (long)Math.Round(q.Z));
        }
        for (var i = 0; i < cells.Length; i++)
            if (cells[i].Mass > half)
                full.Add(Cell(origin + grid.Center(i)));
        return p => full.Contains(Cell(p));
    }

    public void Run(double time)
    {
        if (Absent)
        {
            if (soft is null)
                solids?.Run(time);
            else
            {
                // 水が無い間は、押さない。
                soft.Press(solver.PressKey, (_, _) => Vector3D.Zero);
                soft.Advance(time);
            }
            (stale, felt) = (true, false);
            return;
        }
        if (stale)
            bodies?.Refresh();
        stale = false;
        var goal = solver.Time + time;
        for (var n = 0; goal - solver.Time > 1e-9 * time; n++)
        {
            if (n % CheckEvery == 0)
                Follow();
            // 残りを等しく分け、最後だけ極端に短い刻みになるのを避ける。
            var rest = goal - solver.Time;
            solver.RunUntil(solver.Time + rest / Math.Max(1, Math.Ceiling(rest / solver.TimeStep - 1e-6)));
            if (n > 2000 || !double.IsFinite(solver.TimeStep))
            {
                Failed = true;
                return;
            }
        }
        felt = false;
    }

    /// <summary>最後に Totals を呼んだ時の、水の最大の速さ。飛び散ったわずかな水は数えない。</summary>
    public double Fastest { get; private set; }

    public ConservedTotals Totals()
    {
        // 水の状態はステップでしか変わらず、1つの表示で何度も呼ばれる（保存量、表示、外から受けた分）。格子の読み戻しと合計は重いので、ステップごとに1回にする。
        if (totals is { } kept && kept.Step == solver.Steps)
            return kept.Sum;
        // 半分に満たない格子の水は、動きを正しく計算できないため（仕様07）、速さの目安に使わない。
        var enough = 0.5 * density * CellSize * CellSize * CellSize;
        Fastest = 0;
        var (mass, momentum, angular, kinetic, potential) = (0.0, Vector3D.Zero, Vector3D.Zero, 0.0, 0.0);
        foreach (var s in solver.Samples())
        {
            var p = origin + s.Position;
            mass += s.Mass;
            if (s.Mass > enough)
                Fastest = Math.Max(Fastest, s.Velocity.Length);
            momentum += s.Velocity * s.Mass;
            angular += Vector3D.Cross(p, s.Velocity) * s.Mass;
            kinetic += Vector3D.Dot(s.Velocity, s.Velocity) * s.Mass / 2;
            potential -= Vector3D.Dot(gravity, p) * s.Mass;
        }
        var sum = new ConservedTotals(mass, momentum, angular, kinetic, 0) { Potential = potential } + spilled;
        totals = (solver.Steps, sum);
        return sum;
    }

    private (long Step, ConservedTotals Sum)? totals;

    /// <summary>反復の上限に達し、目標まで解けなかった回数（圧力と粘性）。</summary>
    public long Unfinished => solver.Unfinished;
    public IReadOnlyList<string> Examine() => solver.ExaminePress();

    /// <summary>水が領域の面に近づいたかを調べる間隔（ステップ）と、近いとする格子の数。1ステップで水が進むのは半格子より短い。</summary>
    private const int CheckEvery = 4;
    /// <summary>1回に広げる格子の数の下限と、取り除く層の数。</summary>
    private const int Chunk = 8, Sink = 3;
    /// <summary>領域を広げてよい格子の数の、始めの目安に対する倍率と、上限。</summary>
    private const long Growth = 64, MostCells = 2_000_000;
    private ConservedTotals spilled;

    /// <summary>場面の外へ出た水の質量 [kg]。水の量には含めたままにする。</summary>
    public double Spilled => spilled.Mass;
    /// <summary>格子の数の上限に達して、領域を広げられなくなった。水は領域の端で止まる。</summary>
    public bool Capped { get; private set; }
    /// <summary>領域を広げた回数。格子の番号は、広げるたびに変わる。</summary>
    public int Widened { get; private set; }

    /// <summary>水が近づいた向きへ、領域を広げる。広げる限りに達した向きでは、水を場面の外に出たものとする。</summary>
    private void Follow()
    {
        var near = solver.Near();
        if (!near.Contains(true))
            return;
        int[] size = [grid.X, grid.Y, grid.Z];
        var more = new int[6];
        var sinking = new bool[6];
        double[] room =
        [
            origin.X - floor.X, ceiling.X - origin.X - Size.X, origin.Y - floor.Y, ceiling.Y - origin.Y - Size.Y,
            origin.Z - floor.Z, double.PositiveInfinity,
        ];
        for (var face = 0; face < 6; face++)
        {
            if (!near[face])
                continue;
            var left = (int)Math.Min(Math.Max(0, Math.Floor(room[face] / CellSize)), int.MaxValue / 2);
            if (double.IsPositiveInfinity(room[face]))
                left = int.MaxValue / 2;
            more[face] = Math.Min(left, Math.Max(Chunk, size[face / 2] / 4));
            sinking[face] = left == 0;
        }
        long Count(int[] add) => (long)(size[0] + add[0] + add[1]) * (size[1] + add[2] + add[3]) * (size[2] + add[4] + add[5]);
        if (Count(more) > most)
        {
            // 上限の近くでは、水が次に調べるまでに要る分だけ広げる。
            more = [.. more.Select(m => Math.Min(m, WaterSolver<float, Fp32>.Margins + 1))];
            if (Count(more) > most)
            {
                more = new int[6];
                Capped = true;
            }
        }
        if (sinking.Contains(true))
            Spill(sinking);
        if (more.All(m => m == 0))
            return;
        var larger = new FluidGrid(size[0] + more[0] + more[1], size[1] + more[2] + more[3], size[2] + more[4] + more[5], CellSize, FluidEdge.Wall, FluidEdge.Wall, FluidEdge.Wall);
        var shift = (more[0], more[2], more[4]);
        var corner = origin - new Vector3D(shift.Item1, shift.Item2, shift.Item3) * CellSize;
        var extent = new Vector3D(larger.X, larger.Y, larger.Z) * CellSize;
        var moved = surround?.Invoke(corner, extent, null, bodies);
        var old = solver;
        (grid, origin, Size, bodies) = (larger, corner, extent, moved);
        solver = old.Grown(larger, shift, moved, corner);
        old.Dispose();
        (totals, felt, Widened) = (null, false, Widened + 1);
    }

    private void Spill(bool[] faces)
    {
        foreach (var (position, speed, mass) in solver.Drain(faces, Sink))
        {
            var p = origin + position;
            spilled += new ConservedTotals(mass, speed * mass, Vector3D.Cross(p, speed) * mass, Vector3D.Dot(speed, speed) * mass / 2, 0) { Potential = -Vector3D.Dot(gravity, p) * mass };
            (totals, felt) = (null, false);
        }
    }

    public Surface? Surface()
    {
        var fill = solver.Fill();
        // 水のある範囲だけから作る。領域は水より大きいので、全体をたどるより速く、形は変わらない。
        var (low, high) = (new[] { grid.X, grid.Y, grid.Z }, new[] { -1, -1, -1 });
        for (int z = 0, i = 0; z < grid.Z; z++)
            for (var y = 0; y < grid.Y; y++)
                for (var x = 0; x < grid.X; x++, i++)
                    if (fill[i] > 0)
                    {
                        (low[0], low[1], low[2]) = (Math.Min(low[0], x), Math.Min(low[1], y), Math.Min(low[2], z));
                        (high[0], high[1], high[2]) = (Math.Max(high[0], x), Math.Max(high[1], y), Math.Max(high[2], z));
                    }
        if (high[0] < 0)
            return null;
        const int margin = 2;
        var (ax, ay, az) = (Math.Max(low[0] - margin, 0), Math.Max(low[1] - margin, 0), Math.Max(low[2] - margin, 0));
        var nx = Math.Min(high[0] + margin, grid.X - 1) - ax + 1;
        var ny = Math.Min(high[1] + margin, grid.Y - 1) - ay + 1;
        var nz = Math.Min(high[2] + margin, grid.Z - 1) - az + 1;
        var part = new double[nx * ny * nz];
        var room = solver.Room();
        var open = new double[part.Length];
        for (var z = 0; z < nz; z++)
            for (var y = 0; y < ny; y++)
            {
                Array.Copy(fill, ax + grid.X * (ay + y + grid.Y * (az + z)), part, nx * (y + ny * z), nx);
                Array.Copy(room, ax + grid.X * (ay + y + grid.Y * (az + z)), open, nx * (y + ny * z), nx);
            }
        // 重力が無ければ、固体の上に水は溜まらない。
        double[] pull = [gravity.X, gravity.Y, gravity.Z];
        var axis = Math.Abs(pull[0]) > Math.Abs(pull[2]) && Math.Abs(pull[0]) >= Math.Abs(pull[1]) ? 0 : Math.Abs(pull[1]) > Math.Abs(pull[2]) ? 1 : 2;
        FilmSupport? films = pull[axis] == 0 ? null : new(open, axis, pull[axis] < 0 ? 1 : -1);
        return WaterSurface.Of(part, nx, ny, nz, origin + new Vector3D(ax, ay, az) * CellSize, CellSize, films);
    }

    public void Dispose() => solver.Dispose();

    /// <summary>水と、水に触れうる動かない物体を含む領域。上は、水が跳ねる分だけ空ける。</summary>
    private static (Vector3D Low, Vector3D High) Domain(BodyShape shape, IReadOnlyList<(Vector3D Min, Vector3D Max, bool Fixed)> boxes)
    {
        var side = shape.Max - shape.Min;
        var reach = Math.Max(side.X, Math.Max(side.Y, side.Z));
        // 容器が無い時も、少し広がれるようにする。大きな床は、水の大きさの範囲だけを含める。
        var (low, high) = (shape.Min, shape.Max);
        // 下に何にも触れていない水は落ちるので、真下の動かない物の上面までを始めの領域に入れる。落ちた先で広がる分も含めて格子の幅を決められる。
        var below = boxes.Where(q => q.Fixed && q.Max.Z <= shape.Min.Z && q.Min.X < shape.Max.X && q.Max.X > shape.Min.X && q.Min.Y < shape.Max.Y && q.Max.Y > shape.Min.Y)
            .Select(q => q.Max.Z).DefaultIfEmpty(shape.Min.Z).Max();
        low = low with { Z = below };
        var (least, most) = (low - new Vector3D(1, 1, 1) * reach * 2, shape.Max + new Vector3D(1, 1, 1) * reach * 2);
        least = least with { X = shape.Min.X - 2 * reach, Y = shape.Min.Y - 2 * reach };
        for (var changed = true; changed;)
        {
            changed = false;
            foreach (var (min, max, still) in boxes)
            {
                var gap = 0.02 * reach;
                if (!still || min.X > high.X + gap || min.Y > high.Y + gap || min.Z > high.Z + gap || max.X < low.X - gap || max.Y < low.Y - gap || max.Z < low.Z - gap)
                    continue;
                var (a, b) = (Least(low, Most(min, least)), Most(high, Least(max, most)));
                changed |= a != low || b != high;
                (low, high) = (a, b);
            }
        }
        return (low, high with { Z = Math.Max(high.Z, shape.Max.Z + 0.25 * side.Z) });
    }

    private static (Vector3D Low, Vector3D High) Trim(Vector3D low, Vector3D high, double size, Func<Vector3D, bool> solid)
    {
        for (var face = 0; face < 6; face++)
        {
            var axis = face / 2;
            double Along(Vector3D v) => axis == 0 ? v.X : axis == 1 ? v.Y : v.Z;
            Vector3D Set(Vector3D v, double a) => axis == 0 ? v with { X = a } : axis == 1 ? v with { Y = a } : v with { Z = a };
            // 2層続けて固体だけなら、外側の1層を除く。
            while (Along(high) - Along(low) > 6 * size && Only(face % 2 == 0 ? Along(low) + 0.5 * size : Along(high) - 0.5 * size) && Only(face % 2 == 0 ? Along(low) + 1.5 * size : Along(high) - 1.5 * size))
                (low, high) = face % 2 == 0 ? (Set(low, Along(low) + size), high) : (low, Set(high, Along(high) - size));

            bool Only(double at)
            {
                var (a, b) = (Set(low, at), Set(high, at));
                int nx = Points(b.X - a.X), ny = Points(b.Y - a.Y), nz = Points(b.Z - a.Z);
                for (var k = 0; k < nx * ny * nz; k++)
                    if (!solid(a + new Vector3D((k % nx + 0.5) / nx * (b.X - a.X), (k / nx % ny + 0.5) / ny * (b.Y - a.Y), (k / (nx * ny) + 0.5) / nz * (b.Z - a.Z))))
                        return false;
                return true;
            }

            int Points(double length) => Math.Max(1, (int)Math.Ceiling(length / size));
        }
        return (low, high);
    }

    private static Vector3D Least(Vector3D a, Vector3D b) => new(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y), Math.Min(a.Z, b.Z));
    private static Vector3D Most(Vector3D a, Vector3D b) => new(Math.Max(a.X, b.X), Math.Max(a.Y, b.Y), Math.Max(a.Z, b.Z));
}
