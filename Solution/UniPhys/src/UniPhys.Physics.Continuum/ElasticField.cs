using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// 広い空間を動き回る弾性体を GPR で解く。格子は物体の周りだけに置き、物体とともに移す。
/// </summary>
/// <remarks>
/// すべての格子は、1つの大きな格子の一部を切り取ったものとする。格子の単位で移すので、移しても値は変わらない。
/// 近づいた物体は同じ領域で解き、離れたら分ける。
/// 回らずに飛ぶだけの、変形していない物体は、一様な移動（重力の下では放物線）が GPR の厳密な解なので、他の物体に近づくまで格子を使わない。
/// 他の物体の引力は、場所による違い（潮汐力）が物体を変形させたり回したりするまで、重心の動きにだけ加える。
/// 剛体は外のソルバが動かし、1ステップごとに位置と速度を受け取って、力積を返す。
/// </remarks>
public sealed partial class ElasticField : IElasticField
{
    /// <summary>物体から領域の端までの、作り直す時の幅と、作り直しを始める幅。格子の数で表す。</summary>
    private const int wide = 6, narrow = 3;
    /// <summary>同じ領域にまとめる距離と、分ける距離。</summary>
    private const int join = 4, part = 8;
    /// <summary>物体の位置を調べて領域を見直す間隔。1ステップに動くのは格子の 1/4 以下。</summary>
    private const int interval = 4;
    /// <summary>1ステップを分ける数の上限。これを超える速さでは、表面が1回に数格子も動き、触れたことを見落とす。</summary>
    private const int mostParts = 16;
    /// <summary>1回に、弾性波と物体が合わせて進む距離の上限（格子の数）。</summary>
    private const double finest = 0.33;
    /// <summary>潮汐力による変形（ひずみ）と、回って動いた距離（格子の数）。どちらかがこれを超えたら、離れていても格子で解く。</summary>
    private const double strained = 1e-3, twisted = 0.01;

    /// <summary>格子の単位で表した範囲。High は含まない。</summary>
    private readonly record struct Box((int X, int Y, int Z) Low, (int X, int Y, int Z) High)
    {
        public Box Union(Box b) => new((Math.Min(Low.X, b.Low.X), Math.Min(Low.Y, b.Low.Y), Math.Min(Low.Z, b.Low.Z)),
            (Math.Max(High.X, b.High.X), Math.Max(High.Y, b.High.Y), Math.Max(High.Z, b.High.Z)));
        public Box Grow(int n) => new((Low.X - n, Low.Y - n, Low.Z - n), (High.X + n, High.Y + n, High.Z + n));
        /// <summary>2つの範囲の間の、最も離れた軸での格子の数。</summary>
        public int Gap(Box b) => Math.Max(Between(Low.X, High.X, b.Low.X, b.High.X), Math.Max(Between(Low.Y, High.Y, b.Low.Y, b.High.Y), Between(Low.Z, High.Z, b.Low.Z, b.High.Z)));
        private static int Between(int low, int high, int otherLow, int otherHigh) => Math.Max(otherLow - high, low - otherHigh);
        public bool Holds(Box b) => Low.X <= b.Low.X && Low.Y <= b.Low.Y && Low.Z <= b.Low.Z && High.X >= b.High.X && High.Y >= b.High.Y && High.Z >= b.High.Z;
    }

    private sealed class Body(ContinuumBody shape, Coasting coasting, double mass, Vector3D center, Matrix inertia, double measured)
    {
        public ContinuumBody Shape { get; set; } = shape;
        /// <summary>時刻0の配置の点（ワールド座標）の温度 [K]。渡されていなければ null。</summary>
        public Func<Vector3D, double>? Temperature;
        /// <summary>格子を使わない間の動き。時刻 Born からのもので、Offset はその時の時刻0の位置からの移動。</summary>
        public Coasting Coasting { get; set; } = coasting;
        public double Born;
        public Vector3D Offset;
        /// <summary>最後に調べた時の重心の速度と、格子の上の範囲。</summary>
        public Vector3D Moving;
        public Box Cells;
        /// <summary>条件で向かわせる重心の位置と速度、決めた時刻。向かわせていなければ null。</summary>
        public (Vector3D Center, Vector3D Velocity, double Time)? Aim;
        public double Mass { get; } = mass;
        public Vector3D Start { get; } = center;
        /// <summary>重心のまわりの慣性モーメント [kg m²]。変形していない時の値。</summary>
        public Matrix Inertia { get; } = inertia;
        /// <summary>重心から見た、物体を囲む球の半径。</summary>
        public double Radius { get; } = Corners(shape).Max(p => (p - center).Length);
        /// <summary>触れうるかを調べる時の、物体を囲む球の半径。球では、球そのものの半径。</summary>
        public double Reach { get; } = shape.Exact is { Shape.Form.Kind: SolidKind.Sphere } ? (shape.Max.X - shape.Min.X) / 2 : Corners(shape).Max(p => (p - center).Length);
        /// <summary>Measure が返す角速度の、正しい角速度に対する比。表面の格子では、質量の中心が格子の中心より内側にあるため、1 より小さい。</summary>
        public double Measured { get; } = measured;
        /// <summary>最後に調べた時の向き、角速度、時刻。</summary>
        public QuaternionD Turn = QuaternionD.Identity;
        public Vector3D Angular;
        public long Seen;
        /// <summary>最後に調べた時の重心と、重心の位置を時刻で積分した値。重力が原点のまわりに与える回転の勢いを数えるため。</summary>
        public Vector3D Middle = center, Swept;
        /// <summary>今は無い物体は、外からの出入りを数えない。</summary>
        public bool Present = true;
        /// <summary>無くなった時刻。無い間は、状態を止めておく。</summary>
        public double Gone;
        /// <summary>あった間の長さ [s]。Swept と同じく、最後に調べた時まで。</summary>
        public double Fell;
        /// <summary>条件で向かわせる加速度を、最後に調べた時から今まで積分した値 [m/s]。</summary>
        public Vector3D Urged;
        /// <summary>時刻0の表面と、格子に入ってからの表面。</summary>
        public Surface? Outline;
        public SurfaceMotion? Motion;
        /// <summary>どこかが完全に切れたか。切れた後は、表面を、格子の中の質量のある所から作り直す。</summary>
        public bool Broken;
    }

    /// <summary>1つの領域と、その中の物体。Solver が null なら、物体は1つで、格子を使わずに動かしている。</summary>
    private sealed record Region(int[] Members, Box Area, GprSolver<float, Fp32>? Solver);

    private readonly Accelerator accelerator;
    private readonly ContinuumUnits units;
    private readonly double courant;
    private readonly Vector3D gravity;
    private readonly IObstacles? obstacles;
    private readonly MutualPull pull;
    /// <summary>時間刻みを決めた時に見込んだ、最も速い点の速さと、今の速さ。弾性波の速さを1とする。</summary>
    private readonly double expected;
    private double fastest;
    private double heat;
    private List<(int Body, int Rigid, int Soft, Vector3D Point, double Heat)> warmed = [];
    private readonly Body[] bodies;
    private List<Region> regions;

    /// <param name="cellSize">格子の幅 [m]。すべての物体で共通。</param>
    /// <param name="spins">物体ごとに、初めから回っているか。</param>
    /// <param name="outlines">描画のための、物体ごとの時刻0の表面。無ければ表面を求めない。</param>
    /// <param name="gravity">一様な重力加速度 [m/s²]。</param>
    /// <param name="obstacles">触れる相手の剛体。</param>
    public ElasticField(Accelerator accelerator, IReadOnlyList<ContinuumBody> bodies, IReadOnlyList<bool> spins, double cellSize, IReadOnlyList<Surface>? outlines = null,
        Vector3D gravity = default, IObstacles? obstacles = null)
    {
        (this.accelerator, this.gravity, this.obstacles) = (accelerator, gravity, obstacles);
        pull = new(obstacles, gravity);
        units = new(cellSize, bodies.Max(b => b.Material.LongitudinalSpeed * (b.Material.Softening?.Fastest ?? 1)), bodies.Max(b => b.Material.Density));
        // 物体の移動の分だけ、弾性波だけの時より刻みを短くする。
        expected = fastest = Math.Max(bodies.Max(b => Corners(b).Max(p => b.Velocity(p).Length)) / units.Speed, Rushing());
        courant = Math.Min(finest / (1 + expected), (obstacles?.LongestStep ?? double.PositiveInfinity) / units.Time);
        TimeStep = courant * units.Time;
        this.bodies = [.. bodies.Select(b =>
        {
            var area = Cover(b);
            var cells = Fill(b, area);
            var m = Measure(cells, 0, area);
            // 角速度 1 で回したら、いくつと測れるか。
            var axis = Vector3D.One * (1 / Math.Sqrt(3) / units.Time);
            var probe = Measure(Fill(new ContinuumBody(b.Material, b.Contains, b.Min, b.Max, p => Vector3D.Cross(axis, p - m.Center)), area), 0, area);
            var measured = Vector3D.Dot(probe.Angular, axis) / Vector3D.Dot(axis, axis);
            return new Body(b, new(b.Velocity(m.Center), gravity), m.Totals.Mass, m.Center, m.Inertia, measured);
        })];
        for (var i = 0; i < outlines?.Count; i++)
            this.bodies[i].Outline = outlines[i];
        regions = [.. Enumerable.Range(0, bodies.Count).Select(i => new Region([i], default, null))];
        for (var i = 0; i < bodies.Count; i++)
            if (spins[i])
                regions[i] = Build([i], []);
        foreach (var r in regions.Where(r => r.Solver is not null))
            foreach (var (i, m) in Observe(r))
                this.bodies[i].Angular = m.Angular;
        Arrange();
    }

    public LocalizedText Method { get; } = new("GPR のニュートン極限（光速 → ∞）", "Newtonian limit of GPR (speed of light → ∞)");
    public double TimeStep { get; }
    public double CellSize => units.Length;
    public long Steps { get; private set; }
    /// <summary>物体を解いている格子の数。</summary>
    public long Cells => regions.Sum(r => r.Solver is null ? 0L : Count(r.Area) * r.Members.Length);
    public long Particles => 0;
    /// <summary>計算が壊れて、値が有限でなくなったか。</summary>
    public bool Failed { get; private set; }
    /// <summary>状態を壊す前に止めた。今の状態はまだ正しく読める。</summary>
    public bool Rushed { get; private set; }
    public bool Crushed { get; private set; }

    public void Dispose()
    {
        foreach (var r in regions)
            r.Solver?.Dispose();
    }

    /// <summary>1ステップ進むたびに呼ぶ。引数は進んだ時間。表面の動きに合わせて、まわりの力を求め直すのに使う。</summary>
    public Action<double>? Stepped { get; set; }

    public void Step()
    {
        Advance();
        if (!Failed)
            Stepped?.Invoke(TimeStep);
    }

    private void Advance()
    {
        // 落ちて速くなった物体があれば、1ステップを分けて、1回に動く距離を初めと同じに抑える。
        fastest = Math.Max(fastest, Rushing());
        var solving = regions.Any(r => r.Solver is not null && !Idle(r));
        var parts = solving ? (int)Math.Ceiling(courant * (1 + fastest) / finest / 1.1) : 1;
        // 格子を使わない間は、離れた物体に近づいたことを見落とさない範囲で、弾性波を待たずに進める。
        var hasty = !solving && courant * fastest > finest;
        if (parts > mostParts || hasty && courant * fastest > join / 2 && bodies.Length + (obstacles?.Forms.Count ?? 0) > 1)
        {
            Failed = Rushed = true;
            return;
        }
        Blow(TimeStep);
        if (pull.Active)
            foreach (var i in regions.Where(r => r.Solver is null && !Idle(r)).Select(r => r.Members[0]))
                bodies[i].Coasting.Step(pull.Acceleration(i), Turning(bodies[i], pull.Moment(i)), TimeStep);
        for (var i = 0; i < parts; i++)
        {
            foreach (var r in regions.Where(r => r.Solver is not null && !Idle(r)))
            {
                if (pull.Active || steered)
                    r.Solver!.Pull([.. r.Members.Select(k => Field(k, Origin(r.Area), TimeStep / parts))]);
                r.Solver!.Step(1, 1.0 / parts);
            }
            pull.Advance(TimeStep / parts);
        }
        Steps++;
        if (parts > 1 || hasty || Steps % interval == 0)
            Arrange(parts > 1 || hasty);
    }

    /// <summary>向かわせる速さを決める時間 [s]。</summary>
    private const double response = 0.02;
    /// <summary>一度でも物体を向かわせたか。</summary>
    private bool steered;

    public void Steer(int body, Vector3D center, Vector3D velocity)
    {
        var b = bodies[body];
        // 格子を使っていない物体は、変形していないので、そのまま置ける。遠くへは、変形を保って運べないので置き直す。
        var region = regions.Find(r => r.Members.Contains(body))!;
        if (region.Solver is null || (center - Now(b)).Length > 2 * units.Length)
        {
            Put(body, center, velocity);
            return;
        }
        b.Aim = (center, velocity, Time);
        steered = true;
    }

    /// <summary>最後に調べた値から延ばした、今の重心。</summary>
    private Vector3D Now(Body b) => b.Middle + b.Moving * ((Steps - b.Seen) * TimeStep);

    private PullField<float> Field(int k, Vector3D origin, double time)
    {
        var b = bodies[k];
        var field = pull.Field<float, Fp32>(k, b.Shape.Material, units, origin, time);
        if (b.Aim is not { } aim)
            return field;
        var to = aim.Center + aim.Velocity * (Time - aim.Time);
        var a = ((aim.Velocity - b.Moving) * (2 * response) + (to - Now(b))) * (1 / (response * response)) - gravity;
        b.Urged += a * time;
        var scaled = a * (units.Time / units.Speed);
        return field with { Uniform = field.Uniform + new Vec3<float>((float)scaled.X, (float)scaled.Y, (float)scaled.Z) };
    }

    public void Put(int body, Vector3D center, Vector3D velocity)
    {
        var b = bodies[body];
        var at = regions.FindIndex(r => r.Members.Contains(body));
        var old = regions[at];
        var before = b.Present ? State(body) : default;
        // 置き直す前までの出入りを、閉じる。
        Follow(b, old.Solver is null ? b.Start + Shift(b) : Now(b));
        if (old.Solver is not null)
        {
            // 同じ領域のほかの物体は、状態を写した領域に移す。
            int[] rest = [.. old.Members.Where(i => i != body)];
            if (rest.Length > 0)
                regions.Insert(at + 1, Build(rest, [.. bodies.Select(x => x.Cells)]));
            heat += old.Solver.Heat;
            old.Solver.Dispose();
        }
        regions[at] = new([body], default, null);
        (b.Offset, b.Born, b.Gone, b.Aim) = (center - b.Start, Time, Time, null);
        b.Coasting = new(velocity, gravity);
        b.Shape = b.Shape with { Velocity = _ => velocity };
        (b.Turn, b.Angular, b.Seen) = (QuaternionD.Identity, Vector3D.Zero, Steps);
        (b.Middle, b.Moving, b.Motion) = (center, velocity, null);
        if (b.Present)
            driven += State(body) - before;
    }

    private ConservedTotals driven;

    /// <summary>物体1つの、今の保存量。</summary>
    private ConservedTotals State(int body)
    {
        if (regions.Find(r => r.Members.Contains(body))!.Solver is not null)
            return Look()[body].Totals;
        var b = bodies[body];
        var (center, v, turning) = (b.Start + Shift(b), Speed(b), b.Coasting.Spin);
        var spin = b.Inertia * turning;
        return new(b.Mass, v * b.Mass, Vector3D.Cross(center, v) * b.Mass + spin, (Vector3D.Dot(v, v) * b.Mass + Vector3D.Dot(turning, spin)) / 2, 0) { Potential = -b.Mass * Vector3D.Dot(gravity, center) };
    }

    /// <remarks>無い間は、何にも触れず、引き合わず、状態を止めておく。現れる時は、止めた時の位置、速さ、回転、変形から続ける。</remarks>
    public void SetPresent(int body, bool present)
    {
        var b = bodies[body];
        if (b.Present == present)
            return;
        Follow(b, Now(b));
        b.Seen = Steps;
        b.Present = present;
        if (present)
        {
            // 格子を使わない動きの時計は、無かった分だけ進めない。
            b.Born += Time - b.Gone;
            return;
        }
        b.Gone = Time;
        // ほかの物体と同じ領域にあれば、分けて、状態を写す。
        var at = regions.FindIndex(r => r.Members.Contains(body));
        var old = regions[at];
        if (old.Members.Length == 1)
            return;
        var boxes = bodies.Select(x => x.Cells).ToArray();
        heat += old.Solver!.Heat;
        regions[at] = Build([body], boxes);
        regions.Insert(at + 1, Build([.. old.Members.Where(i => i != body)], boxes, old));
        old.Solver.Dispose();
    }

    /// <summary>領域の物体が、今はすべて無いか。</summary>
    private bool Idle(Region r) => r.Members.All(i => !bodies[i].Present);

    public ConservedTotals Driven
    {
        get
        {
            if (!steered)
                return driven;
            var sum = driven;
            var states = Look();
            for (var i = 0; i < bodies.Length; i++)
                sum += Urge(bodies[i], states[i].Center);
            return sum;
        }
    }

    /// <summary>向かわせる加速度が、最後に調べた時から今（重心は center）までに、物体に与えた量。</summary>
    private ConservedTotals Urge(Body b, Vector3D center)
    {
        var period = (Steps - b.Seen) * TimeStep;
        if (!b.Present || !(period > 0) || b.Urged == Vector3D.Zero)
            return default;
        var momentum = b.Urged * b.Mass;
        return new(0, momentum, Vector3D.Cross((b.Middle + center) * 0.5, momentum), Vector3D.Dot(momentum, center - b.Middle) / period, 0);
    }

    public Vector3D Velocity(int body) => bodies[body].Moving;

    public bool KeepsHeat { get; set; }

    public IReadOnlyList<(int Body, int Rigid, int Soft, Vector3D Point, double Heat)> TakeHeat()
    {
        var taken = warmed;
        warmed = [];
        return taken;
    }

    public (Vector3D Center, QuaternionD Turn) Place(int body) => (bodies[body].Middle, bodies[body].Turn);

    public void Warm(int body, Func<Vector3D, double> temperature)
    {
        if (bodies[body].Shape.Material.Softening is null)
            return;
        bodies[body].Temperature = temperature;
        var region = regions.Find(r => r.Members.Contains(body))!;
        if (region.Solver is not { } solver)
            return;
        var states = solver.Read();
        Warm(body, region, states);
        solver.Write(states);
    }

    /// <summary>領域の状態のうち、物体 body の分に、温度の倍率を書く。格子の点は、物体の重心と向きで時刻0の配置へ戻して温度を読む。</summary>
    private void Warm(int body, Region region, GprState<float>[] states) => Warm(body, region.Members, region.Area, states);

    private void Warm(int body, int[] members, Box area, GprState<float>[] states)
    {
        var b = bodies[body];
        if (b.Temperature is not { } temperature || b.Shape.Material.Softening is not { } softening)
            return;
        var (nx, ny, nz) = Size(area);
        var n = nx * ny * nz;
        var (from, origin, back) = (Array.IndexOf(members, body) * n, Origin(area), b.Turn.Conjugate());
        for (var i = 0; i < n; i++)
        {
            ref var state = ref states[from + i];
            if (!(state.Mass > 0))
                continue;
            var point = origin + new Vector3D(i % nx + 0.5, i / nx % ny + 0.5, i / (nx * ny) + 0.5) * units.Length;
            var (stiffness, strength) = softening.At(temperature(b.Start + back.Rotate(point - b.Middle)));
            (state.Stiff, state.Weak) = (state.Mass * (float)(stiffness - 1), state.Mass * (float)(strength - 1));
        }
    }

    public double Heat => heat + regions.Sum(r => r.Solver?.Heat ?? 0);

    public (Vector3D Momentum, Vector3D Angular) Outside
    {
        get
        {
            if (gravity == Vector3D.Zero)
                return default;
            var (momentum, angular) = (Vector3D.Zero, Vector3D.Zero);
            var states = Look();
            for (var i = 0; i < bodies.Length; i++)
            {
                var b = bodies[i];
                var period = b.Present ? (Steps - b.Seen) * TimeStep : 0;
                var swept = b.Swept + (b.Middle + states[i].Center) * (period / 2);
                momentum += gravity * (b.Mass * (b.Fell + period));
                angular += Vector3D.Cross(swept, gravity) * b.Mass;
            }
            return (momentum, angular);
        }
    }

    /// <summary>最も速い剛体の表面の速さ。弾性波の速さを1とする。</summary>
    private double Rushing() => obstacles is null ? 0 : Enumerable.Range(0, obstacles.Forms.Count).Where(obstacles.Present).Select(i =>
    {
        var s = obstacles.State(i);
        return s.Velocity.Length + s.Angular.Length * obstacles.Forms[i].Radius;
    }).DefaultIfEmpty(0).Max() / units.Speed;

    public (double Energy, double Depth) Attraction { get; private set; }

    /// <summary>モーメントが与える角加速度。</summary>
    private static Vector3D Turning(Body b, Vector3D moment) => b.Inertia.Inverse() * moment;

    /// <summary>物体ごとの、今の状態。</summary>
    public ElasticBodyState[] Look()
    {
        var sources = new Attractor[bodies.Length];
        var result = new ElasticBodyState[bodies.Length];
        foreach (var r in regions)
        {
            if (r.Solver is null)
            {
                var b = bodies[r.Members[0]];
                var (center, v, turning) = (b.Start + Shift(b), Speed(b), b.Coasting.Spin);
                var spin = b.Inertia * turning;
                sources[r.Members[0]] = Source(b, center, v);
                if (!b.Present)
                    sources[r.Members[0]] = sources[r.Members[0]] with { Mass = 0 };
                result[r.Members[0]] = new(center, b.Turn, turning,
                    new(b.Mass, v * b.Mass, Vector3D.Cross(center, v) * b.Mass + spin, (Vector3D.Dot(v, v) * b.Mass + Vector3D.Dot(turning, spin)) / 2, 0) { Potential = -b.Mass * Vector3D.Dot(gravity, center) }) { Inertia = b.Inertia };
                continue;
            }
            var cells = r.Solver.Read();
            foreach (var (i, m) in Observe(r, cells))
            {
                sources[i] = Source(m, bodies[i]);
                if (!bodies[i].Present)
                    sources[i] = sources[i] with { Mass = 0 };
                result[i] = new(m.Center, Turned(bodies[i], m.Angular), m.Angular, m.Totals with { Potential = -m.Totals.Mass * Vector3D.Dot(gravity, m.Center) }) { Surface = bodies[i].Broken ? Pieces(r, cells, i) : bodies[i].Motion?.At(Steps * courant), Inertia = m.Inertia };
            }
        }
        Attraction = MutualPull.Look(sources, obstacles);
        return result;
    }

    /// <summary>割れた物体の表面。格子ごとの質量が、材料で満たした時の半分になる所を面とする。</summary>
    private Surface? Pieces(Region r, GprState<float>[] cells, int body)
    {
        var (nx, ny, nz) = Size(r.Area);
        var n = (int)Count(r.Area);
        var first = Array.IndexOf(r.Members, body) * n;
        var full = bodies[body].Shape.Material.Density / units.Density;
        var fill = new double[n];
        for (var c = 0; c < n; c++)
            fill[c] = Math.Min(1, cells[first + c].Mass / full);
        return WaterSurface.Of(fill, nx, ny, nz, Origin(r.Area), units.Length);
    }

    private double Time => Steps * TimeStep;
    /// <summary>格子を使わずに動かしている物体の、時刻0からの移動と、今の速度。</summary>
    private Vector3D Shift(Body b) => b.Offset + b.Coasting.Shift(Clock(b));
    private Vector3D Speed(Body b) => b.Coasting.Speed(Clock(b));
    private double Clock(Body b) => (b.Present ? Time : b.Gone) - b.Born;

    private static Attractor Source(Body b, Vector3D center, Vector3D velocity) => new(0, b.Mass, center, velocity, b.Inertia, b.Radius) { Turn = b.Turn, Angular = b.Coasting.Spin };
    private static Attractor Source(Measured m, Body b) => new(0, m.Totals.Mass, m.Center, m.Totals.Momentum * (1 / m.Totals.Mass), m.Inertia, b.Radius) { Turn = b.Turn, Angular = m.Angular };

    /// <summary>領域の座標の原点。</summary>
    private Vector3D Origin(Box area) => new Vector3D(area.Low.X, area.Low.Y, area.Low.Z) * units.Length;

    private static IEnumerable<Vector3D> Corners(ContinuumBody b) =>
        Enumerable.Range(0, 8).Select(i => new Vector3D((i & 1) == 0 ? b.Min.X : b.Max.X, (i & 2) == 0 ? b.Min.Y : b.Max.Y, (i & 4) == 0 ? b.Min.Z : b.Max.Z));

    private static (int X, int Y, int Z) Size(Box b) => (b.High.X - b.Low.X, b.High.Y - b.Low.Y, b.High.Z - b.Low.Z);
    private static long Count(Box b) => (long)(b.High.X - b.Low.X) * (b.High.Y - b.Low.Y) * (b.High.Z - b.Low.Z);
    private ContinuumGrid GridOf(Box b) => new(b.High.X - b.Low.X, b.High.Y - b.Low.Y, b.High.Z - b.Low.Z, units.Length);

    private Vector3D At(Box area, int cell)
    {
        var (nx, ny, _) = Size(area);
        return new Vector3D(area.Low.X + cell % nx + 0.5, area.Low.Y + cell / nx % ny + 0.5, area.Low.Z + cell / (nx * ny) + 0.5) * units.Length;
    }

    /// <summary>物体を囲む範囲。</summary>
    private Box Cover(ContinuumBody b)
    {
        int Low(double v) => (int)Math.Floor(v / units.Length);
        int High(double v) => (int)Math.Ceiling(v / units.Length);
        return new((Low(b.Min.X), Low(b.Min.Y), Low(b.Min.Z)), (High(b.Max.X), High(b.Max.Y), High(b.Max.Z)));
    }

    /// <summary>格子を使わずに動かしている物体の、今の形。</summary>
    private ContinuumBody Moved(Body b)
    {
        var (shift, gained, spin) = (Shift(b), b.Coasting.Gained(Clock(b)), b.Coasting.Spin);
        var center = b.Start + shift;
        return b.Shape with
        {
            Contains = p => b.Shape.Contains(p - shift), Min = b.Shape.Min + shift, Max = b.Shape.Max + shift,
            Velocity = p => b.Shape.Velocity(p - shift) + gained + Vector3D.Cross(spin, p - center),
        };
    }

    private readonly record struct Measured(Vector3D Center, Vector3D Angular, ConservedTotals Totals, Box Box, Matrix Inertia, double Fastest);

    private IEnumerable<(int Body, Measured Values)> Observe(Region r) => Observe(r, r.Solver!.Read());

    private IEnumerable<(int Body, Measured Values)> Observe(Region r, GprState<float>[] cells)
    {
        var n = (int)Count(r.Area);
        for (var k = 0; k < r.Members.Length; k++)
        {
            var m = Measure(cells, k * n, r.Area);
            // 桁違いに飛んだ値も、間もなく有限でなくなる。
            if (!double.IsFinite(m.Totals.Energy) || !m.Center.IsFinite)
                Failed = true;
            yield return (r.Members[k], m with { Angular = m.Angular * (1 / bodies[r.Members[k]].Measured) });
        }
    }

    /// <summary>cells の first から始まる1物体分の、重心、角速度、保存量、範囲。</summary>
    private Measured Measure(GprState<float>[] cells, int first, Box area)
    {
        var (nx, ny, nz) = Size(area);
        var (mass, middle, momentum, spin, kinetic, energy) = (0.0, Vector3D.Zero, Vector3D.Zero, Vector3D.Zero, 0.0, 0.0);
        var inertia = new Matrix();
        var most = 0.0;
        var (low, high) = ((X: int.MaxValue, Y: int.MaxValue, Z: int.MaxValue), (X: int.MinValue, Y: int.MinValue, Z: int.MinValue));
        // 桁落ちを避けるため、領域の中の座標で足し、最後にワールド座標へ直す。
        for (var k = 0; k < nz; k++)
        for (var j = 0; j < ny; j++)
        for (var i = 0; i < nx; i++)
        {
            ref var q = ref cells[first + (k * ny + j) * nx + i];
            if (q.Mass == 0)
                continue;
            var p = new Vector3D(i + 0.5, j + 0.5, k + 0.5);
            var v = new Vector3D(q.Momentum.X, q.Momentum.Y, q.Momentum.Z);
            mass += q.Mass;
            middle += p * q.Mass;
            momentum += v;
            spin += Vector3D.Cross(p, v);
            kinetic += Vector3D.Dot(v, v) / (2 * q.Mass);
            most = Math.Max(most, Vector3D.Dot(v, v) / ((double)q.Mass * q.Mass));
            energy += q.Energy;
            inertia += Matrix.Inertia(p, q.Mass, q.Mass / 6);
            low = (Math.Min(low.X, i), Math.Min(low.Y, j), Math.Min(low.Z, k));
            high = (Math.Max(high.X, i + 1), Math.Max(high.Y, j + 1), Math.Max(high.Z, k + 1));
        }
        middle *= 1 / mass;
        var own = inertia + Matrix.Inertia(middle, -mass, 0);
        spin -= Vector3D.Cross(middle, momentum);
        // 格子の中の回転による角運動量は状態に無いので、ここでは慣性からもその分を除く。
        var turning = (own + new Matrix(-mass / 6, -mass / 6, -mass / 6, 0, 0, 0)).Inverse() * spin;
        var (length, speed) = (units.Length, units.Speed);
        var center = (new Vector3D(area.Low.X, area.Low.Y, area.Low.Z) + middle) * length;
        var p1 = momentum * (units.Mass * speed);
        var totals = new ConservedTotals(mass * units.Mass, p1, Vector3D.Cross(center, p1) + spin * (units.Mass * speed * length),
            kinetic * units.Mass * speed * speed, (energy - kinetic) * units.Mass * speed * speed);
        var box = new Box((area.Low.X + low.X, area.Low.Y + low.Y, area.Low.Z + low.Z), (area.Low.X + high.X, area.Low.Y + high.Y, area.Low.Z + high.Z));
        return new(center, turning * (speed / length), totals, box, own * (units.Mass * length * length), Math.Sqrt(most));
    }

    /// <summary>前に調べた時から今までの、平均の角速度で回した向き。</summary>
    private QuaternionD Turned(Body b, Vector3D angular)
    {
        var turn = (b.Angular + angular) * ((Steps - b.Seen) * TimeStep / 2);
        var angle = turn.Length;
        return angle < 1e-300 ? b.Turn : (QuaternionD.FromAxisAngle(turn, angle) * b.Turn).Normalized();
    }

    /// <summary>物体の位置を調べ、必要なら領域を作り直す。</summary>
    /// <param name="split">1ステップを分けている間は、毎回調べる。</param>
    private void Arrange(bool split = false)
    {
        var boxes = new Box[bodies.Length];
        var sources = new Attractor[bodies.Length];
        var squeezed = new ConservedTotals?[bodies.Length];
        fastest = 0;
        foreach (var r in regions)
        {
            if (Idle(r))
            {
                // 無い物体は調べない。引力の相手にならないように、質量を 0 とする。
                foreach (var i in r.Members)
                    (bodies[i].Seen, boxes[i], sources[i]) = (Steps, bodies[i].Cells, Source(bodies[i], bodies[i].Middle, Vector3D.Zero) with { Mass = 0 });
                continue;
            }
            if (r.Solver is null)
            {
                var free = bodies[r.Members[0]];
                boxes[r.Members[0]] = Cover(Moved(free));
                fastest = Math.Max(fastest, Speed(free).Length / units.Speed);
                Follow(free, free.Start + Shift(free));
                (free.Angular, free.Seen, free.Moving) = (free.Coasting.Spin, Steps, Speed(free));
                sources[r.Members[0]] = Source(free, free.Middle, Speed(free));
                continue;
            }
            if (KeepsHeat)
                foreach (var (k, other, point, released) in r.Solver.TakeRubs())
                    warmed.Add((r.Members[k], Math.Max(-1, other), other < 0 ? r.Members[-1 - other] : -1, point + Origin(r.Area), released));
            if (r.Solver.Yields)
                foreach (var (k, point, released) in r.Solver.TakeReleased())
                    if (KeepsHeat)
                        warmed.Add((r.Members[k], -1, r.Members[k], point + Origin(r.Area), released));
            var cells = r.Solver.Read();
            foreach (var (i, m) in Observe(r, cells))
            {
                bodies[i].Turn = Turned(bodies[i], m.Angular);
                fastest = Math.Max(fastest, m.Fastest);
                Follow(bodies[i], m.Center);
                (bodies[i].Angular, bodies[i].Seen, boxes[i]) = (m.Angular, Steps, m.Box);
                (bodies[i].Moving, bodies[i].Cells) = (m.Totals.Momentum * (1 / m.Totals.Mass), m.Box);
                (sources[i], squeezed[i]) = (Source(m, bodies[i]), m.Totals);
                var n = (int)Count(r.Area);
                var member = Array.IndexOf(r.Members, i);
                if (!bodies[i].Broken && bodies[i].Shape.Material.Fracture is not null)
                    for (var c = member * n; c < (member + 1) * n && !bodies[i].Broken; c++)
                        bodies[i].Broken = r.Solver.Severed(member, cells[c]);
                if (!bodies[i].Broken)
                    bodies[i].Motion?.Advance(new BodyCells(cells, member * n, r.Area.Low, Size(r.Area)).At, Steps * courant);
            }
        }
        if (Failed)
            return;
        pull.Update(sources, TimeStep * (split ? 1 : interval));
        Crushed |= squeezed.Index().Any(s => s.Item is { } now && pull.Crushed(s.Index, bodies[s.Index].Shape.Material, now));
        var home = new int[bodies.Length];
        for (var r = 0; r < regions.Count; r++)
            foreach (var i in regions[r].Members)
                home[i] = r;
        // 近い物体どうしをまとめる。境目で作り直しを繰り返さないよう、すでに同じ領域にある物体は、より離れるまで分けない。
        var group = Enumerable.Range(0, bodies.Length).ToArray();
        for (var a = 0; a < bodies.Length; a++)
        for (var b = a + 1; b < bodies.Length; b++)
            if (group[a] != group[b] && bodies[a].Present && bodies[b].Present && (regions[home[a]].Solver is null && regions[home[b]].Solver is null ? Touching(a, b) : boxes[a].Gap(boxes[b]) < (home[a] == home[b] ? part : join)))
            {
                var (from, to) = (group[b], group[a]);
                for (var i = 0; i < group.Length; i++)
                    if (group[i] == from)
                        group[i] = to;
            }
        var next = new List<Region>();
        foreach (var members in Enumerable.Range(0, bodies.Length).GroupBy(i => group[i]).Select(g => g.ToArray()))
        {
            var old = regions[home[members[0]]];
            var same = old.Members.SequenceEqual(members);
            var fits = !bodies[members[0]].Present || (old.Solver is null ? !wetted && members.Length == 1 && !Beside(members[0], sources[members[0]]) && !Bent(members[0]) : old.Area.Holds(members.Select(i => boxes[i]).Aggregate((a, b) => a.Union(b)).Grow(narrow)));
            next.Add(same && fits ? old : Build(members, boxes));
        }
        foreach (var r in regions.Except(next))
        {
            heat += r.Solver?.Heat ?? 0;
            r.Solver?.Dispose();
        }
        regions = next;
    }

    /// <summary>重心の位置の積分を、今の重心まで進める。</summary>
    private void Follow(Body b, Vector3D center)
    {
        var period = (Steps - b.Seen) * TimeStep;
        driven += Urge(b, center);
        b.Urged = Vector3D.Zero;
        if (b.Present)
        {
            b.Swept += (b.Middle + center) * (period / 2);
            b.Fell += period;
        }
        b.Middle = center;
    }

    /// <summary>潮汐力による変形か回転を、無視できなくなったか。</summary>
    private bool Bent(int index)
    {
        var b = bodies[index];
        return pull.Active && pull.Strain(index, b.Shape.Material) > strained || b.Coasting.Twist.Length * b.Radius > twisted * units.Length;
    }

    /// <summary>次に調べるまでに縮まりうる距離 [m]。余裕を2倍とり、引力と丸めの分を加える。</summary>
    private double Closing(double speed) => (2 * speed + gravity.Length * interval * TimeStep) * interval * TimeStep + 0.01 * units.Length;

    /// <summary>格子を使わずに動かしている2つの物体が、次に調べるまでに触れうるか。</summary>
    /// <remarks>
    /// 触れるまでの動きは格子が無くても厳密に解けるので、触れる直前まで格子を使わない。ゆっくり近づく物体では、格子1つ分のすき間を詰めるのにも、
    /// 弾性波の刻みで何百万ステップもかかる。すき間は、物体を囲む球と直方体の、離れている方で見積もる。
    /// </remarks>
    private bool Touching(int a, int b)
    {
        var (x, y) = (bodies[a], bodies[b]);
        var (p, q) = (Shift(x), Shift(y));
        double Between(double low, double high, double otherLow, double otherHigh) => Math.Max(otherLow - high, low - otherHigh);
        var (min, max, low, high) = (x.Shape.Min + p, x.Shape.Max + p, y.Shape.Min + q, y.Shape.Max + q);
        var gap = Math.Max((x.Middle - y.Middle).Length - x.Reach - y.Reach,
            Math.Max(Between(min.X, max.X, low.X, high.X), Math.Max(Between(min.Y, max.Y, low.Y, high.Y), Between(min.Z, max.Z, low.Z, high.Z))));
        return gap < Closing((Speed(x) - Speed(y)).Length);
    }

    /// <summary>剛体が、次に調べるまでに触れうる所にあるか。</summary>
    private bool Beside(int body, in Attractor now)
    {
        for (var i = 0; i < obstacles?.Forms.Count; i++)
        {
            if (!obstacles.Present(i))
                continue;
            var (form, state) = (obstacles.Forms[i], obstacles.State(i));
            // 式で表した形は表面まで、他は囲む球までの距離を使う。
            if (form.Distance(state.Pose.Inverse().Transform(now.Center)) - bodies[body].Reach < Closing((state.Velocity - now.Velocity).Length + state.Angular.Length * form.Radius))
                return true;
        }
        return false;
    }

    /// <summary>物体を、今の領域の状態を写した新しい領域に入れる。boxes は今の範囲で、格子を使っていない物体だけなら空でよい。</summary>
    private Region Build(int[] members, Box[] boxes, Region? only = null)
    {
        var area = members.Select(i => boxes.Length > 0 ? boxes[i] : Cover(Moved(bodies[i]))).Aggregate((a, b) => a.Union(b)).Grow(wide);
        var (nx, ny, nz) = Size(area);
        var n = checked((int)Count(area));
        var states = new GprState<float>[checked(n * members.Length)];
        foreach (var source in only is null ? regions.Where(r => r.Members.Any(members.Contains)) : [only])
        {
            var cells = source.Solver?.Read();
            var (ox, oy, oz) = Size(source.Area);
            foreach (var i in source.Members.Where(members.Contains))
            {
                var to = Array.IndexOf(members, i) * n;
                if (cells is null)
                {
                    Place(bodies[i], area, states.AsSpan(to, n));
                    bodies[i].Seen = Steps;
                    if (bodies[i].Outline is { } outline)
                        bodies[i].Motion = new(outline, bodies[i].Shape, Shift(bodies[i]), units, Steps * courant);
                    continue;
                }
                var from = Array.IndexOf(source.Members, i) * ox * oy * oz;
                var (dx, dy, dz) = (source.Area.Low.X - area.Low.X, source.Area.Low.Y - area.Low.Y, source.Area.Low.Z - area.Low.Z);
                for (var z = Math.Max(0, -dz); z < Math.Min(oz, nz - dz); z++)
                for (var y = Math.Max(0, -dy); y < Math.Min(oy, ny - dy); y++)
                {
                    var (x, end) = (Math.Max(0, -dx), Math.Min(ox, nx - dx));
                    cells.AsSpan(from + (z * oy + y) * ox + x, end - x).CopyTo(states.AsSpan(to + ((z + dz) * ny + y + dy) * nx + x + dx));
                }
            }
        }
        foreach (var i in members)
            Warm(i, members, area, states);
        var origin = Origin(area);
        var built = new Region(members, area, new(accelerator, GridOf(area), [.. members.Select(i => bodies[i].Shape.Material)], units, states, courant,
            [.. members.Select(i => bodies[i].Shape.Contact)], gravity, new(accelerator, units, obstacles, origin, new Vector3D(nx, ny, nz) * units.Length)));
        Shove(built);
        return built;
    }

    /// <summary>領域の中で物体が占める格子の状態。</summary>
    private GprState<float>[] Fill(ContinuumBody b, Box area)
    {
        var origin = Origin(area);
        return GprSolver<float, Fp32>.Fill(b with
        {
            Contains = p => b.Contains(p + origin), Min = b.Min - origin, Max = b.Max - origin, Velocity = p => b.Velocity(p + origin),
        }, GridOf(area), units);
    }

    /// <summary>格子を使わずに動かしていた物体を、今の位置の格子に置く。</summary>
    private void Place(Body b, Box area, Span<GprState<float>> to)
    {
        var cells = Fill(Moved(b), area);
        // 表面の格子を占める割合は点で数えるため、置く位置によって質量がわずかに変わる。表面の格子で調整し、合計を初めの値に合わせる。
        var full = b.Shape.Material.Density / units.Density * (1 - 1e-6);
        var (mass, surface) = (0.0, 0.0);
        foreach (var q in cells)
        {
            mass += q.Mass;
            surface += q.Mass < full ? q.Mass : 0;
        }
        var factor = surface > 0 ? (float)(1 + (b.Mass / units.Mass - mass) / surface) : 1;
        for (var i = 0; i < cells.Length; i++)
            to[i] = cells[i].Mass < full ? cells[i] * factor : cells[i];
    }
}
