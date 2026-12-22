using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// GPR の、せん断弾性率と体積弾性率 → ∞ の極限。速度の場は剛体運動（並進と回転）だけになり、変形 A は物体全体で1つの回転になる。
/// </summary>
/// <remarks>
/// 弾性波の往復を待たずに済むので、時間刻みは物体の速さだけで決まる。変形が一様な回転なので、質量の移動は厳密に解ける。
/// 残るのは運動量と角運動量の式だけで、量も少ないため CPU と FP64 で解く。
/// 衝突では、触れた面を強さが面積と硬さに比例するばねとみなし、ばねの硬さ → ∞ の極限を解く。弾性体なので、エネルギーは失われない。
/// 摩擦は扱わない。
/// </remarks>
public sealed class RigidSolver : IContinuumSolver
{
    /// <summary>触れているとみなすすき間。格子の幅を1とする。</summary>
    private const double touch = 1e-3;
    /// <summary>1ステップの中で解く衝突の回数の上限。</summary>
    private const int maxImpacts = 64;

    /// <summary>1つの物体。Center は変形していない時の重心、Inertia はそのまわりの慣性。</summary>
    private sealed record Part(RigidShape Shape, int Group, double Mass, Vector3D Center, Matrix Inertia, double Modulus);

    /// <summary>まとまって動く物体の組。</summary>
    private sealed class Group
    {
        public double Mass;
        public Vector3D Origin;
        public Matrix InverseInertia;
        public double Radius;
        public Motion Motion;

        /// <summary>変形していない時の位置から、今の位置へ。</summary>
        public Vector3D Place(Vector3D p) => Motion.Position + Motion.Orientation.Rotate(p - Origin);
        public Vector3D Return(Vector3D p) => Origin + Motion.Orientation.Conjugate().Rotate(p - Motion.Position);
        /// <summary>角運動量、または力のモーメント t から角速度を求める。</summary>
        public Vector3D Turn(Vector3D t) => Turn(Motion.Orientation, t);
        public Vector3D Turn(QuaternionD orientation, Vector3D t) => orientation.Rotate(InverseInertia * orientation.Conjugate().Rotate(t));
        public Vector3D Velocity => Motion.Momentum * (1 / Mass);
        public Vector3D VelocityAt(Vector3D p) => Velocity + Vector3D.Cross(Turn(Motion.Spin), p - Motion.Position);
    }

    /// <summary>重心の位置、向き、運動量、重心のまわりの角運動量。</summary>
    private readonly record struct Motion(Vector3D Position, QuaternionD Orientation, Vector3D Momentum, Vector3D Spin);

    /// <summary>触れている1点。Normal は物体1から物体2へ向かう。</summary>
    private readonly record struct Contact(int First, int Second, Vector3D Point, Vector3D Normal, double Stiffness);

    private readonly double courant, longestStep;
    private readonly Part[] parts;
    private readonly Group[] groups;

    /// <param name="domain">格子の幅だけを使う。物体は領域の外へも動ける。</param>
    /// <param name="group">物体ごとの、「一体として扱う」グループの番号（0 から）。省くと、物体は別々に動く。</param>
    /// <param name="courant">表面の最も速い点が1ステップに進む距離。格子の幅を1とする。</param>
    /// <param name="longestStep">動く物体が無い時の時間刻み [s]。</param>
    public RigidSolver(ContinuumGrid domain, IReadOnlyList<ContinuumBody> bodies, IReadOnlyList<int>? group = null, double courant = 0.25, double longestStep = 0.01)
        : this(bodies, [.. bodies.Select(_ => domain.CellSize)], group, courant, longestStep)
    {
        if (domain.EdgeX != Edge.Open || domain.EdgeY != Edge.Open || domain.EdgeZ != Edge.Open)
            throw new ArgumentException("剛体極限は、端が開いた領域だけを扱う");
    }

    /// <param name="cellSizes">物体ごとの格子の幅。大きさの違う物体を、それぞれに合った細かさで表す。</param>
    public RigidSolver(IReadOnlyList<ContinuumBody> bodies, IReadOnlyList<double> cellSizes, IReadOnlyList<int>? group = null, double courant = 0.25, double longestStep = 0.01)
    {
        if (group is not null && group.Count != bodies.Count)
            throw new ArgumentException("グループの番号の数が、物体の数と合わない");
        (this.courant, this.longestStep) = (courant, longestStep);
        parts = [.. bodies.Select((b, i) => MakePart(new(b, cellSizes[i]), group?[i] ?? i, b.Material))];
        groups = [.. Enumerable.Range(0, parts.Max(p => p.Group) + 1).Select(g => MakeGroup(g, bodies))];
        TimeStep = NextStep();
    }

    public double TimeStep { get; private set; }
    public double Time { get; private set; }
    public long Steps { get; private set; }

    public void Dispose()
    {
    }

    public void Step(int count = 1)
    {
        for (var i = 0; i < count; i++)
        {
            TimeStep = NextStep();
            Take(TimeStep);
        }
    }

    /// <summary>ちょうど time だけ進める。他のソルバや表示の時刻に合わせる時に使う。</summary>
    public void Run(double time)
    {
        while (time > 0)
        {
            TimeStep = Math.Min(time, NextStep());
            Take(TimeStep);
            time -= TimeStep;
        }
    }

    /// <summary>物体の、初めの位置から今の位置への移動と回転。</summary>
    public Pose Placement(int body)
    {
        var g = groups[parts[body].Group];
        return new(g.Place(Vector3D.Zero), g.Motion.Orientation);
    }

    /// <summary>物体が属するまとまりの、重心の速度と角速度。</summary>
    public (Vector3D Velocity, Vector3D Angular) Speed(int body)
    {
        var g = groups[parts[body].Group];
        return (g.VelocityAt(g.Place(parts[body].Center)), g.Turn(g.Motion.Spin));
    }

    /// <summary>今の位置 p から、物体の表面までの符号付きの距離（外側が正）。格子2つ分より離れていれば、格子2つ分の値を返す。</summary>
    public double Distance(int body, Vector3D p) => parts[body].Shape.Look(groups[parts[body].Group].Return(p)).Distance;

    /// <summary>物体を囲む球の、今の中心と半径。</summary>
    public (Vector3D Center, double Radius) Bounds(int body) => (groups[parts[body].Group].Place(parts[body].Shape.Center), parts[body].Shape.Radius);

    private void Take(double time)
    {
        var remaining = time;
        for (var impacts = 0; remaining > 0; impacts++)
        {
            if (impacts < maxImpacts && Touching() is { Count: > 0 } contacts)
            {
                Bounce(contacts);
                continue;
            }
            remaining -= impacts < maxImpacts ? AdvanceToImpact(remaining) : Advance(remaining);
        }
        Time += time;
        Steps++;
    }

    public ConservedTotals[] Totals() => [.. parts.Select(p =>
    {
        var g = groups[p.Group];
        var center = g.Place(p.Center);
        var (velocity, q) = (g.VelocityAt(center), g.Motion.Orientation);
        var angular = g.Turn(g.Motion.Spin);
        var spin = q.Rotate(p.Inertia * q.Conjugate().Rotate(angular));
        return new ConservedTotals(p.Mass, velocity * p.Mass, Vector3D.Cross(center, velocity) * p.Mass + spin,
            (p.Mass * Vector3D.Dot(velocity, velocity) + Vector3D.Dot(angular, spin)) / 2, 0);
    })];

    public IEnumerable<MaterialSample> Samples()
    {
        for (var i = 0; i < parts.Length; i++)
        foreach (var (position, mass, volume) in parts[i].Shape.Elements)
        {
            var at = groups[parts[i].Group].Place(position);
            yield return new(i, mass, volume, at, groups[parts[i].Group].VelocityAt(at));
        }
    }

    /// <summary>格子の1つが、自分の重心のまわりに持つ慣性。占める部分を立方体とみなす。</summary>
    private static double OwnInertia(double mass, double volume) => mass * Math.Pow(volume, 2.0 / 3) / 6;

    private static Part MakePart(RigidShape shape, int group, ElasticMaterial material)
    {
        var mass = shape.Elements.Sum(e => e.Mass);
        var center = shape.Elements.Aggregate(Vector3D.Zero, (sum, e) => sum + e.Position * e.Mass) * (1 / mass);
        var inertia = shape.Elements.Aggregate(new Matrix(), (sum, e) => sum + Matrix.Inertia(e.Position - center, e.Mass, OwnInertia(e.Mass, e.Volume)));
        return new(shape, group, mass, center, inertia, material.Young / (1 - material.Poisson * material.Poisson));
    }

    /// <summary>初めの速度の場を、運動量と角運動量を保って剛体運動に置き換える。</summary>
    private Group MakeGroup(int number, IReadOnlyList<ContinuumBody> bodies)
    {
        var own = parts.Select((p, i) => (Part: p, bodies[i].Velocity)).Where(p => p.Part.Group == number).ToList();
        if (own.Count == 0)
            throw new ArgumentException($"グループ {number} に物体が無い");
        var mass = own.Sum(p => p.Part.Mass);
        var origin = own.Aggregate(Vector3D.Zero, (sum, p) => sum + p.Part.Center * p.Part.Mass) * (1 / mass);
        var inertia = own.Aggregate(new Matrix(), (sum, p) => sum + p.Part.Inertia + Matrix.Inertia(p.Part.Center - origin, p.Part.Mass, 0));
        var (momentum, spin) = (Vector3D.Zero, Vector3D.Zero);
        foreach (var (part, velocity) in own)
        foreach (var e in part.Shape.Elements)
        {
            var v = velocity(e.Position);
            momentum += v * e.Mass;
            // 格子の中の回転は、速度の場の渦から求める。
            var d = 0.25 * part.Shape.CellSize;
            Vector3D Slope(Vector3D axis) => (velocity(e.Position + axis * d) - velocity(e.Position - axis * d)) * (0.5 / d);
            var (sx, sy, sz) = (Slope(Vector3D.UnitX), Slope(Vector3D.UnitY), Slope(Vector3D.UnitZ));
            var turn = new Vector3D(sy.Z - sz.Y, sz.X - sx.Z, sx.Y - sy.X) * 0.5;
            spin += Vector3D.Cross(e.Position - origin, v) * e.Mass + turn * OwnInertia(e.Mass, e.Volume);
        }
        return new()
        {
            Mass = mass, Origin = origin, InverseInertia = inertia.Inverse(), Motion = new(origin, QuaternionD.Identity, momentum, spin),
            Radius = own.Max(p => p.Part.Shape.Surface.Max(s => (s.Position - origin).Length)),
        };
    }

    private double NextStep()
    {
        var speed = groups.Max(g => g.Velocity.Length + g.Turn(g.Motion.Spin).Length * g.Radius);
        return Math.Min(longestStep, speed > 0 ? courant * parts.Min(p => p.Shape.CellSize) / speed : longestStep);
    }

    /// <summary>力を受けずに進む。運動量と角運動量は変わらず、向きだけを4次の Runge–Kutta 法で解く。</summary>
    private double Advance(double time)
    {
        foreach (var g in groups)
        {
            var m = g.Motion;
            QuaternionD Rate(QuaternionD q)
            {
                var w = g.Turn(q, m.Spin);
                return new QuaternionD(w.X, w.Y, w.Z, 0) * q;
            }
            // dq/dt = ω q / 2
            QuaternionD Add(QuaternionD k, double s) => Along(m.Orientation, k, s / 2).Normalized();
            var a = Rate(m.Orientation);
            var b = Rate(Add(a, time / 2));
            var c = Rate(Add(b, time / 2));
            var d = Rate(Add(c, time));
            var sum = Along(Along(Along(a, b, 2), c, 2), d, 1);
            g.Motion = m with { Position = m.Position + g.Velocity * time, Orientation = Add(sum, time / 6) };
        }
        return time;
    }

    private static QuaternionD Along(QuaternionD a, QuaternionD b, double s) => new(a.X + b.X * s, a.Y + b.Y * s, a.Z + b.Z * s, a.W + b.W * s);

    /// <summary>time まで進む。途中で触れる時は、触れた所で止まる。進んだ時間を返す。</summary>
    private double AdvanceToImpact(double time)
    {
        var start = groups.Select(g => g.Motion).ToArray();
        void Restart()
        {
            for (var i = 0; i < groups.Length; i++)
                groups[i].Motion = start[i];
        }
        Advance(time);
        if (Touching().Count == 0)
            return time;
        // 1ステップに表面が進む距離は格子の courant 倍なので、12回でその 1/4096 まで絞れる。
        var (low, high) = (0.0, time);
        for (var i = 0; i < 12; i++)
        {
            var middle = (low + high) / 2;
            Restart();
            Advance(middle);
            if (Touching().Count == 0) low = middle;
            else high = middle;
        }
        Restart();
        return Advance(high);
    }

    /// <summary>触れている点。近づいている点が無ければ、空を返す。</summary>
    private List<Contact> Touching()
    {
        var contacts = new List<Contact>();
        for (var a = 0; a < parts.Length; a++)
        for (var b = a + 1; b < parts.Length; b++)
        {
            var (ga, gb) = (groups[parts[a].Group], groups[parts[b].Group]);
            var apart = (ga.Place(parts[a].Shape.Center) - gb.Place(parts[b].Shape.Center)).Length;
            if (ga == gb || apart > parts[a].Shape.Radius + parts[b].Shape.Radius + Math.Max(parts[a].Shape.CellSize, parts[b].Shape.CellSize))
                continue;
            Search(a, b, contacts);
            Search(b, a, contacts);
        }
        var limit = 1e-9 * groups.Max(g => g.Velocity.Length + g.Turn(g.Motion.Spin).Length * g.Radius);
        return contacts.Any(c => Approach(c) > limit) ? contacts : [];
    }

    private double Approach(Contact c) => Vector3D.Dot(groups[c.First].VelocityAt(c.Point) - groups[c.Second].VelocityAt(c.Point), c.Normal);

    /// <summary>物体 a の表面の点のうち、物体 b に触れているもの。</summary>
    private void Search(int a, int b, List<Contact> contacts)
    {
        var (pa, pb) = (parts[a], parts[b]);
        var (ga, gb) = (groups[pa.Group], groups[pb.Group]);
        var stiffness = 1 / (1 / pa.Modulus + 1 / pb.Modulus);
        var reach = Math.Min(pa.Shape.CellSize, pb.Shape.CellSize);
        foreach (var s in pa.Shape.Surface)
        {
            var x = ga.Place(s.Position);
            var (gap, outward) = pb.Shape.Look(gb.Return(x));
            if (gap > 0.25 * pa.Shape.CellSize || outward == Vector3D.Zero)
                continue;
            var (na, nb) = (ga.Motion.Orientation.Rotate(s.Normal), gb.Motion.Orientation.Rotate(outward));
            if (Vector3D.Dot(na, nb) >= 0)
                continue;
            (x, na, nb, gap) = Slide(pa, pb, x, na, nb, gap);
            if (gap <= touch * reach)
                contacts.Add(new(pa.Group, pb.Group, x, (na - nb).Normalized(), s.Area * stiffness));
        }
    }

    /// <summary>
    /// 物体 a の表面に沿って、b とのすき間が最も小さい点へ移る。曲面どうしは2つの法線が向き合う所で触れるため、
    /// 表面の点の間隔より細かく位置を決めないと、力の向きがずれる。平らな面では動かない。
    /// </summary>
    private (Vector3D Point, Vector3D Na, Vector3D Nb, double Gap) Slide(Part pa, Part pb, Vector3D x, Vector3D na, Vector3D nb, double gap)
    {
        var (ga, gb) = (groups[pa.Group], groups[pb.Group]);
        (Vector3D Point, Vector3D Na, Vector3D Nb, double Gap)? At(Vector3D p)
        {
            var (off, normal) = pa.Shape.Look(ga.Return(p));
            if (normal == Vector3D.Zero)
                return null;
            var n = ga.Motion.Orientation.Rotate(normal);
            p -= n * off;
            var (g, other) = pb.Shape.Look(gb.Return(p));
            return other == Vector3D.Zero ? null : (p, n, gb.Motion.Orientation.Rotate(other), g);
        }
        Vector3D Slope((Vector3D Point, Vector3D Na, Vector3D Nb, double Gap) c) => c.Nb - c.Na * Vector3D.Dot(c.Na, c.Nb);

        var h = pa.Shape.CellSize;
        var here = (Point: x, Na: na, Nb: nb, Gap: gap);
        for (var i = 0; i < 4; i++)
        {
            var slope = Slope(here);
            if (slope.Length < 1e-6)
                break;
            // 少し動かした時の傾きの変わり方から、最小の位置を見積もる。
            var way = slope * (-1 / slope.Length);
            var trial = 0.1 * h;
            if (At(here.Point + way * trial) is not { } probe)
                break;
            var curvature = (slope.Length + Vector3D.Dot(Slope(probe), way)) / trial;
            var distance = curvature > slope.Length / h ? slope.Length / curvature : h;
            if (At(here.Point + way * distance) is not { } next || next.Gap >= here.Gap || (next.Point - x).Length > 1.5 * h)
                break;
            here = next;
        }
        return here;
    }

    /// <summary>
    /// 触れた点のばねが縮んで戻るまでを解く。ばねが硬い極限では、その間に物体は動かないので、時間の単位は結果に影響しない。
    /// </summary>
    private void Bounce(List<Contact> contacts)
    {
        var n = contacts.Count;
        var depth = new double[n];
        var used = contacts.SelectMany(c => new[] { c.First, c.Second }).Distinct().ToArray();
        // 最も速い振動の、角振動数の2乗の上限。
        var rate = contacts.Sum(c => c.Stiffness * (Softness(c.First, c) + Softness(c.Second, c)));
        var dt = 0.02 / Math.Sqrt(rate);
        var velocity = new Vector3D[groups.Length];
        var angular = new Vector3D[groups.Length];
        void Kick(double time)
        {
            for (var i = 0; i < n; i++)
            {
                if (depth[i] <= 0)
                    continue;
                var c = contacts[i];
                var push = c.Normal * (c.Stiffness * depth[i] * time);
                Push(groups[c.First], c.Point, -push);
                Push(groups[c.Second], c.Point, push);
            }
            foreach (var g in used)
                (velocity[g], angular[g]) = (groups[g].Velocity, groups[g].Turn(groups[g].Motion.Spin));
        }
        double Closing(Contact c)
        {
            var (a, b) = (groups[c.First].Motion.Position, groups[c.Second].Motion.Position);
            return Vector3D.Dot(velocity[c.First] + Vector3D.Cross(angular[c.First], c.Point - a) - velocity[c.Second] - Vector3D.Cross(angular[c.Second], c.Point - b), c.Normal);
        }
        Kick(0);
        for (var k = 0; k < 100_000; k++)
        {
            for (var i = 0; i < n; i++)
                depth[i] += Closing(contacts[i]) * dt;
            var pressed = depth.Any(d => d > 0);
            Kick(dt);
            if (!pressed && contacts.All(c => Closing(c) <= 0))
                break;
        }
    }

    private static void Push(Group g, Vector3D point, Vector3D impulse) =>
        g.Motion = g.Motion with { Momentum = g.Motion.Momentum + impulse, Spin = g.Motion.Spin + Vector3D.Cross(point - g.Motion.Position, impulse) };

    /// <summary>触れた点を単位の力積で押した時の、速さの変化。</summary>
    private double Softness(int group, Contact c)
    {
        var g = groups[group];
        var arm = Vector3D.Cross(c.Point - g.Motion.Position, c.Normal);
        return 1 / g.Mass + Vector3D.Dot(arm, g.Turn(arm));
    }
}
