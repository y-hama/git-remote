using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Validation;

/// <summary>
/// 広い空間を動き回る弾性体を、検証用の MPM で解く。粒子が形と変形を持つので、格子は近い物体のまとまりごとに置き直すだけでよい。
/// </summary>
/// <remarks>
/// 検証のための比較なので、解き方は GPR の側（ElasticField）とコードを共有しない。外から決まる物（剛体と、物体どうしの引力）だけは共通にする。
/// 他の物体に近づくまで、変形も回転もしていない物体は、計算せずに等速（重力の下では放物線）で動かす。
/// </remarks>
public sealed class MpmField : IElasticField
{
    /// <summary>物体から領域の端までの、作り直す時の幅と、作り直しを始める幅。格子の数で表す。重み関数は粒子から2格子先まで届く。</summary>
    private const int wide = 8, narrow = 4;
    /// <summary>同じ領域にまとめる距離と、分ける距離。</summary>
    private const int join = 4, part = 8;
    private const int interval = 4;

    /// <summary>粒子の位置の範囲。格子の幅を単位とし、全体で共通の原点から測る。</summary>
    private readonly record struct Box(Vector3D Low, Vector3D High)
    {
        public Box Union(Box b) => new(new(Math.Min(Low.X, b.Low.X), Math.Min(Low.Y, b.Low.Y), Math.Min(Low.Z, b.Low.Z)),
            new(Math.Max(High.X, b.High.X), Math.Max(High.Y, b.High.Y), Math.Max(High.Z, b.High.Z)));
        public double Gap(Box b) => new[] { b.Low.X - High.X, Low.X - b.High.X, b.Low.Y - High.Y, Low.Y - b.High.Y, b.Low.Z - High.Z, Low.Z - b.High.Z }.Max();
        public bool Holds(Box b, double margin) => Low.X <= b.Low.X - margin && Low.Y <= b.Low.Y - margin && Low.Z <= b.Low.Z - margin
            && High.X >= b.High.X + margin && High.Y >= b.High.Y + margin && High.Z >= b.High.Z + margin;
    }

    private sealed class Body(ContinuumBody shape)
    {
        public ContinuumBody Shape { get; } = shape;
        public required Coasting Coasting;
        public Vector3D Start, Middle, Swept;
        public double Mass, Radius;
        public Matrix Inertia;
        public QuaternionD Turn = QuaternionD.Identity;
        public Vector3D Angular;
        public long Seen;
        /// <summary>描画のための、時刻0の表面と、計算を始めてからの表面。</summary>
        public Surface? Outline;
        public SurfaceMotion? Motion;
    }

    /// <summary>1つの領域。Origin は下側の角の、格子の番号。Solver が null なら、物体は1つで、計算せずに動かしている。</summary>
    private sealed record Region(int[] Members, (int X, int Y, int Z) Origin, ContinuumGrid Grid, MpmSolver<float, Fp32>? Solver);

    private readonly Accelerator accelerator;
    private readonly ContinuumUnits units;
    private readonly double courant;
    private readonly Body[] bodies;
    private readonly Vector3D gravity;
    private readonly IObstacles? obstacles;
    private readonly MutualPull pull;
    /// <summary>時間刻みを決めた時に見込んだ速さと、最も速い物体の今の速さ。弾性波の速さを1とする。</summary>
    private readonly double expected;
    private double fastest, heat;
    private List<Region> regions;
    private long steps;

    /// <param name="outlines">描画のための、物体ごとの時刻0の表面。無ければ表面を求めない。</param>
    /// <param name="gravity">一様な重力加速度 [m/s²]。</param>
    /// <param name="obstacles">触れる相手の剛体。</param>
    public MpmField(Accelerator accelerator, IReadOnlyList<ContinuumBody> bodies, IReadOnlyList<bool> spins, double cellSize, IReadOnlyList<Surface>? outlines = null,
        Vector3D gravity = default, IObstacles? obstacles = null)
    {
        (this.accelerator, this.gravity, this.obstacles) = (accelerator, gravity, obstacles);
        pull = new(obstacles, gravity);
        units = new(cellSize, bodies.Max(b => b.Material.LongitudinalSpeed), bodies.Max(b => b.Material.Density));
        expected = fastest = Math.Max(Rushing(), bodies.Max(b => Enumerable.Range(0, 8).Max(i => b.Velocity(new((i & 1) == 0 ? b.Min.X : b.Max.X, (i & 2) == 0 ? b.Min.Y : b.Max.Y, (i & 4) == 0 ? b.Min.Z : b.Max.Z)).Length)) / units.Speed);
        courant = Math.Min(0.4 / (1 + expected), (obstacles?.LongestStep ?? double.PositiveInfinity) / units.Time);
        TimeStep = courant * units.Time;
        this.bodies = [.. bodies.Select((b, i) => new Body(b) { Outline = outlines?[i], Coasting = new(Vector3D.Zero, gravity) })];
        regions = [.. Enumerable.Range(0, bodies.Count).Select(i => new Region([i], default, new(0, 0, 0, cellSize), null))];
        for (var i = 0; i < bodies.Count; i++)
        {
            // 一度粒子に分け、粒子で表した時の質量と重心を、等速で動かす間も使う。
            var region = Build([i]);
            var m = Observe(region)[0];
            var b = this.bodies[i];
            (b.Mass, b.Start, b.Middle, b.Coasting, b.Angular, b.Inertia) = (m.Totals.Mass, m.Center, m.Center, new(bodies[i].Velocity(m.Center), gravity), m.Angular, m.Inertia);
            b.Radius = (bodies[i].Max - bodies[i].Min).Length / 2;
            if (spins[i])
                regions[i] = region;
            else
                region.Solver!.Dispose();
        }
        Arrange();
    }

    public LocalizedText Method { get; } = new("ニュートン力学の MPM（検証用）", "Newtonian MPM (for verification)");
    public double TimeStep { get; }
    public double CellSize => units.Length;
    public long Cells => regions.Sum(r => r.Solver is null ? 0L : (long)r.Grid.X * r.Grid.Y * r.Grid.Z * r.Members.Length);
    public long Particles => regions.Sum(r => (long)(r.Solver?.ParticleCount ?? 0));
    public bool Failed { get; private set; }
    public bool Crushed { get; private set; }
    private double Time => steps * TimeStep;

    public void Dispose()
    {
        foreach (var r in regions)
            r.Solver?.Dispose();
    }

    public void Step()
    {
        // 速くなった分だけ、1ステップを分ける。
        fastest = Math.Max(fastest, Rushing());
        var solving = regions.Any(r => r.Solver is not null);
        var parts = solving ? (int)Math.Ceiling(courant * (1 + fastest) / 0.4 / 1.1) : 1;
        // 計算せずに動かす間は、離れた物体に近づいたことを見落とさない範囲で、弾性波を待たずに進める。
        var hasty = !solving && courant * fastest > 0.4;
        if (parts > 16 || hasty && courant * fastest > join / 2 && bodies.Length + (obstacles?.Forms.Count ?? 0) > 1)
        {
            Failed = true;
            return;
        }
        if (pull.Active)
            foreach (var i in regions.Where(r => r.Solver is null).Select(r => r.Members[0]))
                bodies[i].Coasting.Step(pull.Acceleration(i), bodies[i].Inertia.Inverse() * pull.Moment(i), TimeStep);
        for (var i = 0; i < parts; i++)
        {
            foreach (var r in regions.Where(r => r.Solver is not null))
            {
                if (pull.Active)
                    r.Solver!.Pull([.. r.Members.Select(k => pull.Field<float, Fp32>(k, bodies[k].Shape.Material, units, new Vector3D(r.Origin.X, r.Origin.Y, r.Origin.Z) * units.Length, TimeStep / parts))]);
                r.Solver!.Step(1, 1.0 / parts);
            }
            pull.Advance(TimeStep / parts);
        }
        steps++;
        if (parts > 1 || hasty || steps % interval == 0)
            Arrange(parts > 1 || hasty);
    }

    public double Heat => heat + regions.Sum(r => r.Solver?.Heat ?? 0);

    public (Vector3D Momentum, Vector3D Angular) Outside
    {
        get
        {
            var states = gravity == Vector3D.Zero ? [] : Look();
            return (gravity * (bodies.Sum(b => b.Mass) * Time), states.Select((s, i) =>
                Vector3D.Cross(bodies[i].Swept + (bodies[i].Middle + s.Center) * ((steps - bodies[i].Seen) * TimeStep / 2), gravity) * bodies[i].Mass).Aggregate(Vector3D.Zero, (a, b) => a + b));
        }
    }

    /// <summary>最も速い剛体の表面の速さ。弾性波の速さを1とする。</summary>
    private double Rushing()
    {
        var most = 0.0;
        for (var i = 0; i < obstacles?.Forms.Count; i++)
            most = Math.Max(most, obstacles.State(i) is var s ? s.Velocity.Length + s.Angular.Length * obstacles.Forms[i].Radius : 0);
        return most / units.Speed;
    }

    /// <summary>計算せずに動かしている物体の、時刻0からの移動。</summary>
    private Vector3D Shift(Body b) => b.Coasting.Shift(Time);

    /// <summary>潮汐力による変形（ひずみ 0.1%）か回転（格子の 1%）を、無視できなくなったか。</summary>
    private bool Bent(int i)
    {
        var b = bodies[i];
        return pull.Active && pull.Strain(i, b.Shape.Material) > 1e-3 || b.Coasting.Twist.Length * b.Radius > 0.01 * units.Length;
    }

    /// <summary>重心の位置を時刻で積分し、今の重心まで進める。重力が原点のまわりに与える回転の勢いを数えるため。</summary>
    private void Follow(Body b, Vector3D center)
    {
        b.Swept += (b.Middle + center) * ((steps - b.Seen) * TimeStep / 2);
        (b.Middle, b.Seen) = (center, steps);
    }

    /// <summary>剛体が近くにあるか。</summary>
    private bool Beside(Box box)
    {
        var (center, radius) = ((box.Low + box.High) * (units.Length / 2), (box.High - box.Low).Length * units.Length / 2);
        for (var i = 0; i < obstacles?.Forms.Count; i++)
            if (obstacles.Forms[i].Distance(obstacles.State(i).Pose.Inverse().Transform(center)) - radius < join * units.Length)
                return true;
        return false;
    }

    public ElasticBodyState[] Look()
    {
        var result = new ElasticBodyState[bodies.Length];
        var sources = new Attractor[bodies.Length];
        foreach (var r in regions)
        {
            var b = bodies[r.Members[0]];
            if (r.Solver is null)
            {
                var (center, v, turning) = (b.Start + Shift(b), b.Coasting.Speed(Time), b.Coasting.Spin);
                var spin = b.Inertia * turning;
                sources[r.Members[0]] = new(0, b.Mass, center, v, b.Inertia, b.Radius);
                result[r.Members[0]] = new(center, b.Turn, turning, new(b.Mass, v * b.Mass, Vector3D.Cross(center, v) * b.Mass + spin, (Vector3D.Dot(v, v) * b.Mass + Vector3D.Dot(turning, spin)) / 2, 0) { Potential = -b.Mass * Vector3D.Dot(gravity, center) }) { Inertia = b.Inertia };
                continue;
            }
            foreach (var m in Observe(r))
            {
                sources[m.Body] = Source(m);
                result[m.Body] = new(m.Center, Turned(bodies[m.Body], m.Angular), m.Angular, m.Totals with { Potential = -m.Totals.Mass * Vector3D.Dot(gravity, m.Center) }) { Surface = bodies[m.Body].Motion?.At(steps * courant), Inertia = m.Inertia };
            }
        }
        Attraction = MutualPull.Look(sources, obstacles);
        return result;
    }

    public (double Energy, double Depth) Attraction { get; private set; }

    private Attractor Source(Measured m) => new(0, m.Totals.Mass, m.Center, m.Totals.Momentum * (1 / m.Totals.Mass), m.Inertia, bodies[m.Body].Radius) { Turn = bodies[m.Body].Turn, Angular = m.Angular };

    private sealed record Measured(int Body, Vector3D Center, Vector3D Angular, ConservedTotals Totals, Box Box, Matrix Inertia);

    private Measured[] Observe(Region r)
    {
        var particles = r.Solver!.Particles();
        var totals = r.Solver.Totals();
        var origin = new Vector3D(r.Origin.X, r.Origin.Y, r.Origin.Z) * units.Length;
        var result = new Measured[r.Members.Length];
        for (var k = 0; k < result.Length; k++)
        {
            var t = totals[k];
            // 桁落ちを避けるため、領域の中の座標で足し、最後にワールド座標へ直す。
            var (fill, middle, inertia) = (0.0, Vector3D.Zero, new Matrix());
            var (low, high) = (Vector3D.One * double.MaxValue, Vector3D.One * double.MinValue);
            foreach (var p in particles)
            {
                if (p.Body != k)
                    continue;
                var x = new Vector3D(p.Position.X, p.Position.Y, p.Position.Z);
                fill += p.Fill;
                middle += x * p.Fill;
                // 速度の勾配が持つ運動量の分の慣性（重み関数の広がりは格子の幅の2乗の 1/4）。
                inertia += Matrix.Inertia(x, p.Fill, 0.5 * p.Fill);
                (low, high) = (new(Math.Min(low.X, x.X), Math.Min(low.Y, x.Y), Math.Min(low.Z, x.Z)), new(Math.Max(high.X, x.X), Math.Max(high.Y, x.Y), Math.Max(high.Z, x.Z)));
            }
            middle *= 1 / fill;
            var scale = t.Mass / fill * units.Length * units.Length;
            var spin = t.AngularMomentum - Vector3D.Cross(middle * units.Length, t.Momentum);
            var own = inertia + Matrix.Inertia(middle, -fill, 0);
            var angular = own.Inverse() * spin * (1 / scale);
            if (!double.IsFinite(t.Energy) || !angular.IsFinite)
                Failed = true;
            var corner = new Vector3D(r.Origin.X, r.Origin.Y, r.Origin.Z);
            result[k] = new(r.Members[k], origin + middle * units.Length, angular,
                t with { AngularMomentum = t.AngularMomentum + Vector3D.Cross(origin, t.Momentum) }, new(low + corner, high + corner), own * scale);
        }
        return result;
    }

    /// <summary>前に調べた時から今までの、平均の角速度で回した向き。</summary>
    private QuaternionD Turned(Body b, Vector3D angular)
    {
        var turn = (b.Angular + angular) * ((steps - b.Seen) * TimeStep / 2);
        return turn.Length < 1e-300 ? b.Turn : (QuaternionD.FromAxisAngle(turn, turn.Length) * b.Turn).Normalized();
    }

    private Box Cover(Body b) => new((b.Shape.Min + Shift(b)) * (1 / units.Length), (b.Shape.Max + Shift(b)) * (1 / units.Length));

    /// <summary>物体の位置を調べ、近い物体をまとめ、必要なら領域を置き直す。</summary>
    private void Arrange(bool split = false)
    {
        var boxes = new Box[bodies.Length];
        var home = new Region[bodies.Length];
        var sources = new Attractor[bodies.Length];
        var squeezed = new ConservedTotals?[bodies.Length];
        fastest = 0;
        foreach (var r in regions)
        {
            foreach (var i in r.Members)
                home[i] = r;
            if (r.Solver is null)
            {
                var b = bodies[r.Members[0]];
                boxes[r.Members[0]] = Cover(b);
                fastest = Math.Max(fastest, b.Coasting.Speed(Time).Length / units.Speed);
                Follow(b, b.Start + Shift(b));
                b.Angular = b.Coasting.Spin;
                sources[r.Members[0]] = new(0, b.Mass, b.Middle, b.Coasting.Speed(Time), b.Inertia, b.Radius) { Turn = b.Turn, Angular = b.Coasting.Spin };
            }
            else
            {
                var particles = r.Solver.Particles();
                fastest = Math.Max(fastest, particles.Max(p => Math.Sqrt(Vec3<float>.Dot(p.Velocity, p.Velocity))));
                foreach (var m in Observe(r))
                {
                    var b = bodies[m.Body];
                    b.Turn = Turned(b, m.Angular);
                    Follow(b, m.Center);
                    (sources[m.Body], squeezed[m.Body]) = (Source(m), m.Totals);
                    (b.Angular, boxes[m.Body]) = (m.Angular, m.Box);
                    b.Motion?.Advance(new BodyParticles(particles.Where(p => r.Members[p.Body] == m.Body), r.Origin).At, steps * courant);
                }
            }
        }
        if (Failed)
            return;
        pull.Update(sources, TimeStep * (split ? 1 : interval));
        Crushed |= squeezed.Index().Any(s => s.Item is { } now && pull.Crushed(s.Index, bodies[s.Index].Shape.Material, now));
        // 近い物体をたどって、ひとまとまりにする。境目で繰り返さないよう、すでに同じ領域にある物体は、より離れるまで分けない。
        var left = Enumerable.Range(0, bodies.Length).ToList();
        var next = new List<Region>();
        while (left.Count > 0)
        {
            var members = new List<int> { left[0] };
            left.RemoveAt(0);
            for (var k = 0; k < members.Count; k++)
            {
                var a = members[k];
                var near = left.Where(b => boxes[a].Gap(boxes[b]) < (home[a] == home[b] ? part : join)).ToArray();
                members.AddRange(near);
                left.RemoveAll(near.Contains);
            }
            members.Sort();
            var old = home[members[0]];
            var area = new Box(new(old.Origin.X, old.Origin.Y, old.Origin.Z), new(old.Origin.X + old.Grid.X, old.Origin.Y + old.Grid.Y, old.Origin.Z + old.Grid.Z));
            var fits = old.Solver is null ? members.Count == 1 && !Beside(boxes[members[0]]) && !Bent(members[0]) : area.Holds(members.Select(i => boxes[i]).Aggregate((a, b) => a.Union(b)), narrow);
            next.Add(old.Members.SequenceEqual(members) && fits ? old : Build([.. members]));
        }
        foreach (var r in regions.Except(next))
        {
            heat += r.Solver?.Heat ?? 0;
            r.Solver?.Dispose();
        }
        regions = next;
    }

    /// <summary>物体の今の粒子を、新しい領域に入れる。</summary>
    private Region Build(int[] members)
    {
        var parts = members.Select(i =>
        {
            var r = regions.First(r => r.Members.Contains(i));
            var own = Array.IndexOf(r.Members, i);
            if (r.Solver is not null)
                return (r.Origin, Particles: r.Solver.Particles().Where(p => p.Body == own).ToArray());
            var b = bodies[i];
            var (shift, gained, spin) = (Shift(b), b.Coasting.Gained(Time), b.Coasting.Spin);
            var c = Cover(b);
            (int X, int Y, int Z) origin = ((int)Math.Floor(c.Low.X) - wide, (int)Math.Floor(c.Low.Y) - wide, (int)Math.Floor(c.Low.Z) - wide);
            var move = shift - new Vector3D(origin.X, origin.Y, origin.Z) * units.Length;
            var center = b.Start + move;
            var moved = b.Shape with
            {
                Contains = p => b.Shape.Contains(p - move), Min = b.Shape.Min + move, Max = b.Shape.Max + move, Velocity = p => b.Shape.Velocity(p - move) + gained + Vector3D.Cross(spin, p - center),
            };
            b.Seen = steps;
            if (b.Outline is not null)
                b.Motion = new(b.Outline, b.Shape, shift, units, steps * courant);
            var particles = MpmSolver<float, Fp32>.Fill(moved, 0, new((int)Math.Ceiling(c.High.X) - origin.X, (int)Math.Ceiling(c.High.Y) - origin.Y, (int)Math.Ceiling(c.High.Z) - origin.Z, units.Length), units).ToArray();
            // 表面の粒子を物体が占める割合は点で数えるため、置く位置によって質量がわずかに変わる。表面の粒子で調整し、合計を初めの値に合わせる。
            if (b.Mass > 0)
            {
                var full = b.Shape.Material.Density * Math.Pow(units.Length, 3) / 8;
                var (all, surface) = (particles.Sum(p => (double)p.Fill), particles.Sum(p => p.Fill < 1 ? (double)p.Fill : 0));
                var factor = surface > 0 ? (float)(1 + (b.Mass / full - all) / surface) : 1;
                for (var k = 0; k < particles.Length; k++)
                    if (particles[k].Fill < 1)
                        particles[k].Fill *= factor;
            }
            return (Origin: origin, Particles: particles);
        }).ToArray();
        var box = parts.SelectMany(p => p.Particles.Select(q => new Vector3D(q.Position.X + (double)p.Origin.X, q.Position.Y + (double)p.Origin.Y, q.Position.Z + (double)p.Origin.Z)))
            .Aggregate(new Box(Vector3D.One * double.MaxValue, Vector3D.One * double.MinValue), (b, x) => b.Union(new(x, x)));
        (int X, int Y, int Z) low = ((int)Math.Floor(box.Low.X) - wide, (int)Math.Floor(box.Low.Y) - wide, (int)Math.Floor(box.Low.Z) - wide);
        var grid = new ContinuumGrid((int)Math.Ceiling(box.High.X) + wide - low.X, (int)Math.Ceiling(box.High.Y) + wide - low.Y, (int)Math.Ceiling(box.High.Z) + wide - low.Z, units.Length);
        var points = parts.SelectMany((p, k) => p.Particles.Select(q =>
        {
            q.Position += new Vec3<float>(p.Origin.X - low.X, p.Origin.Y - low.Y, p.Origin.Z - low.Z);
            q.Body = k;
            return q;
        })).ToArray();
        return new(members, low, grid, new(accelerator, grid, [.. members.Select(i => bodies[i].Shape.Material)], units, points, courant, [.. members.Select(i => bodies[i].Shape.Contact.Friction)], gravity,
            new(accelerator, units, obstacles, new Vector3D(low.X, low.Y, low.Z) * units.Length, new Vector3D(grid.X, grid.Y, grid.Z) * units.Length)));
    }
}
