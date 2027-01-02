using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// 形が戻る弾性体を、物体ごとの材料に固定した網目（<see cref="FemSolver{T, TReal}"/>）で解き、シーンの弾性体の窓口につなぐ。
/// 物体どうしは <see cref="FemMeshContact"/> で触れ合う。自分自身との接触は持たない。
/// </summary>
public sealed class FemField : IElasticMatter
{
    /// <summary>要素の幅を、格子で解く時の格子の幅の何倍にするか。</summary>
    public const double Coarseness = 1;

    private readonly Part[] parts;
    private readonly IObstacles? obstacles;
    private readonly Vector3D gravity;
    private readonly double step, cellSize;
    private MediumData<double>? medium;
    private double time, contactHeat;
    private long steps;
    private ConservedTotals driven;
    private int[] counts = [];
    /// <summary>物体の組ごとの、接触が預かっているエネルギー。</summary>
    private readonly Dictionary<(int, int), double> held = [];

    private FemField(Accelerator accelerator, IReadOnlyList<ContinuumBody> bodies, FemMesh[] meshes, double cellSize, IReadOnlyList<Surface>? outlines, Vector3D gravity, IObstacles? obstacles)
    {
        (this.gravity, this.cellSize, this.obstacles) = (gravity, cellSize, obstacles);
        parts = [.. bodies.Select((b, i) => new Part(accelerator, b, meshes[i], cellSize, outlines?[i], gravity, obstacles))];
        step = Math.Min(parts.Min(p => p.Solver.TimeStep), obstacles?.LongestStep ?? double.PositiveInfinity);
    }

    /// <summary>すべての物体を網目で解けるなら作る。</summary>
    public static FemField? TryCreate(Accelerator accelerator, IReadOnlyList<ContinuumBody> bodies, double cellSize, IReadOnlyList<Surface>? outlines, Vector3D gravity, IObstacles? obstacles)
    {
        var meshes = bodies.Select(b => Mesh(b, cellSize)).ToArray();
        return meshes.All(m => m is not null) ? new(accelerator, bodies, meshes!, cellSize, outlines, gravity, obstacles) : null;
    }

    /// <summary>形から網目を作る。割れる物、形が戻らない物、網目より薄い形は null。</summary>
    private static FemMesh? Mesh(ContinuumBody body, double cellSize)
    {
        if (body.Material.Plasticity is not null || body.Material.Fracture is not null || body.Fixed)
            return null;
        Func<Vector3D, (double, Vector3D)> look;
        if (body.Exact is var (solid, pose))
        {
            var back = pose.Inverse();
            look = p =>
            {
                var (distance, normal) = solid.Look(back.Transform(p));
                return (distance, pose.Rotation.Rotate(normal));
            };
        }
        else if (body.Faces is { Empty: false } faces)
            look = p =>
            {
                var (point, normal) = faces.Face(p)!.Value;
                var d = (p - point).Length;
                var inside = body.Contains(p);
                return (inside ? -d : d, d > 1e-12 ? (p - point) * ((inside ? -1 : 1) / d) : normal);
            };
        else
            return null;
        FemMesh mesh;
        try
        {
            mesh = FemMesh.From(look, body.Min, body.Max, Coarseness * cellSize);
        }
        catch (ArgumentException)
        {
            return null;
        }
        // 網目の体積を形の体積に合わせて、質量と浮力をそろえる。
        if (body.Exact is var (exact, placed))
        {
            var center = placed.Transform(exact.Center);
            var scale = Math.Cbrt(exact.Volume / mesh.Volume());
            mesh = mesh with { Points = [.. mesh.Points.Select(p => center + (p - center) * scale)] };
        }
        return mesh;
    }

    public LocalizedText Method { get; } = new("有限要素法（超弾性体、材料に固定した網目）", "Finite elements (hyperelastic, mesh fixed to the material)");
    /// <summary>気体の圧力は1ステップの間は変えないので、気体がある時は刻みを短くして、圧力が形の変化に遅れる誤差を抑える。</summary>
    public double TimeStep => Stepped is null ? step : step / 4;
    public double CellSize => cellSize;
    public long Cells => parts.Sum(p => (long)p.Cells.Length / 8);
    public long Particles => 0;
    public bool Failed { get; private set; }
    public bool Crushed => false;
    /// <summary>1ステップに要素の何倍も動くほど速くなり、触れたことを見落とすので、状態を壊す前に止めた。</summary>
    public bool Rushed { get; private set; }
    public double Heat => contactHeat + parts.Sum(p => p.Solver.Heat);
    public Action<double>? Stepped { get; set; }
    public (double Energy, double Depth) Attraction => default;
    public ConservedTotals Driven => driven;

    public void Wet() { }

    public void Surround(Medium around, Vector3D low, Vector3D high) =>
        medium = around.Kind == MediumKind.Vacuum ? null : AirShape.Data(around, low, high);

    public void Step()
    {
        Advance(TimeStep);
        if (!Failed)
            Stepped?.Invoke(TimeStep);
    }

    void IMatter.Advance(double duration)
    {
        Advance(duration);
        if (!Failed)
            Stepped?.Invoke(duration);
    }

    IReadOnlyList<MatterPiece> IMatter.Read()
    {
        var all = parts.Select(p => ((IMatter)p.Solver).Read()).ToArray();
        counts = [.. all.Select(a => a.Count)];
        return [.. all.SelectMany(a => a)];
    }

    void IMatter.Kick(IReadOnlyList<Vector3D> changes)
    {
        var at = 0;
        for (var i = 0; i < parts.Length; i++)
        {
            ((IMatter)parts[i].Solver).Kick([.. changes.Skip(at).Take(counts[i])]);
            at += counts[i];
        }
    }

    void IMatter.Press(object from, Func<Vector3D, double, Vector3D> acceleration)
    {
        foreach (var p in parts)
            ((IMatter)p.Solver).Press(from, acceleration);
    }

    private void Advance(double duration)
    {
        if (Failed)
            return;
        try
        {
            Blow(duration);
            var end = time + duration;
            while (end - time > 1e-9 * step)
            {
                // 残りを等分して進める。
                var shortest = parts.Min(p => p.Solver.TimeStep);
                var dt = (end - time) / Math.Ceiling((end - time) / shortest - 1e-9);
                // 格子で解く時と同じく、1ステップに要素の幅の4倍より動く速さでは止める。
                if (parts.Any(p => p.Moving.Length * dt > 4 * cellSize))
                {
                    Failed = Rushed = true;
                    return;
                }
                foreach (var p in parts)
                    p.Solver.Step(dt, alone: false);
                Touch(dt);
                obstacles?.Advance(dt);
                time += dt;
                if (++steps % 4 == 0)
                    foreach (var p in parts)
                        p.Sample(time);
            }
        }
        catch (InvalidOperationException)
        {
            Failed = true;
        }
    }

    /// <summary>物体どうしが近ければ、接触の力積を加える。</summary>
    private void Touch(double dt)
    {
        if (parts.Length < 2)
            return;
        var near = new List<(int, int)>();
        var boxes = parts.Select(p => p.Bounds()).ToArray();
        for (var a = 0; a < parts.Length; a++)
        for (var b = a + 1; b < parts.Length; b++)
        {
            var (x, y) = (boxes[a], boxes[b]);
            var gap = cellSize;
            if (x.Low.X <= y.High.X + gap && y.Low.X <= x.High.X + gap && x.Low.Y <= y.High.Y + gap && y.Low.Y <= x.High.Y + gap && x.Low.Z <= y.High.Z + gap && y.Low.Z <= x.High.Z + gap)
                near.Add((a, b));
        }
        if (near.Count == 0)
            return;
        var touching = new Dictionary<int, FemTouching>();
        FemTouching Of(int i)
        {
            if (!touching.TryGetValue(i, out var t))
            {
                var p = parts[i];
                touching[i] = t = new(p.Skin, p.Solver.Positions(), p.Solver.Velocities(), p.Masses, p.Body.Contact, p.Body.Material.Shear, cellSize);
            }
            return t;
        }
        foreach (var (a, b) in near)
            {
            var stored = held.GetValueOrDefault((a, b));
            contactHeat += FemMeshContact.Solve(Of(a), Of(b), dt, ref stored);
            held[(a, b)] = stored;
        }
        foreach (var (i, t) in touching)
            if (t.Changed)
                parts[i].Solver.SetVelocities(t.Velocities);
    }

    /// <summary>周りの媒質の力。剛体と同じ式を変形していない形に当てはめ、重心の加速度として加える。</summary>
    private void Blow(double duration)
    {
        if (medium is not { } m)
            return;
        var (low, high) = (m.Low, m.High);
        foreach (var p in parts)
        {
            var force = Vector3D.Zero;
            var c = p.Middle + p.Moving * (time - p.Seen);
            if (!(c.X > low.X && c.X < high.X && c.Y > low.Y && c.Y < high.Y && c.Z > low.Z && c.Z < high.Z))
            {
                var around = Aerodynamics<double, Fp64>.At(m, c.Z);
                var relative = p.Moving - new Vector3D(around.Flow.X, around.Flow.Y, around.Flow.Z);
                var facing = p.Body.Exact is var (_, pose) ? (p.Turn * pose.Rotation).Normalized() : p.Turn;
                var (f, _) = p.Shape.Act(facing, around, relative, p.Angular);
                if (relative.Length > 0)
                    f *= Aerodynamics<double, Fp64>.Average(f.Length * duration / (p.Mass * relative.Length));
                force = f + gravity * (-around.Density * p.Shape.Shape.Volume);
            }
            p.Solver.Push = force * (1 / p.Mass);
            driven += new ConservedTotals(0, force * duration, Vector3D.Cross(c, force) * duration, Vector3D.Dot(force, p.Moving) * duration, 0);
        }
    }

    public ElasticBodyState[] Look()
    {
        var result = new ElasticBodyState[parts.Length];
        for (var i = 0; i < parts.Length; i++)
        {
            // 読むだけで、計算の状態は変えない。
            var p = parts[i];
            var state = p.Measure(gravity);
            var turn = Turned(p.Turn, (p.Angular + state.AngularVelocity) * ((time - p.Seen) / 2));
            result[i] = state with { Turn = turn, Surface = p.Surface() };
        }
        return result;
    }

    public (Vector3D Momentum, Vector3D Angular) Outside
    {
        get
        {
            var (momentum, angular) = (Vector3D.Zero, Vector3D.Zero);
            foreach (var p in parts)
            {
                momentum += gravity * (p.Mass * time);
                var swept = p.Swept + (p.Middle + p.Weighted(p.Solver.Positions())) * ((time - p.Seen) / 2);
                angular += Vector3D.Cross(swept, gravity) * p.Mass;
            }
            return (momentum, angular);
        }
    }

    private static QuaternionD Turned(QuaternionD from, Vector3D by) =>
        by.Length > 1e-300 ? (QuaternionD.FromAxisAngle(by, by.Length) * from).Normalized() : from;

    public Vector3D Velocity(int body) => parts[body].Weighted(parts[body].Solver.Velocities());

    public void Dispose()
    {
        foreach (var p in parts)
            p.Solver.Dispose();
    }

    /// <summary>物体1つの網目と、表面の結び付け。</summary>
    private sealed class Part
    {
        public readonly FemSolver<float, Fp32> Solver;
        public readonly ContinuumBody Body;
        public readonly int[] Cells;
        public readonly double[] Masses;
        public readonly double Mass;
        public readonly FemSkin Skin;
        public readonly AirShape Shape;
        public QuaternionD Turn = QuaternionD.Identity;
        /// <summary>何ステップかごとに調べた値。空気の力と向きに使う。状態を読む回数によらない。</summary>
        public Vector3D Angular, Middle, Swept, Moving;
        public double Seen;
        private readonly Vector3D[] rest;
        private readonly SurfaceLayout? layout;
        private readonly (int Element, Vector3D At)[] bound;

        public Part(Accelerator accelerator, ContinuumBody body, FemMesh mesh, double cellSize, Surface? outline, Vector3D gravity, IObstacles? obstacles)
        {
            (Body, Cells, rest) = (body, mesh.Cells, mesh.Points);
            Solver = new(accelerator, mesh.Points, mesh.Cells, body.Material, body.Velocity, gravity, obstacles, body.Contact, (body.Min, body.Max)) { PieceSize = cellSize };
            Masses = Solver.Masses();
            Mass = Masses.Sum();
            Skin = new(Cells);
            Shape = ElasticField.Shaped(body);
            var now = Measure(gravity);
            (Middle, Moving, Angular) = (now.Center, now.Totals.Momentum * (1 / Mass), now.AngularVelocity);
            layout = outline?.Layout;
            bound = [];
            if (outline is not null)
            {
                // 表面の頂点と要素が多いと時間がかかるので、要素の中心は一度だけ求め、頂点は並行して調べる。
                var centers = Enumerable.Range(0, Cells.Length / 8).Select(e => Enumerable.Range(0, 8).Aggregate(Vector3D.Zero, (s, a) => s + rest[Cells[8 * e + a]]) * 0.125).ToArray();
                var found = new (int Element, Vector3D At)[outline.Vertices.Length];
                Parallel.For(0, found.Length, i => found[i] = Bind(outline.Vertices[i], centers));
                bound = [.. found];
            }
        }

        /// <summary>重心、速度、角速度を調べて、向きと重心の積分を進める。</summary>
        public void Sample(double time)
        {
            var (x, v) = (Solver.Positions(), Solver.Velocities());
            var (center, moving) = (Weighted(x), Weighted(v));
            var inertia = new Matrix();
            Vector3D spin = default;
            for (var n = 0; n < x.Length; n++)
            {
                var r = x[n] - center;
                inertia += Matrix.Inertia(r, Masses[n], 0);
                spin += Vector3D.Cross(r, v[n]) * Masses[n];
            }
            var angular = inertia.Inverse() * spin;
            var period = time - Seen;
            Turn = Turned(Turn, (Angular + angular) * (period / 2));
            Swept += (Middle + center) * (period / 2);
            (Middle, Moving, Angular, Seen) = (center, moving, angular, time);
        }

        public (Vector3D Low, Vector3D High) Bounds()
        {
            var x = Solver.Positions();
            Vector3D low = x[0], high = x[0];
            foreach (var n in Skin.Nodes)
            {
                var p = x[n];
                low = new(Math.Min(low.X, p.X), Math.Min(low.Y, p.Y), Math.Min(low.Z, p.Z));
                high = new(Math.Max(high.X, p.X), Math.Max(high.Y, p.Y), Math.Max(high.Z, p.Z));
            }
            return (low, high);
        }

        public Vector3D Weighted(Vector3D[] values)
        {
            Vector3D sum = default;
            for (var n = 0; n < values.Length; n++)
                sum += values[n] * Masses[n];
            return sum * (1 / Mass);
        }

        public ElasticBodyState Measure(Vector3D gravity)
        {
            var (x, v) = (Solver.Positions(), Solver.Velocities());
            Vector3D center = default, momentum = default;
            var kinetic = 0.0;
            for (var n = 0; n < x.Length; n++)
            {
                center += x[n] * Masses[n];
                momentum += v[n] * Masses[n];
                kinetic += Masses[n] * Vector3D.Dot(v[n], v[n]) / 2;
            }
            center *= 1 / Mass;
            var inertia = new Matrix();
            Vector3D spin = default;
            for (var n = 0; n < x.Length; n++)
            {
                var r = x[n] - center;
                inertia += Matrix.Inertia(r, Masses[n], 0);
                spin += Vector3D.Cross(r, v[n]) * Masses[n];
            }
            var totals = new ConservedTotals(Mass, momentum, Vector3D.Cross(center, momentum) + spin, kinetic, Solver.Energy() - kinetic) { Potential = -Mass * Vector3D.Dot(gravity, center) };
            return new(center, Turn, inertia.Inverse() * spin, totals) { Inertia = inertia };
        }

        /// <summary>表面の頂点を、それを含む（無ければ一番近い）要素の中の座標に結びつける。</summary>
        private (int Element, Vector3D At) Bind(Vector3D p, Vector3D[] centers)
        {
            var (best, found) = (double.PositiveInfinity, (0, Vector3D.Zero));
            // 中心の近い要素から8つ。同じ距離なら番号の小さい方を先にする。
            Span<int> near = stackalloc int[8];
            Span<double> distances = stackalloc double[8];
            var count = 0;
            for (var e = 0; e < centers.Length; e++)
            {
                var distance = (centers[e] - p).Length;
                if (count == 8 && !(distance < distances[7]))
                    continue;
                var at8 = count < 8 ? count++ : 7;
                for (; at8 > 0 && distance < distances[at8 - 1]; at8--)
                    (near[at8], distances[at8]) = (near[at8 - 1], distances[at8 - 1]);
                (near[at8], distances[at8]) = (e, distance);
            }
            for (var n = 0; n < count; n++)
            {
                var e = near[n];
                var at = Vector3D.Zero;
                for (var round = 0; round < 8; round++)
                {
                    Vector3D value = default, u = default, v = default, w = default;
                    for (var a = 0; a < 8; a++)
                    {
                        var s = Corner(a);
                        double i = 1 + s.X * at.X, j = 1 + s.Y * at.Y, k = 1 + s.Z * at.Z;
                        var q = rest[Cells[8 * e + a]];
                        value += q * (i * j * k / 8);
                        u += q * (s.X * j * k / 8);
                        v += q * (s.Y * i * k / 8);
                        w += q * (s.Z * i * j / 8);
                    }
                    var det = Vector3D.Dot(u, Vector3D.Cross(v, w));
                    if (!(Math.Abs(det) > 0))
                        break;
                    var off = p - value;
                    at += new Vector3D(Vector3D.Dot(off, Vector3D.Cross(v, w)), Vector3D.Dot(off, Vector3D.Cross(w, u)), Vector3D.Dot(off, Vector3D.Cross(u, v))) * (1 / det);
                    at = new(Math.Clamp(at.X, -2, 2), Math.Clamp(at.Y, -2, 2), Math.Clamp(at.Z, -2, 2));
                }
                var outside = Math.Max(Math.Abs(at.X), Math.Max(Math.Abs(at.Y), Math.Abs(at.Z)));
                if (outside < best)
                    (best, found) = (outside, (e, at));
                if (outside <= 1.001)
                    break;
            }
            return found;
        }

        private static Vector3D Corner(int a) => new((a + 1) / 2 % 2 * 2 - 1, a / 2 % 2 * 2 - 1, a / 4 * 2 - 1);

        public Surface? Surface()
        {
            if (layout is null)
                return null;
            var x = Solver.Positions();
            var result = new Vector3D[bound.Length];
            for (var i = 0; i < bound.Length; i++)
            {
                var (e, at) = bound[i];
                for (var a = 0; a < 8; a++)
                {
                    var s = Corner(a);
                    result[i] += x[Cells[8 * e + a]] * ((1 + s.X * at.X) * (1 + s.Y * at.Y) * (1 + s.Z * at.Z) / 8);
                }
            }
            return new(layout, result);
        }
    }
}
