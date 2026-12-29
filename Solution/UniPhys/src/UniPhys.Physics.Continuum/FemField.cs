using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// 形が戻る弾性体1つを、材料に固定した網目（<see cref="FemSolver{T, TReal}"/>）で解き、場面の弾性体の窓口につなぐ。
/// 弾性体どうしの接触はまだ持たないので、弾性体が1つの場面に使う。
/// </summary>
public sealed class FemField : IElasticMatter
{
    /// <summary>要素の幅を、格子で解く時の格子の幅の何倍にするか。</summary>
    public const double Coarseness = 1;

    private readonly FemSolver<float, Fp32> solver;
    private readonly ContinuumBody body;
    private readonly Vector3D gravity;
    private readonly int[] cells;
    private readonly Vector3D[] rest;
    private readonly double[] masses;
    private readonly double mass, step, cellSize;
    private readonly SurfaceLayout? layout;
    private readonly (int Element, Vector3D At)[] bound;
    private readonly AirShape shape;
    private MediumData<double>? medium;
    private QuaternionD turn = QuaternionD.Identity;
    private Vector3D angular, middle, swept, moving, looked;
    private double seen, lookedAt;
    private ConservedTotals driven;

    private FemField(Accelerator accelerator, ContinuumBody body, FemMesh mesh, double cellSize, Surface? outline, Vector3D gravity, IObstacles? obstacles)
    {
        (this.body, this.gravity, this.cellSize, cells, rest) = (body, gravity, cellSize, mesh.Cells, mesh.Points);
        solver = new(accelerator, mesh.Points, mesh.Cells, body.Material, body.Velocity, gravity, obstacles, body.Contact, (body.Min, body.Max)) { PieceSize = cellSize };
        masses = solver.Masses();
        mass = masses.Sum();
        var longest = obstacles?.LongestStep ?? double.PositiveInfinity;
        step = Math.Min(solver.TimeStep, longest);
        shape = ElasticField.Shaped(body);
        var now = Measure();
        (middle, moving, angular) = (now.Center, now.Totals.Momentum * (1 / mass), now.AngularVelocity);
        looked = middle;
        layout = outline?.Layout;
        bound = outline is null ? [] : [.. outline.Vertices.Select(Bind)];
    }

    /// <summary>網目で解けるなら作る。割れる物、形が戻らない物、網目より薄い形は null。</summary>
    public static FemField? TryCreate(Accelerator accelerator, ContinuumBody body, double cellSize, Surface? outline, Vector3D gravity, IObstacles? obstacles)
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
        return new(accelerator, body, mesh, cellSize, outline, gravity, obstacles);
    }

    public LocalizedText Method { get; } = new("有限要素法（超弾性体、材料に固定した網目）", "Finite elements (hyperelastic, mesh fixed to the material)");
    /// <summary>気体の圧力は1ステップの間は変えないので、気体がある時は刻みを短くして、圧力が形の変化に遅れる誤差を抑える。</summary>
    public double TimeStep => Stepped is null ? step : step / 4;
    public double CellSize => cellSize;
    public long Cells => cells.Length / 8;
    public long Particles => 0;
    public bool Failed { get; private set; }
    public bool Crushed => false;
    public double Heat => solver.Heat;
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

    void IMatter.Advance(double time)
    {
        Advance(time);
        if (!Failed)
            Stepped?.Invoke(time);
    }

    IReadOnlyList<MatterPiece> IMatter.Read() => ((IMatter)solver).Read();
    void IMatter.Kick(IReadOnlyList<Vector3D> changes) => ((IMatter)solver).Kick(changes);
    void IMatter.Press(object from, Func<Vector3D, double, Vector3D> acceleration) => ((IMatter)solver).Press(from, acceleration);

    private void Advance(double time)
    {
        if (Failed)
            return;
        try
        {
            Blow(time);
            solver.RunUntil(solver.Time + time);
        }
        catch (InvalidOperationException)
        {
            Failed = true;
        }
    }

    /// <summary>周りの媒質の力。剛体と同じ式を変形していない形に当てはめ、重心の加速度として加える。</summary>
    private void Blow(double time)
    {
        if (medium is not { } m)
            return;
        var (low, high) = (m.Low, m.High);
        if (solver.Steps % 4 == 0)
        {
            var (x, v) = (solver.Positions(), solver.Velocities());
            (middle, moving, seen) = (Weighted(x), Weighted(v), solver.Time);
        }
        var force = Vector3D.Zero;
        var c = middle + moving * (solver.Time - seen);
        if (!(c.X > low.X && c.X < high.X && c.Y > low.Y && c.Y < high.Y && c.Z > low.Z && c.Z < high.Z))
        {
            var around = Aerodynamics<double, Fp64>.At(m, c.Z);
            var relative = moving - new Vector3D(around.Flow.X, around.Flow.Y, around.Flow.Z);
            var facing = body.Exact is var (_, pose) ? (turn * pose.Rotation).Normalized() : turn;
            var (f, _) = shape.Act(facing, around, relative, angular);
            if (relative.Length > 0)
                f *= Aerodynamics<double, Fp64>.Average(f.Length * time / (mass * relative.Length));
            force = f + gravity * (-around.Density * shape.Shape.Volume);
        }
        solver.Push = force * (1 / mass);
        driven += new ConservedTotals(0, force * time, Vector3D.Cross(c, force) * time, Vector3D.Dot(force, moving) * time, 0);
    }

    public ElasticBodyState[] Look()
    {
        var state = Measure();
        var period = solver.Time - lookedAt;
        if (period > 0)
        {
            var step = (angular + state.AngularVelocity) * (period / 2);
            if (step.Length > 1e-300)
                turn = (QuaternionD.FromAxisAngle(step, step.Length) * turn).Normalized();
            swept += (looked + state.Center) * (period / 2);
        }
        (middle, angular, moving, seen) = (state.Center, state.AngularVelocity, state.Totals.Momentum * (1 / mass), solver.Time);
        (looked, lookedAt) = (state.Center, solver.Time);
        return [state with { Turn = turn, Surface = Skin() }];
    }

    public (Vector3D Momentum, Vector3D Angular) Outside
    {
        get
        {
            Look();
            return (gravity * (mass * solver.Time), Vector3D.Cross(swept, gravity) * mass);
        }
    }

    public Vector3D Velocity(int body) => Measure().Totals.Momentum * (1 / mass);

    private Vector3D Weighted(Vector3D[] values)
    {
        Vector3D sum = default;
        for (var n = 0; n < values.Length; n++)
            sum += values[n] * masses[n];
        return sum * (1 / mass);
    }

    private ElasticBodyState Measure()
    {
        var (x, v) = (solver.Positions(), solver.Velocities());
        Vector3D center = default, momentum = default;
        var kinetic = 0.0;
        for (var n = 0; n < x.Length; n++)
        {
            center += x[n] * masses[n];
            momentum += v[n] * masses[n];
            kinetic += masses[n] * Vector3D.Dot(v[n], v[n]) / 2;
        }
        center *= 1 / mass;
        var inertia = new Matrix();
        Vector3D spin = default;
        for (var n = 0; n < x.Length; n++)
        {
            var r = x[n] - center;
            inertia += Matrix.Inertia(r, masses[n], 0);
            spin += Vector3D.Cross(r, v[n]) * masses[n];
        }
        var totals = new ConservedTotals(mass, momentum, Vector3D.Cross(center, momentum) + spin, kinetic, solver.Energy() - kinetic) { Potential = -mass * Vector3D.Dot(gravity, center) };
        return new(center, turn, inertia.Inverse() * spin, totals) { Inertia = inertia };
    }

    /// <summary>表面の頂点を、それを含む（無ければ一番近い）要素の中の座標に結びつける。</summary>
    private (int Element, Vector3D At) Bind(Vector3D p)
    {
        var (best, found) = (double.PositiveInfinity, (0, Vector3D.Zero));
        var centers = Enumerable.Range(0, cells.Length / 8).Select(e => (Element: e, Distance: (Enumerable.Range(0, 8).Aggregate(Vector3D.Zero, (s, a) => s + rest[cells[8 * e + a]]) * 0.125 - p).Length));
        foreach (var (e, _) in centers.OrderBy(c => c.Distance).Take(8))
        {
            var at = Vector3D.Zero;
            for (var turn = 0; turn < 8; turn++)
            {
                Vector3D value = default, u = default, v = default, w = default;
                for (var a = 0; a < 8; a++)
                {
                    var s = Corner(a);
                    double i = 1 + s.X * at.X, j = 1 + s.Y * at.Y, k = 1 + s.Z * at.Z;
                    var q = rest[cells[8 * e + a]];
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

    private Surface? Skin()
    {
        if (layout is null)
            return null;
        var x = solver.Positions();
        var result = new Vector3D[bound.Length];
        for (var i = 0; i < bound.Length; i++)
        {
            var (e, at) = bound[i];
            for (var a = 0; a < 8; a++)
            {
                var s = Corner(a);
                result[i] += x[cells[8 * e + a]] * ((1 + s.X * at.X) * (1 + s.Y * at.Y) * (1 + s.Z * at.Z) / 8);
            }
        }
        return new(layout, result);
    }

    public void Dispose() => solver.Dispose();
}
