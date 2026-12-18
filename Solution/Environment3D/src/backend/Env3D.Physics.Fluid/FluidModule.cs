using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Fluid.Sph;
using Env3D.Simulation.Modules;

namespace Env3D.Physics.Fluid;

/// <summary>流体力学 (設計 09)。S09-T02: DFSPH の液体と、固定物 (PhysicalMaterial.fixed の box・sphere と plane) の境界粒子。</summary>
public sealed class FluidModule : IPhysicsModule
{
    public static readonly ModuleId ModuleIdValue = new("fluid");
    public ModuleId Id => ModuleIdValue;
    public string DisplayName => "流体力学";
    public IReadOnlyList<IComponentSchema> Components => [FluidVolumeComponent.Schema];
    public IReadOnlyList<ModuleId> DependsOn => [];
    /// <summary>流体の近似 (S13-T07。S09-T08 で監視量とあわせて見直す)。液体のあるシーンでだけ一覧に出る。</summary>
    public IReadOnlyList<ApproximationDescriptor> Approximations { get; } =
    [
        new("fluid.weakCompressibility", "液体の圧縮 (DFSPH)", "非圧縮の液体を、密度の誤差が許容値以下になるまでの反復で近似する",
            "平均の密度誤差 ≤ 0.1%、発散の誤差 ≤ 0.1%",
            null, s => s is FluidState { Solver: not null }),
        new("fluid.noMovingSolids", "動く物体と流体の連成なし", "流体は固定物 (平面・固定した箱・球) だけを避ける。動く物体とは力をやり取りしない (S09-T03 で連成する)",
            "流体のあるシーンに動く物体がない",
            s => s is FluidState { MovingBodies: > 0 } f ? ValidityResult.Out($"動く物体 {f.MovingBodies} 個は流体と力をやり取りしません") : ValidityResult.Ok,
            s => s is FluidState { Solver: not null }),
    ];
    public IRenderContributor? Render => null;
    public IReadOnlyList<ICommandHandler> CommandHandlers => [];
    public IModuleState Compile(SceneDocument scene, ModuleContext ctx)
    {
        var st = FluidState.Build(scene);
        st.MovingBodies = scene.Entities.Count(e => e.Components.ContainsKey("Body"));   // 物体モジュールの Body (S13-T07、近似の表示用)
        return st;
    }
    public IModuleStepper CreateStepper(ModuleContext ctx) => new FluidStepper(ctx.Scene.Settings.Gravity);
    public IReadOnlyList<IInvariant> Invariants(IModuleState s) => [];
}

public sealed class FluidState : IModuleState, IParticleState, IIntegratingState, IQuantityState, IParticleQuantityState
{
    public sealed record Volume(EntityId Entity, int Start, int Count);
    public ModuleId Module => FluidModule.ModuleIdValue;
    public Volume[] Volumes = [];
    /// <summary>液体がなければ null。</summary>
    public DfsphSolver? Solver;
    public double Time;
    /// <summary>シーンの動く物体の数 (まだ流体と連成しないことの表示用、S13-T07)。</summary>
    public int MovingBodies;
    /// <summary>固定物の形 (粒子を中へ入れない)。</summary>
    public SolidShape[] Solids = [];

    public readonly record struct SolidShape(string Kind, Vec3d Center, Quatd Rotation, Vec3d Half);

    private static SolidShape[] SolidsOf(SceneDocument scene)
    {
        var list = new List<SolidShape>();
        foreach (var e in scene.Entities)
        {
            if (e.GetComponent<ShapeComponent>(CommonComponents.Shape) is not { } shape) continue;
            var pm = e.GetComponent<PhysicalMaterialComponent>(CommonComponents.PhysicalMaterial);
            if (shape.Kind != "plane" && pm is not { Fixed: true }) continue;
            var w = SceneGraph.WorldTransform(scene, e);
            switch (shape.Kind)
            {
                case "plane": list.Add(new("plane", w.Position, w.Rotation, Vec3d.Zero)); break;
                case "box": list.Add(new("box", w.Position, w.Rotation, new Vec3d(shape.HalfExtents.X * Math.Abs(w.Scale.X), shape.HalfExtents.Y * Math.Abs(w.Scale.Y), shape.HalfExtents.Z * Math.Abs(w.Scale.Z)))); break;
                case "sphere": list.Add(new("sphere", w.Position, w.Rotation, new Vec3d(1, 1, 1) * shape.Radius * Math.Abs(w.Scale.X))); break;
            }
        }
        return [.. list];
    }

    /// <summary>固体の中の粒子を一番近い表面へ戻し、内向きの速度を消す。</summary>
    public void KeepOutOfSolids(Vec3d[] x, Vec3d[] v)
    {
        if (Solids.Length == 0) return;
        Parallel.For(0, x.Length, i =>
        {
            foreach (var s in Solids)
            {
                Vec3d n; double depth;
                var r = s.Rotation.Conjugate.Rotate(x[i] - s.Center);
                switch (s.Kind)
                {
                    case "plane":
                        if (r.Y >= 0) continue;
                        depth = -r.Y; n = new Vec3d(0, 1, 0); break;
                    case "sphere":
                        double l = r.Length;
                        if (l >= s.Half.X || l == 0) continue;
                        depth = s.Half.X - l; n = r / l; break;
                    default:
                        double dx = s.Half.X - Math.Abs(r.X), dy = s.Half.Y - Math.Abs(r.Y), dz = s.Half.Z - Math.Abs(r.Z);
                        if (dx <= 0 || dy <= 0 || dz <= 0) continue;
                        if (dx <= dy && dx <= dz) { depth = dx; n = new Vec3d(Math.Sign(r.X), 0, 0); }
                        else if (dy <= dz) { depth = dy; n = new Vec3d(0, Math.Sign(r.Y), 0); }
                        else { depth = dz; n = new Vec3d(0, 0, Math.Sign(r.Z)); }
                        break;
                }
                var nw = s.Rotation.Rotate(n);
                x[i] += depth * nw;
                double vn = Vec3d.Dot(v[i], nw);
                if (vn < 0) v[i] -= vn * nw;
            }
        });
    }

    public IReadOnlyList<EntityId> Entities => [.. Volumes.Select(v => v.Entity)];
    public IEnumerable<EntityId> IntegratedEntities => Volumes.Select(v => v.Entity);

    public static readonly IReadOnlyList<QuantityInfo> QuantityList = [new("speed", "速さ", "m/s"), new("fluid.pressure", "圧力", "Pa")];
    public IReadOnlyList<QuantityInfo> Quantities => Solver is null ? [] : QuantityList;
    public void ReadQuantity(string key, Action<EntityId, double> perBody, Action<EntityId, double[]> perSurfaceVertex) { }
    public void ReadParticleQuantity(string key, Action<EntityId, double[]> perParticle)
    {
        if (Solver is not { } s || key is not ("speed" or "fluid.pressure")) return;
        foreach (var v in Volumes)
        {
            var a = new double[v.Count];
            for (int k = 0; k < v.Count; k++) a[k] = key == "speed" ? s.V[v.Start + k].Length : s.Pressure[v.Start + k];
            perParticle(v.Entity, a);
        }
    }

    public void ReadParticles(Action<EntityId, Vec3d[], double> sink)
    {
        if (Solver is not { } s) return;
        foreach (var v in Volumes) sink(v.Entity, s.X.AsSpan(v.Start, v.Count).ToArray(), 0.5 * s.Spacing);
    }

    /// <summary>形状の内側の格子点 (局所の座標で間隔 d、面から d/2 内側から)。filter は局所の座標の点を残すか。</summary>
    internal static IEnumerable<Vec3d> FillShape(ShapeComponent shape, Transform w, double d, Func<Vec3d, Vec3d, bool>? keep = null)
    {
        var half = shape.Kind switch
        {
            "box" => new Vec3d(shape.HalfExtents.X * Math.Abs(w.Scale.X), shape.HalfExtents.Y * Math.Abs(w.Scale.Y), shape.HalfExtents.Z * Math.Abs(w.Scale.Z)),
            "sphere" => new Vec3d(1, 1, 1) * shape.Radius * Math.Abs(w.Scale.X),
            _ => throw new InvalidOperationException($"液体・境界の形状は box と sphere です ({shape.Kind})"),
        };
        int nx = Math.Max(1, (int)Math.Floor(2 * half.X / d)), ny = Math.Max(1, (int)Math.Floor(2 * half.Y / d)), nz = Math.Max(1, (int)Math.Floor(2 * half.Z / d));
        var o = new Vec3d(-nx * d / 2, -ny * d / 2, -nz * d / 2);
        for (int k = 0; k < nz; k++)
            for (int j = 0; j < ny; j++)
                for (int i = 0; i < nx; i++)
                {
                    var p = o + new Vec3d((i + 0.5) * d, (j + 0.5) * d, (k + 0.5) * d);
                    if (shape.Kind == "sphere" && p.Length > half.X - 0.5 * d + 1e-12) continue;
                    if (keep is not null && !keep(p, half)) continue;
                    yield return w.Position + w.Rotation.Rotate(p);
                }
    }

    public static FluidState Build(SceneDocument scene)
    {
        var st = new FluidState();
        var xs = new List<Vec3d>(); var vols = new List<Volume>(); var vel = new List<Vec3d>();
        double? spacing = null, rho = null, nu = null;
        foreach (var e in scene.Entities)
        {
            if (e.GetComponent<FluidVolumeComponent>(FluidVolumeComponent.Name) is not { } fv) continue;
            var shape = e.GetComponent<ShapeComponent>(CommonComponents.Shape) ?? throw new InvalidOperationException($"液体 \"{e.Name}\" に形状 (box・sphere) がありません");
            if (!(fv.Spacing > 0)) throw new InvalidOperationException($"液体 \"{e.Name}\" の粒子の間隔が正しくありません");
            var (r, n) = fv.Properties();
            if (spacing is { } s0 && (Math.Abs(s0 - fv.Spacing) > 1e-12 * s0 || rho != r || nu != n))
                throw new InvalidOperationException($"液体 \"{e.Name}\": シーンの液体はすべて同じ種類・同じ粒子の間隔にしてください (S09-T02)");
            spacing = fv.Spacing; rho = r; nu = n;
            int start = xs.Count;
            xs.AddRange(FillShape(shape, SceneGraph.WorldTransform(scene, e), fv.Spacing));
            for (int k = start; k < xs.Count; k++) vel.Add(fv.Velocity);
            vols.Add(new Volume(e.Id, start, xs.Count - start));
        }
        st.Volumes = [.. vols];
        if (spacing is not { } d || xs.Count == 0) return st;
        var bx = Boundary(scene, d, xs);
        st.Solver = DfsphSolver.Create([.. xs], d, rho!.Value, nu!.Value, scene.Settings.Gravity, bx);
        st.Solids = SolidsOf(scene);
        st.Solver.Constrain = st.KeepOutOfSolids;
        for (int i = 0; i < vel.Count; i++) st.Solver.V[i] = vel[i];
        return st;
    }

    /// <summary>
    /// 固定物の境界粒子 (流体と同じ間隔で、表面から内側へ 2 層: 核関数の半径 2d に届く)。
    /// box・sphere は形状の内側の格子点のうち表面から 2d 以内。plane は液体の範囲 (核関数の半径の 4 倍だけ広げる) を覆う正方形の 2 層。
    /// </summary>
    private static Vec3d[] Boundary(SceneDocument scene, double d, List<Vec3d> fluid)
    {
        var b = new List<Vec3d>();
        var min = fluid.Aggregate((a, c) => new Vec3d(Math.Min(a.X, c.X), Math.Min(a.Y, c.Y), Math.Min(a.Z, c.Z)));
        var max = fluid.Aggregate((a, c) => new Vec3d(Math.Max(a.X, c.X), Math.Max(a.Y, c.Y), Math.Max(a.Z, c.Z)));
        foreach (var e in scene.Entities)
        {
            if (e.GetComponent<ShapeComponent>(CommonComponents.Shape) is not { } shape) continue;
            var pm = e.GetComponent<PhysicalMaterialComponent>(CommonComponents.PhysicalMaterial);
            if (shape.Kind != "plane" && pm is not { Fixed: true }) continue;
            var w = SceneGraph.WorldTransform(scene, e);
            if (shape.Kind == "plane")
            {
                var nrm = w.Rotation.Rotate(new Vec3d(0, 1, 0));
                var t1 = Math.Abs(nrm.X) < 0.9 ? Vec3d.Cross(nrm, new Vec3d(1, 0, 0)).Normalized() : Vec3d.Cross(nrm, new Vec3d(0, 0, 1)).Normalized();
                var t2 = Vec3d.Cross(nrm, t1);
                var c = 0.5 * (min + max);
                double ext = 0.5 * (max - min).Length + 8 * d;
                // 平面上の格子の原点は平面の位置に合わせる (決定的)
                var c0 = c - Vec3d.Dot(c - w.Position, nrm) * nrm;
                double a0 = Math.Round(Vec3d.Dot(c0 - w.Position, t1) / d) * d, b0 = Math.Round(Vec3d.Dot(c0 - w.Position, t2) / d) * d;
                int m = (int)Math.Ceiling(ext / d);
                for (int layer = 0; layer < 2; layer++)
                    for (int i = -m; i <= m; i++)
                        for (int j = -m; j <= m; j++)
                            b.Add(w.Position + (a0 + i * d) * t1 + (b0 + j * d) * t2 - (layer + 0.5) * d * nrm);
                continue;
            }
            if (shape.Kind is not ("box" or "sphere")) continue;
            b.AddRange(FillShape(shape, w, d, (p, half) => shape.Kind == "sphere"
                ? half.X - p.Length < 2 * d
                : Math.Min(Math.Min(half.X - Math.Abs(p.X), half.Y - Math.Abs(p.Y)), half.Z - Math.Abs(p.Z)) < 2 * d));
        }
        return [.. b];
    }

    public void CopyTo(IModuleState destination)
    {
        var d = (FluidState)destination;
        d.Volumes = Volumes; d.Time = Time; d.MovingBodies = MovingBodies;
        if (Solver is null) { d.Solver = null; return; }
        d.Solver ??= new DfsphSolver();
        d.Solver.X = (Vec3d[])Solver.X.Clone(); d.Solver.V = (Vec3d[])Solver.V.Clone();
        d.Solver.Pressure = (double[])Solver.Pressure.Clone(); d.Solver.Spacing = Solver.Spacing;
    }

    public IModuleState CreateEmptyLike() => new FluidState();

    public void WriteSnapshot(ISnapshotWriter w)
    {
        if (Solver is not { } s) return;
        var a = new double[s.Count * 6];
        for (int i = 0; i < s.Count; i++)
        {
            a[6 * i] = s.X[i].X; a[6 * i + 1] = s.X[i].Y; a[6 * i + 2] = s.X[i].Z;
            a[6 * i + 3] = s.V[i].X; a[6 * i + 4] = s.V[i].Y; a[6 * i + 5] = s.V[i].Z;
        }
        w.Write("fluid", a);
        w.Write("fluid.time", [Time]);
    }

    public void ReadSnapshot(ISnapshotReader r)
    {
        if (Solver is not { } s) return;
        var a = r.ReadDoubles("fluid");
        if (a.Length != s.Count * 6) throw new InvalidDataException("液体の粒子の数がシーンと合いません");
        for (int i = 0; i < s.Count; i++)
        {
            s.X[i] = new Vec3d(a[6 * i], a[6 * i + 1], a[6 * i + 2]);
            s.V[i] = new Vec3d(a[6 * i + 3], a[6 * i + 4], a[6 * i + 5]);
        }
        Time = r.ReadDoubles("fluid.time")[0];
        s.UpdateNeighbors();
    }

    public void Dispose() { }
}

internal sealed class FluidStepper(Vec3d gravity) : IModuleStepper
{
    public double MaxStableDt(IModuleState s) => ((FluidState)s).Solver?.MaxStableDt() ?? double.PositiveInfinity;

    public void Step(IModuleState s, StepContext ctx)
    {
        var f = (FluidState)s;
        if (f.Solver is not { } sol) return;
        sol.Gravity = ctx.Environment?.Gravity ?? gravity;
        sol.Step(ctx.Dt);
        f.Time += ctx.Dt;
    }
}
