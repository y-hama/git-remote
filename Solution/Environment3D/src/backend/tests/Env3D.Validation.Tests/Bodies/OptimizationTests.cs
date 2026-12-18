using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;

namespace Env3D.Validation.Tests.Bodies;

/// <summary>S13-T02/T04: 結果を変えない高速化 (めり込みの監視の絞り込み、万有引力の使い回し) が、元の計算と同じ値を返すこと。</summary>
public sealed class OptimizationTests
{
    private static SceneDocument Crowd(int n, int seed)
    {
        var rnd = new Random(seed);
        var s = new SceneDocument();
        s.Settings.Gravity = Vec3d.Zero;
        string[] kinds = ["box", "sphere", "capsule", "cylinder"];
        for (int i = 0; i < n; i++)
        {
            var e = new EntityDocument
            {
                Id = new EntityId(i + 1), Name = $"b{i}",
                Transform = new Transform(new Vec3d(rnd.NextDouble() * 4, rnd.NextDouble() * 2, rnd.NextDouble() * 4),
                    new Quatd(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble()).Normalized(), new Vec3d(1, 1, 1)),
            };
            string k = kinds[i % kinds.Length];
            double r = 0.1 + 0.2 * rnd.NextDouble();
            e.SetComponent(CommonComponents.Shape, k switch
            {
                "box" => new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(r, 0.5 * r, 1.5 * r) },
                "sphere" => new ShapeComponent { Kind = "sphere", Radius = r },
                "capsule" => new ShapeComponent { Kind = "capsule", Radius = 0.5 * r, HalfHeight = r },
                _ => new ShapeComponent { Kind = "cylinder", Radius = r, HalfHeight = 0.7 * r },
            });
            e.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent());
            e.SetComponent(BodyComponent.Name, new BodyComponent { Kind = "rigid" });
            s.Entities.Add(e);
        }
        var ground = new EntityDocument { Id = new EntityId(n + 1), Name = "床", Transform = new Transform(new Vec3d(0, 0.3, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
        ground.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "plane" });
        ground.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Fixed = true });
        s.Entities.Add(ground);
        return s;
    }

    /// <summary>元の総当たり (S05-T08 の実装そのまま)。</summary>
    private static double BruteForce(BodiesState b, (Vec3d P, double R)[][] features)
    {
        double worst = 0;
        double DepthAt(Vec3d w, double r, int self)
        {
            double d = 0;
            void Test(int id)
            {
                var shape = ContactSolver.Shape(b, id);
                if (!ShapeSdf.HasSdf(shape)) return;
                double dist = ShapeSdf.Distance(shape, ContactSolver.ToBody(b, id, w), out _) - r;
                if (-dist > d) d = -dist;
            }
            for (int j = 0; j < b.Statics.Count; j++) Test(-1 - j);
            for (int c = 0; c < b.Count; c++) if (c != self) Test(c);
            return d;
        }
        for (int i = 0; i < b.Count; i++)
            foreach (var (p, r) in features[i])
                worst = Math.Max(worst, DepthAt(b.Position[i] + b.Rotation[i].Rotate(p), r, i));
        return worst;
    }

    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    public void Penetration_SameAsBruteForce(int seed)
    {
        using var h = new SimulationHost([new BodiesModule()]);
        h.Load(Crowd(300, seed));
        var b = (BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue];
        var f = Enumerable.Range(0, b.Count).Select(i => ShapeSdf.Features(b.Shapes[i], b.Meshes[i])).ToArray();
        double fast = BodiesMonitoring.MaxPenetration(b, f), slow = BruteForce(b, f);
        Assert.True(slow > 0);   // 重なりがある配置で確かめる
        Assert.Equal(slow, fast);
    }

    [Fact]
    public void Gravity_ReusedOnlyForIdenticalPositions()
    {
        var s = Crowd(50, 7);
        s.Settings.MutualGravity = true;
        using var h = new SimulationHost([new BodiesModule()]);
        h.Load(s);
        var b = (BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue];
        Vec3d[] R1 = new Vec3d[b.Count], R2 = new Vec3d[b.Count], R3 = new Vec3d[b.Count];
        Gravitation.Accelerations(b, R1, [], []);
        var first = b.GravityCache!.Value.A;
        Gravitation.Accelerations(b, R2, [], []);
        Assert.Same(first, b.GravityCache!.Value.A);   // 同じ位置なら使い回す
        Assert.Equal(R1, R2);
        b.Position[3] += new Vec3d(1e-12, 0, 0);
        Gravitation.Accelerations(b, R3, [], []);
        Assert.NotSame(first, b.GravityCache!.Value.A);   // 少しでも動けば求め直す
        Assert.NotEqual(R1[0], R3[0]);
    }

    [Fact]
    public void MonitorInterval_WidensWhenMonitoringIsExpensive()
    {
        var s = Crowd(30, 5);
        s.Settings.Gravity = new Vec3d(0, -9.8, 0);
        using var h = new SimulationHost([new BodiesModule()]);
        var m = new InvariantMonitor(h, new DiagnosticsHub()) { CostBudget = 1e-9 };   // 実質どんな監視も重すぎる扱い
        h.Load(s);
        h.StepFrames(200);
        Assert.True(m.IntervalFactor > 1, $"{m.IntervalFactor}");
        Assert.True(m.IntervalFactor <= InvariantMonitor.MaxIntervalFactor);
        h.Reset();
        Assert.Equal(1, m.IntervalFactor);
    }
}
