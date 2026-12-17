using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Simulation.Control;
using Env3D.Simulation.Modules;
using Env3D.Simulation.Persistence;
using Env3D.Validation.Tests.Bodies;

namespace Env3D.Validation.Tests.Classical;

/// <summary>精密再計算 (設計 06 §6.3、V06-9)。</summary>
public sealed class RecomputeTests
{
    private static EntityDocument Ball(long id, string name, Vec3d pos, double mass, Vec3d vel)
    {
        var e = new EntityDocument { Id = new EntityId(id), Name = name, Transform = new Transform(pos, Quatd.Identity, new Vec3d(1, 1, 1)) };
        e.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 0.01 });
        e.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Mass = mass });
        e.SetComponent(BodyComponent.Name, new BodyComponent { Kind = "rigid", Velocity = vel });
        return e;
    }

    private static SceneDocument Gravity(double dt, params EntityDocument[] bodies)
    {
        var s = new SceneDocument();
        s.Settings.BaseDt = dt;
        s.Settings.Gravity = Vec3d.Zero;
        s.Settings.MutualGravity = true;
        s.Settings.GravitationalConstant = 1;
        s.Settings.IntegrationRoute = "conservative";
        s.Entities.AddRange(bodies);
        return s;
    }

    private static (SimulationHost Host, RunLog Log, List<IPhysicsModule> Modules) Start(SceneDocument scene, long steps)
    {
        var modules = new List<IPhysicsModule> { new BodiesModule() };
        var host = new SimulationHost(modules);
        var log = new RunLog(host);
        host.Load(scene);
        host.StepFrames((int)steps);
        return (host, log, modules);
    }

    /// <summary>V06-9 (規則的な系): 2 体の円軌道。刻みを 1/4 にした再計算と画面の状態の差が系の大きさの 1e-6 以内で、警告は出ない。</summary>
    [Fact]
    public void V06_9_TwoBody_AgreesWithin1e6()
    {
        // 質量 1 と 1、間隔 1、G = 1: 円軌道の角速度 √2、周期 2π/√2 ≈ 4.44
        double w = Math.Sqrt(2);
        var scene = Gravity(5e-4,
            Ball(1, "A", new Vec3d(-0.5, 0, 0), 1, new Vec3d(0, 0, -0.5 * w)),
            Ball(2, "B", new Vec3d(0.5, 0, 0), 1, new Vec3d(0, 0, 0.5 * w)));
        var (host, log, modules) = Start(scene, 8880);   // ほぼ 1 周 (速度ベルレは 2 次なので、刻み 5e-4 で差はおよそ 5e-7)
        using var _ = host;
        using var re = Recomputation.Run(log.Snapshot()!, modules, null, new Refinement(4), host);
        var r = re.Result;
        Assert.Equal(2, r.Compared);
        Assert.Equal(host.Time, r.ReachedTime, 9);
        Assert.Equal(4 * host.Step.Value, r.Steps);
        Assert.True(r.RelativeDiff < 1e-6, $"差が大きい: {r.RelativeDiff:E2} (位置 {r.MaxPositionDiff:E2} m)");
        Assert.True(r.RelativeDiff > 0, "再計算で刻みが細かくなっていない");
        Assert.False(r.Warning);
    }

    /// <summary>V06-9 (カオス的な系): ピタゴラスの 3 体問題 (質量 3, 4, 5 を 3-4-5 の三角形の頂点に静止)。近接遭遇でずれが育ち、警告が出る。</summary>
    [Fact]
    public void V06_9_ChaoticThreeBody_Warns()
    {
        var scene = Gravity(1e-3,
            Ball(1, "3", new Vec3d(1, 3, 0), 3, Vec3d.Zero),
            Ball(2, "4", new Vec3d(-2, -1, 0), 4, Vec3d.Zero),
            Ball(3, "5", new Vec3d(1, -1, 0), 5, Vec3d.Zero));
        var (host, log, modules) = Start(scene, 30000);
        using var _ = host;
        var reports = new List<RecomputeProgress>();
        using var re = Recomputation.Run(log.Snapshot()!, modules, null, new Refinement(2), host, progress: new SyncProgress(reports));
        var r = re.Result;
        Assert.True(r.Warning, $"警告が出ない: {r.RelativeDiff:E2}");
        Assert.True(r.RelativeDiff > Recomputation.DefaultTolerance);
        Assert.Equal(1, reports[^1].Fraction);
    }

    /// <summary>操作 (つかむ) は記録した時刻に適用される。操作を除くと結果が大きく変わるので、適用されていることがわかる。</summary>
    [Fact]
    public void Commands_AppliedAtRecordedTime()
    {
        var modules = new List<IPhysicsModule> { new BodiesModule() };
        using var host = new SimulationHost(modules);
        var log = new RunLog(host);
        host.Load(DragTests.Scene());
        DragTests.Drive(host, 1, 0, 200);
        var run = log.Snapshot()!;
        Assert.All(run.Commands, c => Assert.Equal(c.Step * (1.0 / 240), c.Time!.Value, 12));

        using var with = Recomputation.Run(run, modules, null, new Refinement(2), host);
        // 古い記録 (時刻なし) はステップ × 基本刻みで同じ時刻になる
        var legacy = new Run { SceneJson = run.SceneJson, Commands = [.. run.Commands.Select(c => c with { Time = null })] };
        using var old = Recomputation.Run(legacy, modules, null, new Refinement(2), host);
        Assert.Equal(with.Result.MaxPositionDiff, old.Result.MaxPositionDiff);
        using var none = Recomputation.Run(new Run { SceneJson = run.SceneJson }, modules, null, new Refinement(2), host);
        Assert.True(with.Result.MaxPositionDiff < 0.1 * none.Result.MaxPositionDiff,
            $"操作ありの差 {with.Result.MaxPositionDiff:E2} / 操作なしの差 {none.Result.MaxPositionDiff:E2}");
    }

    [Fact]
    public void Cancel_And_InvalidFactor()
    {
        var (host, log, modules) = Start(Gravity(1e-3, Ball(1, "A", Vec3d.Zero, 1, new Vec3d(1, 0, 0))), 100);
        using var _ = host;
        Assert.Throws<ArgumentException>(() => Recomputation.Run(log.Snapshot()!, modules, null, new Refinement(3), host));
        using var cts = new CancellationTokenSource();
        cts.Cancel();
        Assert.ThrowsAny<OperationCanceledException>(() => Recomputation.Run(log.Snapshot()!, modules, null, new Refinement(2), host, cancel: cts.Token));
        Assert.NotNull(Recomputation.Estimate(host, new Refinement(2)));
        // ホストのモジュール一覧 (環境モジュールを含む) をそのまま渡せる
        using var re = Recomputation.Run(log.Snapshot()!, host.Modules, null, new Refinement(2), host);
        Assert.Equal(1, re.Result.Compared);
    }

    private sealed class SyncProgress(List<RecomputeProgress> list) : IProgress<RecomputeProgress>
    {
        public void Report(RecomputeProgress value) => list.Add(value);
    }
}
