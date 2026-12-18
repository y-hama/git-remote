using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Simulation.Control;
using Env3D.Simulation.Modules;

namespace Env3D.Simulation.Tests;

public class SimulationHostTests
{
    private static SceneDocument Scene(double vx = 1.0)
    {
        var s = new SceneDocument();
        s.Settings.BaseDt = 0.01;
        var e = new EntityDocument { Id = new EntityId(1), Name = "a", Transform = Transform.Identity };
        e.SetComponent("LinearMotion", new LinearMotionComponent { Velocity = new Vec3d(vx, 0, 0) });
        s.Entities.Add(e);
        return s;
    }

    private static LinearMotionModule.State Lin(SimulationHost h) => (LinearMotionModule.State)h.State!.Modules[new ModuleId("linear")];

    [Fact]
    public void StateTransitions()
    {
        using var h = new SimulationHost([new LinearMotionModule()]);
        Assert.Equal(SimStatus.Empty, h.Status);
        Assert.Throws<InvalidOperationException>(() => h.Play(false));
        h.Load(Scene());
        Assert.Equal(SimStatus.Ready, h.Status);
        h.StepFrames(10);
        Assert.Equal(SimStatus.Paused, h.Status);
        Assert.Equal(10, h.Step.Value);
        Assert.Equal(0.1, Lin(h).Pos[0].X, 12);
        h.Play(false);
        Assert.Equal(SimStatus.Running, h.Status);
        Assert.Throws<InvalidOperationException>(() => h.StepFrames());
        Assert.Throws<InvalidOperationException>(() => h.CommitEdit(Scene()));
        h.Pause();
        Assert.Equal(SimStatus.Paused, h.Status);
        h.EnterExclusive(SimStatus.Exporting);
        Assert.Throws<InvalidOperationException>(() => h.Play(false));
        h.ExitExclusive();
        h.Reset();
        Assert.Equal(SimStatus.Ready, h.Status);
        Assert.Equal(0, h.Step.Value);
        Assert.Equal(0.0, Lin(h).Pos[0].X);
        h.CommitEdit(Scene(2.0));
        h.StepFrames(1);
        Assert.Equal(0.02, Lin(h).Pos[0].X, 12);
    }

    [Fact]
    public void FaultOnDivergence_ThenResetRecovers()
    {
        using var h = new SimulationHost([new LinearMotionModule()]);
        h.Load(Scene());
        h.Enqueue(new Cmd(true, () => Lin(h).Vel[0] = new Vec3d(double.NaN, 0, 0)));
        h.StepFrames(3);
        Assert.Equal(SimStatus.Faulted, h.Status);
        Assert.Contains("発散", h.FaultMessage);
        Assert.Throws<InvalidOperationException>(() => h.Play(false));
        h.Reset();
        Assert.Equal(SimStatus.Ready, h.Status);
        Assert.Null(h.FaultMessage);
    }

    [Fact]
    public void OwnershipViolationFaults()
    {
        // 同じエンティティを 2 つのモジュールが積分 → コンパイル時に例外
        using var h = new SimulationHost([new LinearMotionModule("linear"), new LinearMotionModule("linear2")]);
        Assert.Throws<InvalidOperationException>(() => h.Load(Scene()));

        var verify = new IntegrationOwnership();
        verify.Assign(new EntityId(1), new ModuleId("a"));
        Assert.Single(verify.Verify([(new ModuleId("a"), Array.Empty<EntityId>())]));
        Assert.Empty(verify.Verify([(new ModuleId("a"), new[] { new EntityId(1) })]));
        verify.Transfer(new EntityId(1), new ModuleId("a"), new ModuleId("b"));
        Assert.Single(verify.Verify([(new ModuleId("a"), new[] { new EntityId(1) })]));
    }

    [Fact]
    public void DtIsMinOfBaseAndStability()
    {
        using var h = new SimulationHost([new LinearMotionModule(maxDt: 0.004)]);
        h.Load(Scene());
        h.StepFrames(5);
        Assert.Equal(0.02, h.Time, 12);
    }

    [Fact]
    public void TopologicalOrder_DependsThenOrdinal()
    {
        var order = SimulationHost.TopologicalOrder([
            new LinearMotionModule("c"), new LinearMotionModule("a", dependsOn: "c"), new LinearMotionModule("b")]);
        Assert.Equal(["b", "c", "a"], order.Select(m => m.Id.Value));
        Assert.Throws<InvalidOperationException>(() => SimulationHost.TopologicalOrder([
            new LinearMotionModule("x", dependsOn: "y"), new LinearMotionModule("y", dependsOn: "x")]));
    }

    [Fact]
    public void StateForcesSumDeterministically_AndAccumulatorLagsOneStep()
    {
        var lin = new LinearMotionModule();
        using var h = new SimulationHost([lin, new ConstantForceModule("f2", new Vec3d(0, 2, 0)), new ConstantForceModule("f1", new Vec3d(0, 1, 0))]);
        h.Load(Scene(0));
        Assert.Equal(["f1", "f2"], h.State!.Modules.Values.OfType<IConstantForceState>().Select(s => ((IModuleState)s).Module.Value));
        var id = new EntityId(1);
        int step = 0;
        lin.OnStep = ctx => { if (step++ == 0) ctx.Accumulated.AddNext(id, new Vec3d(0, 0, 100)); };
        h.StepFrames(1);
        Assert.Equal(0.0, Lin(h).Vel[0].Z);              // 書いたステップではまだ効かない
        Assert.Equal(3 * 0.01, Lin(h).Vel[0].Y, 12);
        h.StepFrames(1);
        Assert.Equal(100 * 0.01, Lin(h).Vel[0].Z, 12);   // 次のステップで効く
        h.StepFrames(1);
        Assert.Equal(100 * 0.01, Lin(h).Vel[0].Z, 12);   // その次は消える
    }

    /// <summary>
    /// S13-T08: 連成はステップの初めの写しで読むので、モジュールの実行順 (ModuleId の順) を入れ替えても結果が同じ。
    /// 2 つの点電荷を、名前の順が逆になるように持ち替えて進めると、同じ電荷はビットまで同じ位置に来る。
    /// </summary>
    [Fact]
    public void Coupling_DoesNotDependOnModuleOrder()
    {
        (Vec3d A, Vec3d B) Run(bool swap)
        {
            var a = new ChargePointModule(swap ? "z" : "a", new Vec3d(-1, 0.2, 0), 1.0, 1.0);
            var b = new ChargePointModule(swap ? "a" : "z", new Vec3d(1, 0, 0), 2.0, 3.0);
            using var h = new SimulationHost([a, b]);
            h.Load(Scene(0));
            h.StepFrames(50);
            return (((ChargePointModule.State)h.State!.Modules[a.Id]).X, ((ChargePointModule.State)h.State!.Modules[b.Id]).X);
        }
        var r1 = Run(false); var r2 = Run(true);
        Assert.Equal(r1.A, r2.A);
        Assert.Equal(r1.B, r2.B);
        Assert.True(r1.A.X < -1 && r1.B.X > 1);   // 反発している
    }

    private sealed class Cmd(bool physics, Action a) : ISimCommand
    {
        public string Type => "Test";
        public bool AffectsPhysics => physics;
        public void Apply(SimulationState s, CommandContext c) => a();
        public System.Text.Json.JsonElement SerializePayload() => default;
    }

    private sealed class Rec : ICommandRecorder
    {
        public List<(StepIndex, ISimCommand)> Items { get; } = [];
        public void Record(StepIndex step, double time, ISimCommand c) => Items.Add((step, c));
    }

    [Fact]
    public void CommandsAppliedAtStepStart_AndPhysicsOnesRecorded()
    {
        using var h = new SimulationHost([new LinearMotionModule()]) { Recorder = new Rec() };
        h.Load(Scene());
        h.StepFrames(2);
        int applied = 0;
        h.Enqueue(new Cmd(true, () => applied++));  // Recorder はテスト用 (中身は使わない)
        h.Enqueue(new Cmd(false, () => applied++));
        Assert.Equal(0, applied);
        h.StepFrames(1);
        Assert.Equal(2, applied);
        var rec = (Rec)h.Recorder!;
        Assert.Single(rec.Items);
        Assert.Equal(2, rec.Items[0].Item1.Value);
    }

    [Fact]
    public void RunFrame_FollowsRealTimeTimesScale()
    {
        double now = 0;
        using var h = new SimulationHost([new LinearMotionModule()], clock: () => now);
        h.Load(Scene());
        h.TimeScale.Requested = 2.0;
        h.Play(false);
        int steps = h.RunFrame(0.05);   // 0.05 s × 2 = 0.1 s → 10 ステップ
        Assert.Equal(10, steps);
        Assert.Equal(0.1, h.Time, 9);
        Assert.Equal(2.0, h.TimeScale.Effective);
    }

    [Fact]
    public void RunFrame_ReducesScaleWhenTooSlow_AndWarns()
    {
        double now = 0;
        var lin = new LinearMotionModule { OnStep = _ => now += 0.01 };   // 1 ステップに実時間 10 ms かかる
        using var h = new SimulationHost([lin], clock: () => now);
        var s = Scene(); s.Settings.BaseDt = 0.001;
        h.Load(s);
        int changes = 0;
        h.TimeScale.Changed += _ => changes++;
        h.Play(false);
        for (int i = 0; i < 20; i++) h.RunFrame(1.0 / 60);
        Assert.True(changes > 0);
        Assert.True(h.TimeScale.IsReduced);
        // 1 ステップ 10 ms → 1/60 s に 1〜2 ステップしか進めない。実効倍率は 0.1 程度以下
        Assert.True(h.TimeScale.Effective < 0.2, $"{h.TimeScale.Effective}");
        Assert.True(h.TimeScale.IsTooHeavy);
    }

    [Fact]
    public void TimeScaleController_RecoversWhenLoadDrops()
    {
        var c = new TimeScaleController { Requested = 1.0 };
        c.Report(0.032, 0.016);
        Assert.True(c.Effective < 0.5);
        for (int i = 0; i < 100; i++) c.Report(0.001, 0.016);
        Assert.Equal(1.0, c.Effective);
        Assert.False(c.IsReduced);
    }

    [Fact]
    public void BackgroundThread_PlayPause()
    {
        using var h = new SimulationHost([new LinearMotionModule()]);
        h.Load(Scene());
        h.Play();
        Thread.Sleep(200);
        h.Pause();
        Assert.Equal(SimStatus.Paused, h.Status);
        Assert.True(h.Step.Value > 0);
        long step = h.Step.Value;
        Thread.Sleep(50);
        Assert.Equal(step, h.Step.Value);
    }
}
