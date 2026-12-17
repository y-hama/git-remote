using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;
using Env3D.Simulation.Modules;

namespace Env3D.Simulation.Tests;

public class DiagnosticsTests
{
    private static SceneDocument Scene()
    {
        var s = new SceneDocument();
        s.Settings.BaseDt = 0.01;
        var e = new EntityDocument { Id = new EntityId(1), Name = "a", Transform = Transform.Identity };
        e.SetComponent("LinearMotion", new LinearMotionComponent { Velocity = new Vec3d(1, 0, 0) });
        s.Entities.Add(e);
        return s;
    }

    private static (SimulationHost, DiagnosticsHub, InvariantMonitor, ApproximationRegistry) Setup(LinearMotionModule m)
    {
        var h = new SimulationHost([m]);
        var hub = new DiagnosticsHub();
        var mon = new InvariantMonitor(h, hub);
        var apx = new ApproximationRegistry(h, hub);
        h.Load(Scene());
        return (h, hub, mon, apx);
    }

    [Fact]
    public void NoDrift_NoNotification()
    {
        var (h, hub, mon, _) = Setup(new LinearMotionModule());
        h.StepFrames(100);
        Assert.Empty(hub.Recent);
        Assert.Single(mon.Tracks);
        Assert.Equal(0.5, mon.Tracks[0].Baseline);
        Assert.Equal(10, mon.Tracks[0].History.Count);   // 10 ステップごと
        h.Dispose();
    }

    [Fact]
    public void SmallDrift_Notice_ThenWarning_EachOnce()
    {
        // 1 ステップあたり 1e-7 の速度ずれ → エネルギーは約 2e-7/ステップ
        var (h, hub, mon, _) = Setup(new LinearMotionModule { Drift = 1e-7 });
        h.StepFrames(9);
        Assert.Empty(hub.Recent);                         // 判定は 10 ステップごと
        h.StepFrames(1);                                  // 相対誤差 約 2e-6 ≥ 1e-6
        var notice = Assert.Single(hub.Recent);
        Assert.Equal(Severity.Notice, notice.Severity);
        Assert.Equal("invariant:linear.energy", notice.Source);
        h.StepFrames(100);
        Assert.Single(hub.Recent);                        // 同じ水準は繰り返さない
        h.StepFrames(10000);
        Assert.Equal(2, hub.Recent.Count);
        Assert.Equal(Severity.Warning, hub.Recent[1].Severity);
        Assert.True(mon.Tracks[0].MaxError >= 1e-3);
        h.Reset();
        Assert.Equal(Severity.Info, mon.Tracks[0].Level);
        h.Dispose();
    }

    [Fact]
    public void ThresholdsFromSceneSettings()
    {
        var m = new LinearMotionModule { Drift = 1e-7 };
        using var h = new SimulationHost([m]);
        var hub = new DiagnosticsHub();
        var mon = new InvariantMonitor(h, hub);
        var s = Scene(); s.Settings.NoticeThreshold = 1e-2; s.Settings.WarningThreshold = 1e-1;
        h.Load(s);
        h.StepFrames(1000);
        Assert.Empty(hub.Recent);
        Assert.Equal(1e-2, mon.NoticeThreshold);
    }

    [Fact]
    public void RelativeError_Kinds()
    {
        Assert.Equal(0.1, InvariantMonitor.RelativeError(InvariantKind.Conserved, 1.1, 1.0, 0), 12);
        Assert.Equal(0.01, InvariantMonitor.RelativeError(InvariantKind.Balance, 1.1, 1.0, 10), 12);
        Assert.Equal(0.5, InvariantMonitor.RelativeError(InvariantKind.Constraint, -1, 0, 2), 12);
        Assert.Equal(double.PositiveInfinity, InvariantMonitor.RelativeError(InvariantKind.Conserved, double.NaN, 1, 1));
        Assert.Equal(0, InvariantMonitor.RelativeError(InvariantKind.Conserved, 0, 0, 0));
    }

    [Fact]
    public void Approximation_OutOfRange_Warns_AndRecovers()
    {
        var m = new LinearMotionModule { SpeedLimit = 1.5 };
        var (h, hub, _, apx) = Setup(m);
        Assert.Contains(apx.Active, e => e.Descriptor.Key == "test.slow");
        var extra = apx.Register("renderer", new ApproximationDescriptor("render.thin", "薄レンズ", "", "常に"));
        Assert.Equal(2, apx.Active.Count);
        h.StepFrames(10);
        Assert.Empty(hub.Recent);
        var lin = (LinearMotionModule.State)h.State!.Modules[new ModuleId("linear")];
        lin.Vel[0] = new Vec3d(2, 0, 0);
        h.StepFrames(10);
        // 速度を書き換えたのでエネルギーの警告も出る。近似の通知だけを見る
        List<DiagnosticsEvent> Apx() => hub.Recent.Where(e => e.Source.StartsWith("approximation:")).ToList();
        var w = Assert.Single(Apx());
        Assert.Equal(Severity.Warning, w.Severity);
        Assert.Equal([new EntityId(1)], w.EntityIds);
        lin.Vel[0] = new Vec3d(1, 0, 0);
        h.StepFrames(10);
        Assert.Equal(Severity.Info, Apx()[1].Severity);
        apx.Unregister(extra);
        Assert.Single(apx.Active);
        h.Dispose();
    }
}
