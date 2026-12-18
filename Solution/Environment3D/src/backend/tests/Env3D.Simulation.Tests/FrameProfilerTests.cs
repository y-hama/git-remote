using Env3D.Core.Scene;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;

namespace Env3D.Simulation.Tests;

/// <summary>S13-T01: 1 フレームの処理時間の内訳。</summary>
public sealed class FrameProfilerTests
{
    [Fact]
    public void StepFrames_RecordsBreakdownPerModule()
    {
        using var h = new SimulationHost([new LinearMotionModule()]);
        int published = 0;
        h.Published += _ => published++;
        h.Load(new SceneDocument());
        Assert.Equal(FrameTimings.Empty, h.Profiler.Current);   // 読み込みで集計は空に戻る
        h.StepFrames(5);
        var t = h.Profiler.Current;
        Assert.Equal(5, t.StepsPerFrame);
        Assert.Contains(t.Modules, m => m.Module == "linear");
        Assert.Contains(t.Modules, m => m.Module == "environment");
        Assert.True(t.FrameMs >= t.PhysicsMs + t.MonitorMs + t.PublishMs - 1e-9);
        Assert.Equal(t.FrameMs, t.FrameMaxMs);
        var tot = h.Profiler.Totals;
        Assert.Equal(1, tot.Frames);
        Assert.Equal(5, tot.Steps);
        h.Reset();
        Assert.Equal(0, h.Profiler.Totals.Frames);
    }

    [Fact]
    public void RunFrame_CountsOnlyRunningFrames()
    {
        double now = 0;
        using var h = new SimulationHost([new LinearMotionModule(maxDt: 0.004)], clock: () => now);
        h.Load(new SceneDocument());
        h.Play(startThread: false);
        h.RunFrame(1.0 / 60);
        h.RunFrame(1.0 / 60);
        h.Pause();
        h.RunFrame(1.0 / 60);   // 止まっている間は数えない
        Assert.Equal(2, h.Profiler.Totals.Frames);
        Assert.True(h.Profiler.Totals.Steps >= 2);
    }
}
