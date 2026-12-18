using System.Diagnostics;
using Env3D.Core.Scene;
using Env3D.Rendering;
using Env3D.Server;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;

/// <summary>
/// B11 (S13-T01): サンプルのシーンをアプリと同じ組み立て (全モジュール・監視・近似・描画の準備) で動かし、1 フレームの内訳を測る。
/// 計算の部品ごとの計測 (B1〜B10) と違い、監視・描画への公開・描画まで含めた「動かしたときの重さ」を見る。
/// </summary>
internal static class BenchScenes
{
    public sealed record Result(string Name, int Frames, double FrameMs, double MaxFrameMs, double PhysicsMs, double MonitorMs, double PublishMs,
        double ViewMs, double RenderMs, double StepsPerFrame, string? Error);

    public static IEnumerable<Result> Run(Env3D.Compute.ComputeDevice dev, bool small, string? only = null)
    {
        var root = SceneFiles.FindRoot();
        var files = Directory.GetFiles(Path.Combine(root, "samples"), "*.e3scene").Order(StringComparer.Ordinal).ToList();
        foreach (var path in files)
        {
            var name = Path.GetFileNameWithoutExtension(path);
            if (only is not null && !name.Contains(only, StringComparison.Ordinal)) continue;
            Result r;
            try { r = One(dev, path, small); }
            catch (Exception ex) { r = new Result(name, 0, 0, 0, 0, 0, 0, 0, 0, 0, $"{ex.GetType().Name}: {ex.Message.Split('\n')[0]}"); }
            yield return r;
        }
    }

    private static Result One(Env3D.Compute.ComputeDevice dev, string path, bool small)
    {
        var name = Path.GetFileNameWithoutExtension(path);
        using var host = new SimulationHost([new Env3D.Physics.Deformable.Bodies.BodiesModule(), new Env3D.Physics.Electromagnetism.ElectromagnetismModule(),
            new Env3D.Physics.Statistical.StatisticalModule(), new Env3D.Physics.Fluid.FluidModule()], dev);
        var hub = new DiagnosticsHub();
        _ = new InvariantMonitor(host, hub);
        _ = new ApproximationRegistry(host, hub);
        var src = new SceneRenderSource(host, null, () => Path.GetDirectoryName(path));
        var scene = SceneSerializer.Load(path);
        host.Load(scene);
        var tracer = new RayTracer(dev.Accelerator);
        int w = small ? 320 : 1280, h = small ? 180 : 720;
        var buf = new FrameBuffer(w, h, 0);
        var req = new RenderRequest(CameraState.LookAt(scene.Camera.Position, scene.Camera.Target, scene.Camera.FovYDeg), w, h);
        // 準備 (カーネルの用意・最初の確保) は数えない
        host.StepFrames(1);
        tracer.Render(req, src.View(), buf);
        host.Play(startThread: false);
        host.Profiler.Reset();
        int maxFrames = small ? 20 : 120;
        double limit = small ? 5 : 15;
        var sw = Stopwatch.StartNew();
        double view = 0, render = 0, max = 0;
        int frames = 0;
        while (frames < maxFrames && sw.Elapsed.TotalSeconds < limit && host.Status == SimStatus.Running)
        {
            long f0 = Stopwatch.GetTimestamp();
            host.RunFrame(1.0 / 60);
            long v0 = Stopwatch.GetTimestamp();
            var v = src.View();
            long r0 = Stopwatch.GetTimestamp();
            tracer.Render(req, v, buf);
            long r1 = Stopwatch.GetTimestamp();
            view += (r0 - v0) * 1000.0 / Stopwatch.Frequency;
            render += (r1 - r0) * 1000.0 / Stopwatch.Frequency;
            max = Math.Max(max, (r1 - f0) * 1000.0 / Stopwatch.Frequency);
            frames++;
        }
        if (host.Status == SimStatus.Running) host.Pause();
        var t = host.Profiler.Totals;
        int n = Math.Max(1, frames);
        return new Result(name, frames, (t.Frame + view + render) / n, max, t.Physics / n, t.Monitor / n, t.Publish / n, view / n, render / n,
            (double)t.Steps / n, host.FaultMessage);
    }
}
