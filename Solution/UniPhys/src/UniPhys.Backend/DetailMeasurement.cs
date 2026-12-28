using Grpc.Core;
using UniPhys.Compute;
using UniPhys.Contracts;
using UniPhys.Core;

namespace UniPhys.Backend;

/// <summary>今のシーンの、細かさごとの速さと誤差を測る。画面の計算とは別のアクセラレータと別のスレッドを使う。</summary>
internal static class DetailMeasurement
{
    /// <summary>同時に測ると、時間が正しく測れない。</summary>
    private static readonly SemaphoreSlim one = new(1);

    public static async Task Run(Engine engine, DetailRequest request, IServerStreamWriter<DetailReport> stream, CancellationToken cancel)
    {
        var (scene, running) = await engine.Invoke(e => (e.Session.Scene, e.Session.State == RunState.Running));
        if (running || engine.Learning is not null)
        {
            await stream.WriteAsync(new() { Message = new() { Ja = "再生と学習を止めてから測ってください", En = "Pause playback and stop learning before measuring" } }, cancel);
            return;
        }
        await one.WaitAsync(cancel);
        try
        {
            await Task.Factory.StartNew(() => Measure(engine, scene, request, report => stream.WriteAsync(report, cancel).Wait(cancel), cancel),
                cancel, TaskCreationOptions.LongRunning, TaskScheduler.Default);
        }
        catch (Exception) when (cancel.IsCancellationRequested)
        {
            // 画面の側が中止した。
        }
        finally
        {
            one.Release();
        }
    }

    private static void Measure(Engine engine, Scene scene, DetailRequest request, Action<DetailReport> send, CancellationToken cancel)
    {
        engine.Meshes.LoadAll(scene);
        using var accelerator = engine.Devices.CreateAccelerator(DeviceRole.Physics);
        var finest = Math.Clamp(request.Finest, Detail.Coarsest, Detail.Finest);
        var budget = double.IsFinite(request.Budget) ? Math.Clamp(request.Budget, 0.1, 600) : 10;
        List<DetailMeasure> measures = [];
        send(new() { Measuring = finest, Speed = scene.TimeScale });
        foreach (var m in DetailStudy.Run(level => Worlds.Create(scene with { Detail = level }, accelerator, engine.Meshes), accelerator.Synchronize, finest, budget, cancel))
        {
            if (m.Failure is null && m.Grids.IsEmpty)
            {
                send(new() { Message = new() { Ja = "このシーンには、細かさで変わる格子がありません。どの段階でも、結果と速さは同じです", En = "No grid in this scene depends on the level of detail; every level gives the same result at the same speed" } });
                return;
            }
            measures.Add(m);
            var report = new DetailReport { Row = Row(m), Speed = scene.TimeScale };
            if (DetailStudy.Recommend(measures, scene.TimeScale) is { } recommended)
                report.Recommended = recommended;
            if (m.Level > Detail.Coarsest)
                report.Measuring = m.Level - 1;
            send(report);
        }
    }

    private static DetailRow Row(DetailMeasure m)
    {
        var row = new DetailRow
        {
            Level = m.Level, Preparation = m.Preparation, StepSeconds = m.StepSeconds, Reached = m.Reached, Speed = m.Speed,
            MassError = m.MassError, MomentumError = m.MomentumError, EnergyError = m.EnergyError,
        };
        row.Grids.Add(m.Grids.Select(g => new GridData { Name = new() { Ja = g.Name.Ja, En = g.Name.En }, Cells = g.Cells, Size = g.Size }));
        if (m.Failure is { } failure)
            row.Failure = new() { Ja = failure.Ja, En = failure.En };
        if (m.Difference is { } d)
        {
            row.Position = d.Position;
            if (d.Energy is { } energy)
                row.Energy = energy;
            if (d.Temperature is { } temperature)
                row.Temperature = temperature;
        }
        return row;
    }
}
