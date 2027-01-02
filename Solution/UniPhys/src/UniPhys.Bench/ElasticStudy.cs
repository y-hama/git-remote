using System.Diagnostics;
using System.Globalization;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;

namespace UniPhys.Bench;

/// <summary>
/// 弾性体の、理論との差と計算量を、細かさを変えて測る。測り方は <see cref="Scenarios"/> の合格基準と同じ。
/// `elastic [段階の数] [名前の一部]` で起動する。
/// </summary>
internal static class ElasticStudy
{
    private sealed record Case(string Name, string Unit, int Coarsest, Func<ContinuumSolverFactory, ContactSolverFactory, int, double> Error);

    private static readonly Case[] cases =
    [
        new("縦波の速さと波形（斜め、1周期後の速度の誤差）", "波長", 16, (g, _, n) => Scenarios.PeriodicWave(g, false, n, true).Error),
        new("横波の速さと波形（斜め、1周期後の速度の誤差）", "波長", 16, (g, _, n) => Scenarios.PeriodicWave(g, true, n, true).Error),
        new("梁の固有振動数", "厚さ", 4, (g, _, n) => Math.Abs(Scenarios.BeamFrequency(g, n) - 1)),
        new("球どうしの衝突の接触時間（ヘルツの理論）", "半径", 8, (g, _, n) => Math.Abs(Scenarios.Collision(g, n).ContactTime / Scenarios.CollisionTheoryTime - 1)),
        new("剛体の平面で跳ね返る球の接触時間", "半径", 8, (_, t, n) => Math.Abs(Scenarios.PlaneCollision(t, n, 0.3).ContactTime / Scenarios.PlaneTheoryTime - 1)),
        new("自重で縮む柱の縮み（棒の理論）", "幅の半分", 4, (_, t, n) => Math.Abs(Scenarios.StandingColumn(t, n).Shrink - 1)),
    ];

    public static void Run(int levels, string only)
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        var accelerator = devices.AcceleratorFor(DeviceRole.Physics);
        Console.WriteLine("| 比べるもの | 格子（基準の長さあたり） | 理論との差 | 刻み s | 刻みの回数 | 格子の数 | 更新回数 | 帯域の見積もり GB（1秒ぶん） | 計算時間 s | 時間の多い処理 |");
        Console.WriteLine("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |");
        foreach (var c in cases.Where(c => c.Name.Contains(only, StringComparison.Ordinal)))
            for (var level = 0; level < levels; level++)
            {
                var cells = c.Coarsest << level;
                // 1つの測定が複数の解き手を作る時は、最後に作ったものを記録する。
                GprSolver<float, Fp32>? solver = null;
                var grid = 0L;
                IContinuumSolver Made(ContinuumGrid domain, GprSolver<float, Fp32> made, int bodies)
                {
                    grid = (long)domain.X * domain.Y * domain.Z * bodies;
                    return solver = made;
                }
                using var meter = WorkMeter.Start();
                using var probe = KernelProbe.Start();
                var clock = Stopwatch.StartNew();
                var error = c.Error((d, b) => Made(d, new(accelerator, d, b), b.Count), (d, b, g, o) => Made(d, new(accelerator, d, b, 0.25, g, o), b.Count), cells);
                var seconds = clock.Elapsed.TotalSeconds;
                var (step, steps, time) = (solver!.TimeStep, solver.Steps, solver.Time);
                var most = string.Join("、", probe.Longest.Take(4).Select(p => $"{p.Name.Replace("GprSolver.", "")} {100 * p.Seconds / seconds:F0}%"))
                    + $"、カーネルの外 {100 * (1 - probe.Seconds / seconds):F0}%";
                Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                    $"| {c.Name} | {c.Unit}に {cells} | {error:P3} | {step:G3} | {steps} | {grid} | {meter.Updates:G3} | {meter.Bytes / time / 1e9:G3} | {seconds:F1} | {most} |"));
            }
    }
}
