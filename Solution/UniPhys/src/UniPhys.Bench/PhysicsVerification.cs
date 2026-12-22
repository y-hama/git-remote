using System.Diagnostics;
using UniPhys.Compute;
using UniPhys.Physics;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;

namespace UniPhys.Bench;

/// <summary>物理の合格基準を細かい格子で測る。時間がかかるため、自動テストとは分ける。</summary>
internal static class PhysicsVerification
{
    /// <param name="cells">球の半径あたりの格子の数。梁は厚さあたり半分、波は2倍を使う。</param>
    public static void Run(int cells)
    {
        using var devices = new ComputeDevices();
        var accelerator = devices.AcceleratorFor(DeviceRole.Physics);
        IContinuumSolver Mpm(ContinuumGrid grid, IReadOnlyList<ContinuumBody> bodies) => new MpmSolver<float, Fp32>(accelerator, grid, bodies);
        IContinuumSolver Gpr(ContinuumGrid grid, IReadOnlyList<ContinuumBody> bodies) => new GprSolver<float, Fp32>(accelerator, grid, bodies);

        Console.WriteLine($"デバイス: {devices.DeviceFor(DeviceRole.Physics).Name}、半径あたり {cells} 格子、FP32\n");
        Console.WriteLine("| 基準 | 値 | 所要時間 s |");
        Console.WriteLine("| --- | --- | --- |");
        foreach (var (name, shear) in new[] { ("縦波", false), ("横波", true) })
            Row($"GPR C-1 {name}の速さ ÷ 理論、C-2 次数", () =>
            {
                var (_, coarse) = Scenarios.PeriodicWave(Gpr, shear, cells, true);
                var (speed, fine) = Scenarios.PeriodicWave(Gpr, shear, 2 * cells, true);
                return $"{speed:F4}、{Math.Log2(coarse / fine):F2}";
            });
        Row("GPR C-3 体積の変化、軸の比の変化", () =>
        {
            var (volume, ratio) = Scenarios.FreeFlight(Gpr, cells);
            return $"{volume:P3}、{ratio:P2}";
        });
        Row("GPR C-4 梁の振動数 ÷ 理論", () => $"{Scenarios.BeamFrequency(Gpr, cells / 2):F4}");
        Row("MPM C-1 縦波の速さ ÷ 理論", () => $"{Scenarios.WaveSpeed(Mpm, false, 2 * cells):F4}");
        Row("MPM C-1 横波の速さ ÷ 理論", () => $"{Scenarios.WaveSpeed(Mpm, true, 2 * cells):F4}");
        Row("MPM C-4 梁の振動数 ÷ 理論", () => $"{Scenarios.BeamFrequency(Mpm, cells / 2):F4}");
        Row("MPM C-5 接触時間 ÷ 理論、C-6 反発係数", () =>
        {
            var r = Scenarios.Collision(Mpm, cells);
            return $"{r.ContactTime / Scenarios.CollisionTheoryTime:F4}、{r.Restitution:F4}";
        });
    }

    private static void Row(string name, Func<string> measure)
    {
        var watch = Stopwatch.StartNew();
        var value = measure();
        Console.WriteLine($"| {name} | {value} | {watch.Elapsed.TotalSeconds:F0} |");
    }
}
