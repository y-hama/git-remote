using System.Diagnostics;
using UniPhys.Compute;
using UniPhys.Core;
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

        // 剛体極限は CPU と FP64 で解く。
        IContinuumSolver Rigid(ContinuumGrid grid, IReadOnlyList<ContinuumBody> bodies) => new RigidSolver(grid, bodies);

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
        Row("GPR C-5 接触時間 ÷ 理論、C-6 反発係数、C-8 質量・運動量・全エネルギーの変化", () =>
        {
            var r = Scenarios.Collision(Gpr, cells);
            var momentum = (r.After[0].Momentum.Z + r.After[1].Momentum.Z - r.Before[0].Momentum.Z - r.Before[1].Momentum.Z) / Math.Abs(r.Before[0].Momentum.Z);
            var energy = (r.After[0].Energy + r.After[1].Energy) / (r.Before[0].Energy + r.Before[1].Energy) - 1;
            return $"{r.ContactTime / Scenarios.CollisionTheoryTime:F4}、{r.Restitution:F4}、{r.After[0].Mass / r.Before[0].Mass - 1:E1}・{momentum:E1}・{energy:E1}";
        });
        Row("GPR C-8 角運動量の変化（中心を外した衝突）", () => $"{Scenarios.OffCenterCollision(Gpr, cells).Change:E1}");
        Row("剛体極限 C-9 向きの誤差（度）、変形", () =>
        {
            var (angle, strain) = Scenarios.FreeRotation(Rigid, cells);
            return $"{angle:F4}、{strain:E1}";
        });
        foreach (var (name, offset) in new[] { ("正面", 0.0), ("中心を半径だけ外す", 1.0) })
            Row($"剛体極限 C-10 鋼球の衝突後の速度の誤差、エネルギーの変化（{name}）", () =>
            {
                var (velocity, energy) = Scenarios.SteelCollision(Rigid, cells, offset);
                return $"{velocity:P3}、{energy:E1}";
            });
        Row("剛体極限 C-11 時間刻み ÷ 陽解法の刻み（鋼球、1 m/s）", () =>
        {
            var (large, small) = Scenarios.SteelTimeSteps(Rigid, Gpr, cells);
            return $"{large / small:F0}";
        });
        IContinuumSolver GprTouch(ContinuumGrid grid, IReadOnlyList<ContinuumBody> bodies, Vector3D gravity, IObstacles solids) => new GprSolver<float, Fp32>(accelerator, grid, bodies, 0.25, gravity, solids);
        IContinuumSolver MpmTouch(ContinuumGrid grid, IReadOnlyList<ContinuumBody> bodies, Vector3D gravity, IObstacles solids) => new MpmSolver<float, Fp32>(accelerator, grid, bodies, 0.4, gravity, solids);
        foreach (var (name, create) in new (string, ContactSolverFactory)[] { ("GPR", GprTouch), ("MPM", MpmTouch) })
        {
            Row($"{name} G-8 剛体の平面との接触時間 ÷ 理論、反発係数", () =>
            {
                var (time, restitution, _) = Scenarios.PlaneCollision(create, cells, 0.3);
                return $"{time / Scenarios.PlaneTheoryTime:F4}、{restitution:F4}";
            });
            Row($"{name} G-9 柱の縮み ÷ 理論", () => $"{Scenarios.StandingColumn(create, cells / 2).Shrink:F4}");
        }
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
