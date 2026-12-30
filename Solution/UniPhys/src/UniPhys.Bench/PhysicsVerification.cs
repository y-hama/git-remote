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

    /// <summary>流体の合格基準（docs/plan/M2.md の G-10、G-11）を測る。</summary>
    /// <param name="cells">代表長さ（渦の幅、壁の間の距離、管の長さ）の半分あたりの格子の数。</param>
    public static void RunFluid(int cells)
    {
        using var devices = new ComputeDevices();
        var accelerator = devices.AcceleratorFor(DeviceRole.Physics);
        IFluidSolver Gpr(FluidGrid grid, FluidMaterial material, Func<Vector3D, FluidPoint> initial, Vector3D acceleration) =>
            new FluidSolver<float, Fp32>(accelerator, grid, material, initial, acceleration);

        Console.WriteLine($"デバイス: {devices.DeviceFor(DeviceRole.Physics).Name}、代表長さの半分あたり {cells} 格子、FP32\n");
        Console.WriteLine("| 基準 | 値 | 所要時間 s |");
        Console.WriteLine("| --- | --- | --- |");
        Row("G-11 衝撃波管の密度の誤差、接触面と衝撃波のずれ（格子）", () =>
        {
            var (density, contact, shock) = FluidScenarios.ShockTube(Gpr, cells);
            return $"{density:P2}、{contact:F2}・{shock:F2}";
        });
        Row("G-10 静水圧の誤差、残った速さ ÷ √(gh)", () => Still(FluidScenarios.Hydrostatic(Gpr, cells)));
        Row("G-10 静水圧の誤差、生じた速さ ÷ √(gh)（本物の水）", () => Still(FluidScenarios.StillWater(Gpr, cells)));
        Row("G-10 ポアズイユ流の誤差（流れ始め）", () => $"{FluidScenarios.Poiseuille(Gpr, cells, 0.3):P2}");
        Row("G-10 ポアズイユ流の誤差（落ち着いた後）", () => $"{FluidScenarios.Poiseuille(Gpr, cells, 2.5):P2}");
        foreach (var reynolds in new[] { 10, 100 })
            Row($"G-10 Taylor–Green 渦の減衰率 ÷ 理論（レイノルズ数 {reynolds}）", () => $"{FluidScenarios.TaylorGreen(Gpr, cells, reynolds):F4}");

        static string Still((double Pressure, double Speed) r) => $"{r.Pressure:P4}、{r.Speed:E1}";
    }

    /// <summary>音速→∞の極限で解く水と、水と剛体（docs/plan/M2.md の G-10、G-12）を測る。</summary>
    /// <param name="cells">代表長さの半分あたりの格子の数。</param>
    public static void RunWater(int cells)
    {
        using var devices = new ComputeDevices();
        var accelerator = devices.AcceleratorFor(DeviceRole.Physics);
        Console.WriteLine($"デバイス: {devices.DeviceFor(DeviceRole.Physics).Name}、代表長さの半分あたり {cells} 格子、FP32\n");
        Console.WriteLine("| 基準 | 値 | 所要時間 s |");
        Console.WriteLine("| --- | --- | --- |");
        IFluidSolver Limit(FluidGrid grid, FluidMaterial material, Func<Vector3D, double> fill, Func<Vector3D, Vector3D> velocity, Vector3D acceleration) =>
            new WaterSolver<float, Fp32>(accelerator, grid, material, fill, velocity, acceleration);
        var filled = WaterScenarios.Filled(Limit);
        Row("G-10 静水圧の誤差、生じた速さ ÷ √(gh)", () => Still(FluidScenarios.StillWater(filled, cells)));
        Row("G-10 ポアズイユ流の誤差（流れ始め）", () => $"{FluidScenarios.Poiseuille(filled, cells, 0.3):P2}");
        Row("G-10 ポアズイユ流の誤差（落ち着いた後）", () => $"{FluidScenarios.Poiseuille(filled, cells, 2.5):P2}");
        foreach (var reynolds in new[] { 100, 1000 })
            Row($"G-10 Taylor–Green 渦の減衰率 ÷ 理論（レイノルズ数 {reynolds}）", () => $"{FluidScenarios.TaylorGreen(filled, cells, reynolds):F4}");
        Row("水面のある水の底の水圧 ÷ ρgh、生じた速さ m/s", () =>
        {
            var (pressure, speed) = WaterScenarios.StillPool(Limit, cells);
            return $"{pressure:F5}、{speed:E1}";
        });
        Row("揺れる水の周期 ÷ 理論、3周期後の揺れの大きさ ÷ 初め", () =>
        {
            var (period, amplitude) = WaterScenarios.Sloshing(Limit, cells);
            return $"{period:F4}、{amplitude:F3}";
        });
        Row("水柱の崩壊: 質量の変化、エネルギーの増え過ぎ、最も詰まった格子、1秒後のエネルギー", () =>
        {
            var (mass, gain, fill, left) = WaterScenarios.DamBreak(Limit, cells);
            return $"{mass:E1}、{gain:P2}、{fill:F4}、{left:P0}";
        });

        // 水と剛体。cells は、球のシーンでは箱の1辺あたりの格子の数とする。
        IFluidSolver Together(FluidGrid grid, FluidMaterial material, Func<Vector3D, double> fill, Func<Vector3D, Vector3D> velocity, Vector3D acceleration, IWaterBodies bodies) =>
            new WaterSolver<float, Fp32>(accelerator, grid, material, fill, velocity, acceleration, bodies);
        foreach (var n in new[] { cells / 2, cells * 3 / 4, cells })
            Row($"G-12 粘い流体の中を落ちる球の終端速度 ÷ 理論（球の半径 {0.3102 * n:F1} 格子）", () => $"{WaterScenarios.SettlingSphere(Together, n):F4}");
        foreach (var density in new[] { 500, 2000, 7800 })
            Row($"水中で放した球の加速度 ÷ 理論（密度 {density}）", () => $"{WaterScenarios.Release(Together, cells, density):F4}");
        Row("浮く箱の高さのずれ ÷ 箱の高さ、残る速さ m/s、水の質量の変化", () =>
        {
            var (height, speed, mass) = WaterScenarios.Floating(Together, cells);
            return $"{height:P2}、{speed:E1}、{mass:E1}";
        });
        foreach (var (density, time) in new[] { (300, 1.0), (3000, 0.25) })
            Row($"水に落とした箱（密度 {density}、{time} 秒）: 水の質量の変化、エネルギーの増え方、最も低い高さ、終わりの高さ m", () =>
            {
                var (mass, energy, lowest, last) = WaterScenarios.Splash(Together, cells, density, time);
                return $"{mass:E1}、{energy:P1}、{lowest:F3}、{last:F3}";
            });
        Row("流れに運ばれる箱: 運動量の変化、流れとの速さの差", () =>
        {
            var (momentum, slip) = WaterScenarios.Carried(Together, cells);
            return $"{momentum:P2}、{slip:P2}";
        });

        static string Still((double Pressure, double Speed) r) => $"{r.Pressure:P4}、{r.Speed:E1}";
    }

    private static void Row(string name, Func<string> measure)
    {
        var watch = Stopwatch.StartNew();
        var value = measure();
        Console.WriteLine($"| {name} | {value} | {watch.Elapsed.TotalSeconds:F0} |");
    }
}
