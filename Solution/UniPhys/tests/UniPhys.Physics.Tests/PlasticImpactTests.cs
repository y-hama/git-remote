using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>
/// 鋼の板どうしの正面衝突（1軸ひずみ）を解き方の全体で解き、降伏の理論と比べる。
/// 弾性の先行波は縦波の速さで進み、応力は降伏限界 σy (1−ν)/(1−2ν)。後ろを進む塑性波の速さは √(K/ρ)。
/// </summary>
public sealed class PlasticImpactTests(Xunit.Abstractions.ITestOutputHelper output) : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private const double Density = 7850, Young = 200e9, Poisson = 0.3, Yield = 250e6, Speed = 40;

    [Theory]
    [InlineData(200)]
    [InlineData(400)]
    public void Elastic_precursor_and_plastic_wave_follow_theory(int cells)
    {
        var h = 1.0 / cells;
        var steel = new ElasticMaterial(Density, Young, Poisson) { Plasticity = new(Yield) };
        using var solver = new GprSolver<float, Fp32>(devices.AcceleratorFor(DeviceRole.Physics), new(cells + 8, 2, 2, h, Edge.Open, Edge.Periodic, Edge.Periodic),
            [new(steel, p => p.X > 4 * h && p.X < 4 * h + 1, new(4 * h, 0, 0), new(4 * h + 1, 2 * h, 2 * h), p => new(p.X < 4 * h + 0.5 ? Speed : -Speed, 0, 0))]);
        var before = solver.Totals()[0];
        const double time = 60e-6;
        var steps = (int)Math.Round(time / solver.TimeStep);
        solver.Step(steps);

        var bulk = steel.Lambda + steel.Shear * 2 / 3;
        var (cl, cp) = (steel.LongitudinalSpeed, Math.Sqrt(bulk / Density));
        var hel = Yield * (1 - Poisson) / (1 - 2 * Poisson);
        var elastic = hel / (Density * cl);
        var final = hel + Density * cp * (Speed - elastic);

        var states = solver.Read();
        var units = ContinuumUnits.For(new(cells + 8, 2, 2, h), [new(steel, _ => true, Vector3D.Zero, Vector3D.One, _ => Vector3D.Zero)]);
        var material = new GprMaterial<float>
        {
            Density = 1, ShearSpeed2 = (float)(Math.Pow(steel.ShearSpeed / units.Speed, 2)), Bulk = (float)(bulk / units.Stress),
        };
        // 衝突面からの距離 x [m] の、x 方向の圧縮応力 [Pa]。
        double Stress(int i)
        {
            var q = states[i];
            return -ElasticLaw.Stress<float, Fp32>(q.Distortion * (1 / q.Mass), material).M00 * units.Stress;
        }
        var middle = cells / 2 + 4;
        double Average(double from, double to)
        {
            var range = Enumerable.Range((int)(from / h), (int)((to - from) / h)).Select(i => Stress(middle + i)).ToArray();
            return range.Average();
        }
        output.WriteLine(string.Join(" ", Enumerable.Range(0, 20).Select(k => $"{0.25 + k * 0.0055:F3}:{Stress(middle + (int)((0.25 + k * 0.0055) / h)) / 1e6:F0}")));
        foreach (var x in new[] { 0.02, 0.15, 0.296, 0.31, 0.33 }) { var q = states[middle + (int)(x / h)]; var a = q.Distortion * (1 / q.Mass); var s = ElasticLaw.Stress<float, Fp32>(a, material); var u = units.Stress / 1e6; output.WriteLine($"DBG x={x} sx={s.M00*u:F1} sy={s.M11*u:F1} sz={s.M22*u:F1} mises={Math.Abs(s.M00-s.M11)*u:F1} v={q.Momentum.X/q.Mass*units.Speed:F2} axx={a.M00:E3} ayy={a.M11:E3} ep={q.Plastic/q.Mass:E3} mass={q.Mass}"); }
        // 塑性波の後ろと、先行波と塑性波の間。
        var behind = Average(0.05, cp * time - 0.05);
        var between = Average(cp * time + 0.02, cl * time - 0.02);
        // 応力が中間の値を超える、最も遠い位置を、波の先頭とする。
        double Front(double level)
        {
            for (var i = cells / 2 - 8; i > 0; i--)
                if (Stress(middle + i) > level)
                    return (i + 0.5) * h;
            return 0;
        }
        var (head, main) = (Front(hel / 2), Front((hel + final) / 2));
        output.WriteLine($"格子{cells}: 後ろ {behind / 1e6:F0} MPa（理論 {final / 1e6:F0}）、先行波 {between / 1e6:F0} MPa（理論 {hel / 1e6:F0}）、"
            + $"先行波の位置 {head:F3} m（{cl * time:F3}）、塑性波 {main:F3} m（{cp * time:F3}）");
        Assert.InRange(behind / final - 1, -0.03, 0.03);
        Assert.InRange(between / hel - 1, -0.09, 0.02);
        Assert.InRange(head / (cl * time) - 1, -0.05, 0.05);
        Assert.InRange(main / (cp * time) - 1, -0.05, 0.05);

        // 降伏で失う弾性エネルギーは、物体の中に残り、全体は保存する。
        var taken = solver.TakeReleased().Sum(r => r.Heat);
        var after = solver.Totals()[0];
        output.WriteLine($"熱 {taken:F1} J、初めの運動エネルギー {before.KineticEnergy:F1} J、全体のずれ {(after.Energy + solver.Heat - before.Energy) / before.Energy:E2}");
        Assert.InRange(taken / before.KineticEnergy, 0.05, 0.9);
        Assert.InRange((after.Energy + solver.Heat - before.Energy) / before.Energy, -0.02, 0.02);
    }

    [Fact]
    public void Heated_steel_moves_like_a_material_with_the_hot_values()
    {
        // 熱い鋼（600 °C）: ヤング率 0.747 倍、降伏応力 0.464 倍。倍率を状態に入れた解と、初めからその値の材料の解は同じになる。
        const double stiffness = 0.747, strength = 0.464, h = 1.0 / 200;
        var cold = new ElasticMaterial(Density, Young, Poisson) { Plasticity = new(Yield) };
        var hot = new ElasticMaterial(Density, Young * stiffness, Poisson) { Plasticity = new(Yield * strength) };
        (double[] Speed, double Heat) Hit(ElasticMaterial steel, bool warm)
        {
            using var solver = new GprSolver<float, Fp32>(devices.AcceleratorFor(DeviceRole.Physics), new(208, 2, 2, h, Edge.Open, Edge.Periodic, Edge.Periodic),
                [new(steel, p => p.X > 4 * h && p.X < 4 * h + 1, new(4 * h, 0, 0), new(4 * h + 1, 2 * h, 2 * h), p => new(p.X < 4 * h + 0.5 ? Speed : -Speed, 0, 0))]);
            if (warm)
            {
                var states = solver.Read();
                for (var i = 0; i < states.Length; i++)
                    (states[i].Stiff, states[i].Weak) = (states[i].Mass * (float)(stiffness - 1), states[i].Mass * (float)(strength - 1));
                solver.Write(states);
            }
            solver.Step((int)Math.Round(60e-6 / solver.TimeStep));
            // 速度は、解き方の中の単位から m/s へ直す（単位は材料の音速で決まるので、材料ごとに違う）。
            var unit = ContinuumUnits.For(new(208, 2, 2, h), [new(steel, _ => true, Vector3D.Zero, Vector3D.One, _ => Vector3D.Zero)]).Speed;
            return (solver.Read().Select(q => q.Mass > 0 ? (double)q.Momentum.X / q.Mass * unit : 0).ToArray(), solver.TakeReleased().Sum(r => r.Heat));
        }
        var (softened, direct, unheated) = (Hit(cold, true), Hit(hot, false), Hit(cold, false));
        double Apart(double[] a, double[] b) => Math.Sqrt(a.Zip(b).Sum(p => (p.First - p.Second) * (p.First - p.Second)) / b.Sum(v => v * v));
        output.WriteLine($"速度の差: 熱い値の材料と {Apart(softened.Speed, direct.Speed):E2}、冷たい鋼と {Apart(softened.Speed, unheated.Speed):E2}。熱 {softened.Heat:F1} J / {direct.Heat:F1} J / {unheated.Heat:F1} J");
        Assert.True(Apart(softened.Speed, direct.Speed) < 0.01);
        Assert.True(Apart(softened.Speed, unheated.Speed) > 0.05);
        // 熱は、時間の刻みの違い（単位が違うため）で数 % 動く。
        Assert.InRange(softened.Heat / direct.Heat - 1, -0.04, 0.04);
    }
}
