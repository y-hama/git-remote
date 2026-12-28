using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>
/// 棒の中ほどで2つの引っ張りの波が出会う所だけが強さを超えて割れる（スポール）。割るのに使うエネルギーは
/// 破壊エネルギー × 断面積で、格子の細かさに依らないはず。
/// </summary>
public sealed class FractureTests(Xunit.Abstractions.ITestOutputHelper output) : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private const double Density = 2500, Young = 70e9, Strength = 45e6, Energy = 300;

    [Theory]
    [InlineData(80)]
    [InlineData(160)]
    [InlineData(81)]
    [InlineData(320)]
    public void Spall_uses_the_fracture_energy_at_any_resolution(int cells)
    {
        const double length = 0.4;
        var h = length / cells;
        var material = new ElasticMaterial(Density, Young, 0) { Fracture = new(Strength, Energy) };
        // 波1つの応力は強さの 0.7 倍。出会う所で 1.4 倍になる。
        var speed = 1.4 * Strength / (Density * material.LongitudinalSpeed);
        var start = 4 * h;
        using var solver = new GprSolver<float, Fp32>(devices.AcceleratorFor(DeviceRole.Physics), new(cells + 8, 2, 2, h, Edge.Open, Edge.Periodic, Edge.Periodic),
            [new(material, p => p.X > start && p.X < start + length, new(start, 0, 0), new(start + length, 2 * h, 2 * h),
                p => new(p.X < start + length / 4 ? -speed : p.X > start + 3 * length / 4 ? speed : 0, 0, 0))]);
        var before = solver.Totals()[0];
        var steps = (int)Math.Round(50e-6 / solver.TimeStep);
        // 傷（わずかに弱い断面）を中央の1列に入れる。一様に引っ張られた所のどこが割れるかは、傷で決まる。
        var seeded = solver.Read();
        for (var i = 0; i < seeded.Length; i++)
            if (i % (cells + 8) == 4 + cells / 2)
                seeded[i].Crack = seeded[i].Mass * (float)(1.05 * Strength / Young);
        solver.Write(seeded);
        solver.Step(steps);
        var released = solver.TakeReleased();
        var total = released.Sum(r => r.Heat);
        var area = 4 * h * h;
        var after = solver.Totals()[0];
        var states = solver.Read();
        var broken = states.Index().Where(q => q.Item.Mass > 0 && q.Item.Crack / q.Item.Mass > 2 * Strength / Young).Select(q => q.Index % (cells + 8)).Distinct().Order().ToArray();
        var far = released.Where(r => Math.Abs(r.Point.X - start - length / 2) > 0.02).Sum(r => r.Heat);
        output.WriteLine($"格子{cells}: 失ったエネルギー ÷ (Gc A) = {total / (Energy * area):F3}（中央から2 cm より外 {far / (Energy * area):F3}）、傷んだ列 {string.Join(",", broken)}、全体のずれ {(after.Energy + solver.Heat - before.Energy) / before.Energy:E2}");
        Assert.InRange(total / (Energy * area), 0.85, 1.3);
    }
}
