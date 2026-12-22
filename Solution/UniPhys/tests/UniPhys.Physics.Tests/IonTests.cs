using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Micro;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>電気を帯びた粒子の間の力。</summary>
public sealed class IonTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private ILGPU.Runtime.Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    [Theory]
    [InlineData(6)]
    [InlineData(8)]
    [InlineData(10)]
    public void Rock_salt_has_the_known_energy(int side) =>
        Assert.InRange(IonScenarios.Madelung(Accelerator, side) / IonScenarios.RockSaltConstant, 1 - 1e-4, 1 + 1e-4);

    /// <summary>乱れた配置でも、格子を使わずにすべて足したエネルギーと力に一致する。</summary>
    [Fact]
    public void Scattered_ions_agree_with_the_full_sum()
    {
        var random = new Random(4);
        double Jitter() => 0.3 * (random.NextDouble() - 0.5);
        var ions = IonScenarios.RockSalt(6).Select(p => p with { Position = p.Position + new Vector3D(Jitter(), Jitter(), Jitter()) }).ToArray();
        var (energy, exact) = IonScenarios.Exact(ions, 6);
        const double dt = 1e-3;
        using var solver = new ParticleSolver(Accelerator, IonScenarios.Bare, ions, Vector3D.One * 6, ParticleBoundary.Periodic, dt, 2.9);
        Assert.InRange(solver.Totals().Potential / energy, 1 - 1e-4, 1 + 1e-4);
        Assert.InRange(solver.Totals().Virial / energy, 1 - 1e-4, 1 + 1e-4);
        // 静止した状態から1ステップ進めた速さは、力のほぼ平均 × dt になる。
        solver.Step();
        var size = Math.Sqrt(exact.Average(f => Vector3D.Dot(f, f)));
        var off = Math.Sqrt(solver.Read().Select((p, i) => (p.Velocity * (1 / dt) - exact[i]).Length).Average(d => d * d));
        Assert.InRange(off / size, 0, 1e-3);
    }

    /// <summary>溶けた塩を動かしても、全エネルギーと運動量が保たれる。</summary>
    [Fact]
    public void Molten_salt_keeps_its_energy()
    {
        var random = new Random(8);
        double Speed() => 0.4 * Math.Sqrt(-2 * Math.Log(1 - random.NextDouble())) * Math.Cos(2 * Math.PI * random.NextDouble());
        var ions = IonScenarios.RockSalt(6).Select(p => p with { Velocity = new(Speed(), Speed(), Speed()) }).ToArray();
        // 反発の芯を持たせ、隣との距離がほぼ 1 でつり合うようにする。
        ParticleKind[] kinds = [new(1, 0.9, 0.1, 1), new(1, 0.9, 0.1, -1)];
        using var solver = new ParticleSolver(Accelerator, kinds, ions, Vector3D.One * 6.6, ParticleBoundary.Periodic, 0.002, 3);
        solver.Step(200);
        var before = solver.Totals();
        solver.Step(1500);
        var after = solver.Totals();
        Assert.InRange((after.Energy - before.Energy) / before.Kinetic, -2e-3, 2e-3);
        Assert.InRange((after.Momentum - before.Momentum).Length / solver.Count, 0, 1e-3);
    }

    /// <summary>囲いの無い所で引き合う2つの電荷は、惑星と同じ円軌道を回る。</summary>
    [Fact]
    public void Opposite_charges_circle_each_other()
    {
        // 距離 2、質量 1 ずつ。向心力 1/4 = v²/1 から、速さは 0.5、周期は 4π。
        Particle[] pair = [new(new(9, 10, 10), new(0, -0.5, 0), 0), new(new(11, 10, 10), new(0, 0.5, 0), 1)];
        const int steps = 2000;
        using var solver = new ParticleSolver(Accelerator, IonScenarios.Bare, pair, Vector3D.One * 20, ParticleBoundary.Open, 4 * Math.PI / steps);
        solver.Step(steps);
        Assert.InRange((solver.Read()[0].Position - pair[0].Position).Length, 0, 1e-2);
        Assert.InRange(solver.Totals().Potential, -0.501, -0.499);
    }

    [Fact]
    public void Charged_periodic_box_is_refused() =>
        Assert.Throws<ArgumentException>(() => new ParticleSolver(Accelerator, IonScenarios.Bare, [new(default, default, 0)], Vector3D.One * 8, ParticleBoundary.Periodic, 0.001));
}
