using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Micro;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>原子の量子的なゆらぎ（経路積分）。</summary>
public sealed class PathTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private ILGPU.Runtime.Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    /// <summary>ばねにつながれた粒子の平均エネルギーが、量子力学の値になる。冷やしても 0 にならない（零点振動）。</summary>
    [Theory]
    [InlineData(1, 8)]
    [InlineData(6, 32)]
    public void Oscillators_have_the_quantum_energy(double ratio, int beads)
    {
        var (kinetic, potential, exact) = PathScenarios.Oscillators(Accelerator, ratio, beads, count: 128, steps: 1000);
        Assert.InRange((kinetic + potential) / exact, 0.97, 1.03);
        Assert.InRange(kinetic / potential, 0.97, 1.03);
    }

    /// <summary>写しは輪の中だけでばねにつながり、違う原子とは同じ番号の写しどうしだけが力を及ぼし合う。箱の端をまたいでも輪は切れない。</summary>
    [Fact]
    public void Rings_stay_whole_and_only_matching_copies_interact()
    {
        const int beads = 4;
        const double length = 7;
        var atoms = LiquidScenarios.Crystal(4, 256 / (length * length * length), 1);
        using var solver = new ParticleSolver(Accelerator, [new(1, 1, 1)], atoms, Vector3D.One * length, ParticleBoundary.Periodic, 0.004, 3, new(beads, 1, 0.1, 1));
        solver.Step(300);
        var all = solver.Read();
        Assert.True(solver.Relists > 1);
        Assert.Equal(beads * atoms.Length, all.Length);
        for (var i = 0; i < atoms.Length; i++)
            for (var b = 1; b < beads; b++)
                Assert.InRange(Nearest(all[i + b * atoms.Length].Position - all[i].Position).Length, 1e-4, 0.6);
        var potential = 0.0;
        double Energy(double q3) => 4 * q3 * (q3 - 1);
        for (var b = 0; b < beads; b++)
        for (var i = 0; i < atoms.Length; i++)
        for (var j = 0; j < i; j++)
        {
            var d = Nearest(all[i + b * atoms.Length].Position - all[j + b * atoms.Length].Position);
            var r2 = Vector3D.Dot(d, d);
            if (r2 < 9)
                potential += (Energy(1 / (r2 * r2 * r2)) - Energy(Math.Pow(3, -6))) / beads;
        }
        Assert.InRange(solver.Totals().Potential / potential, 1 - 1e-4, 1 + 1e-4);

        static Vector3D Nearest(Vector3D d) => d - new Vector3D(Math.Round(d.X / length), Math.Round(d.Y / length), Math.Round(d.Z / length)) * length;
    }
}
