using System.Numerics;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Micro;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>波動関数（Schrödinger 方程式と Gross–Pitaevskii 方程式）。単位は ħ = m = 1。</summary>
public sealed class WaveTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private ILGPU.Runtime.Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    /// <summary>軸ごとに格子の数が違っても、平面波は形を変えず、k²/2 の速さで位相だけが回る。</summary>
    [Fact]
    public void Plane_wave_keeps_its_shape_and_turns_at_its_energy()
    {
        var grid = new WaveGrid(16, 8, 32, new(0.5, 0.7, 0.3));
        var k = new Vector3D(3 * 2 * Math.PI / 8, -2 * 2 * Math.PI / 5.6, 5 * 2 * Math.PI / 9.6);
        Complex Plane(Vector3D p) => Complex.FromPolarCoordinates(1, Vector3D.Dot(k, p));
        using var solver = new WaveSolver(Accelerator, grid, Plane, _ => 0);
        var energy = Vector3D.Dot(k, k) / 2;
        Assert.InRange(solver.Totals().Kinetic / solver.Totals().Norm / energy, 1 - 1e-5, 1 + 1e-5);
        solver.Step(0.01, 50);
        var turned = Complex.FromPolarCoordinates(1, -energy * 0.5);
        Assert.All(solver.Read().Select((c, i) => (c - Plane(grid.Position(i)) * turned).Magnitude), e => Assert.InRange(e, 0, 1e-3));
    }

    [Fact]
    public void Free_packet_spreads_as_predicted()
    {
        var (center, width, norm) = WaveScenarios.FreePacket(Accelerator);
        Assert.InRange(center, 0.999, 1.001);
        Assert.InRange(width, 0.999, 1.001);
        Assert.InRange(norm, 0.999, 1.001);
    }

    /// <summary>ばねの中の波束の中心は、古典の軌道と一致する（エーレンフェストの定理）。</summary>
    [Fact]
    public void Coherent_state_follows_the_classical_orbit()
    {
        var (path, width, energy) = WaveScenarios.CoherentState(Accelerator);
        Assert.InRange(path, 0, 1e-3);
        Assert.InRange(width, 0, 1e-3);
        Assert.InRange(energy, -1e-3, 1e-3);
    }

    [Fact]
    public void Packet_tunnels_through_a_wall_at_the_exact_rate()
    {
        var (passed, theory) = WaveScenarios.Tunneling(Accelerator, fineness: 8);
        Assert.InRange(passed - theory, -0.005, 0.005);
    }

    [Fact]
    public void Condensate_in_a_trap_matches_the_Thomas_Fermi_shape()
    {
        var (chemical, radius, energy) = WaveScenarios.ThomasFermi(Accelerator, count: 16);
        Assert.InRange(chemical, 0.99, 1.02);
        Assert.InRange(radius, 0.98, 1.01);
        Assert.InRange(energy, -1e-3, 1e-3);
    }

    /// <summary>回る見方で解いた波束の動きは、止まった見方での古典の軌道を逆に回したものと同じで、エネルギーも保たれる。</summary>
    [Fact]
    public void Rotating_view_shows_the_orbit_turned_backwards()
    {
        const double spin = 0.7, time = 2;
        var grid = new WaveGrid(64, 32, 1, new(0.25, 0.45, 1));
        using var solver = new WaveSolver(Accelerator, grid, p => Math.Exp(-((p.X - 2) * (p.X - 2) + p.Y * p.Y) / 2), p => Vector3D.Dot(p, p) / 2, spin: spin);
        var before = solver.Totals().Energy;
        solver.Step(0.005, (int)(time / 0.005));
        var weight = solver.Read().Select(c => c.Magnitude * c.Magnitude).ToArray();
        var center = weight.Select((w, i) => grid.Position(i) * w).Aggregate((a, b) => a + b) * (1 / weight.Sum());
        // 止まった見方では (2 cos t, 0)。
        var away = 2 * Math.Cos(time);
        Assert.InRange(center.X, away * Math.Cos(spin * time) - 0.002, away * Math.Cos(spin * time) + 0.002);
        Assert.InRange(center.Y, -away * Math.Sin(spin * time) - 0.002, -away * Math.Sin(spin * time) + 0.002);
        Assert.InRange(solver.Totals().Energy / before, 0.999, 1.001);
    }

    [Fact]
    public void Spinning_condensate_fills_with_vortices()
    {
        var (vortices, feynman, _, _) = WaveScenarios.Vortices(Accelerator, spin: 0.9, strength: 250, count: 64, steps: 1500);
        // 渦が少ないうちは、端の近くの隙間の分だけファインマン則より少なくなる。渦の多い時の合否は Bench の micro で測る。
        Assert.InRange(vortices / feynman, 0.75, 1.1);
        Assert.Equal(0, WaveScenarios.Vortices(Accelerator, spin: 0, strength: 250, count: 64, steps: 500).Vortices);
    }

    [Theory]
    [InlineData(0.975, false)]
    [InlineData(1.025, true)]
    public void Two_condensates_separate_only_when_they_repel_each_other_more_strongly(double ratio, bool separates) =>
        Assert.Equal(separates, WaveScenarios.Unmixing(Accelerator, ratio) > 10);

    /// <summary>井戸の間の行き来が速いほど境目は 2 より上へずれる。この井戸では約 2.05。</summary>
    [Theory]
    [InlineData(1.95, false)]
    [InlineData(2.15, true)]
    public void Condensate_stays_in_one_well_when_it_repels_itself_strongly(double ratio, bool stays) =>
        Assert.Equal(stays, WaveScenarios.SelfTrapping(Accelerator, ratio, height: 4) > 0);

    /// <summary>周りと熱をやり取りしてつり合った波は、どの成分も同じだけの熱のエネルギーを持つ。</summary>
    [Fact]
    public void Warm_waves_share_the_heat_equally()
    {
        var (norm, kinetic) = WaveScenarios.Equipartition(Accelerator, count: 8, samples: 200);
        Assert.InRange(norm, 0.95, 1.05);
        Assert.InRange(kinetic, 0.95, 1.05);
    }

    /// <summary>何千ステップ進めても、丸めの誤差がたまって粒子の数が減っていくことはない。</summary>
    [Fact]
    public void Rounding_does_not_accumulate_over_many_steps()
    {
        using var solver = new WaveSolver(devices.AcceleratorFor(DeviceRole.Physics), new(64, 64, 1, new(0.2, 0.2, 1)), p => Math.Exp(-(p.X * p.X + p.Y * p.Y) / 4), p => (p.X * p.X + p.Y * p.Y) / 2, 5);
        var before = solver.Totals();
        solver.Step(0.005, 4000);
        var after = solver.Totals();
        Assert.InRange(after.Norm / before.Norm - 1, -1e-4, 1e-4);
        Assert.InRange(after.Energy / before.Energy - 1, -5e-4, 5e-4);
    }
}
