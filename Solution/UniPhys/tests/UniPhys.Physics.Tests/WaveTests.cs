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
}
