using UniPhys.Core;
using UniPhys.Physics.Fields;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>電流の輪、回路、荷電粒子（SI 単位）。合格とする差は docs/plan/M5.md の値。</summary>
public sealed class CircuitTests
{
    [Fact]
    public void Loop_field_matches_the_exact_value_on_its_axis() => Assert.InRange(FieldScenarios.LoopAxis(), 0, 0.01);

    /// <summary>軸から離れた所でも、磁場はベクトルポテンシャルの回転に等しい。</summary>
    [Theory]
    [InlineData(0.03, 0.01, 0.02)]
    [InlineData(0.2, -0.1, 0.05)]
    [InlineData(1e-7, 0, 0.04)]
    public void Magnetic_field_is_the_curl_of_the_potential(double x, double y, double z)
    {
        var loop = new CurrentLoop(Vector3D.Zero, new Vector3D(0.3, -0.5, 1).Normalized(), 0.05, 7);
        var p = new Vector3D(x, y, z);
        const double h = 1e-5;
        Vector3D Slope(Vector3D d) => (loop.Potential(p + d * h) - loop.Potential(p - d * h)) * (1 / (2 * h));
        var (dx, dy, dz) = (Slope(Vector3D.UnitX), Slope(Vector3D.UnitY), Slope(Vector3D.UnitZ));
        var curl = new Vector3D(dy.Z - dz.Y, dz.X - dx.Z, dx.Y - dy.X);
        Assert.InRange((curl - loop.Magnetic(p)).Length / curl.Length, 0, 1e-5);
    }

    /// <summary>相互インダクタンスは、どちらから見ても同じ。力は、逆向きで大きさが等しい。</summary>
    [Fact]
    public void Two_loops_act_on_each_other_equally()
    {
        var a = new CurrentLoop(Vector3D.Zero, Vector3D.UnitZ, 0.05, 3);
        var b = new CurrentLoop(new(0.03, 0.02, 0.06), new Vector3D(1, 0.5, 1).Normalized(), 0.03, 2);
        Assert.Equal(1, a.Flux(b) / b.Flux(a), 1e-9);
        var ((push, twist), (back, turn)) = (a.Push(b), b.Push(a));
        Assert.InRange((push + back).Length / push.Length, 0, 1e-9);
        // 2つを合わせた系には、回す力も残らない。
        Assert.InRange((twist + turn + Vector3D.Cross(b.Center - a.Center, back)).Length / twist.Length, 0, 1e-9);
        // 力は、電流を保ったまま動かした時の、磁場のエネルギーの増え方に等しい。
        const double h = 1e-6;
        var slope = ((a with { Center = new(0, 0, h) }).Flux(b) - (a with { Center = new(0, 0, -h) }).Flux(b)) / (2 * h);
        Assert.Equal(1, slope / push.Z, 1e-6);
    }

    [Fact]
    public void Moving_magnet_induces_the_voltage_faraday_predicts() => Assert.InRange(FieldScenarios.Faraday(), 0, 0.01);

    /// <summary>輪に流れる電流が磁石を遅くし、失われた分がちょうど輪の熱になる。</summary>
    [Fact]
    public void Falling_magnet_is_slowed_by_exactly_the_heat_in_the_ring()
    {
        var (energy, slower) = FieldScenarios.FallingMagnet();
        Assert.InRange(energy, -1e-3, 1e-3);
        Assert.InRange(slower, 0.02, 1);
    }

    /// <summary>コイルに電池をつなぐと、電流は L/R の時間で V/R に近づく。</summary>
    [Fact]
    public void Current_rises_with_the_time_constant()
    {
        var circuit = new Circuits([2], [0]);
        double[,] self = { { 0.5 } };
        for (var i = 0; i < 100; i++)
            circuit.Step((self, [0]), (self, [0]), 0.0025, [4]);
        Assert.Equal(2 * (1 - Math.Exp(-1)), circuit.Current[0], 1e-4);
        Assert.Equal(1, (circuit.Energy(self) + circuit.Heat) / circuit.Work, 1e-9);
    }

    /// <summary>抵抗の無い輪を貫く磁束は、磁石を近づけても変わらない。</summary>
    [Fact]
    public void Flux_through_a_superconducting_ring_is_frozen()
    {
        var circuit = new Circuits([0], [0]);
        double[,] self = { { 1e-7 } };
        circuit.Step((self, [0]), (self, [3e-6]), 0.1);
        circuit.Step((self, [3e-6]), (self, [5e-6]), 10);
        Assert.Equal(-50, circuit.Current[0], 1e-9);
    }

    [Theory]
    [InlineData(0.001)]
    [InlineData(0.9)]
    public void Charged_particle_circles_with_the_exact_radius_and_period(double speed)
    {
        var (radius, period) = FieldScenarios.Cyclotron(speed);
        Assert.InRange(radius, 0.999, 1.001);
        Assert.InRange(period, 0.999, 1.001);
    }

    [Fact]
    public void Charged_particle_drifts_across_crossed_fields() => Assert.InRange(FieldScenarios.Drift(), 0.999, 1.001);

    /// <summary>電場で押され続けた粒子は、光速に近づくが超えない。得たエネルギーは qV に等しい。</summary>
    [Fact]
    public void Accelerated_particle_never_reaches_light_speed()
    {
        const double mass = 9.1093837139e-31, charge = 1.602176634e-19, field = 1e7;
        var particle = ChargedParticle.Moving(Vector3D.Zero, Vector3D.Zero, mass, charge);
        for (var i = 0; i < 2000; i++)
            particle = particle.Step(_ => (new(field, 0, 0), Vector3D.Zero), 1e-12);
        Assert.InRange(particle.Velocity.X / Electromagnetism.LightSpeed, 0.99, 1);
        Assert.Equal(1, particle.KineticEnergy / (charge * field * particle.Position.X), 1e-5);
    }
}
