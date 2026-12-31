using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>縮まない水と水面。粗い格子での確認で、32格子の測定は UniPhys.Bench で行う。</summary>
public sealed class WaterTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private WaterSolver<float, Fp32> Single(FluidGrid grid, FluidMaterial material, Func<Vector3D, double> fill, Func<Vector3D, Vector3D> velocity, Vector3D acceleration) =>
        new(devices.AcceleratorFor(DeviceRole.Physics), grid, material, fill, velocity, acceleration);

    private WaterSolver<float, Fp32> Together(FluidGrid grid, FluidMaterial material, Func<Vector3D, double> fill, Func<Vector3D, Vector3D> velocity, Vector3D acceleration, IWaterBodies bodies) =>
        new(devices.AcceleratorFor(DeviceRole.Physics), grid, material, fill, velocity, acceleration, bodies);

    private WaterSolver<float, Fp32> Warm(FluidGrid grid, FluidMaterial material, Vector3D acceleration, WaterHeat heat) =>
        new(devices.AcceleratorFor(DeviceRole.Physics), grid, material, _ => 1, _ => Vector3D.Zero, acceleration, heat: heat);

    /// <summary>下から温めた水は、浮力が粘性と熱の広がりに勝つ所で対流を始める（基準 J-7）。</summary>
    [Fact]
    public void Convection_starts_at_the_critical_rayleigh_number() => Assert.InRange(WaterScenarios.ConvectionOnset(Warm, 12) / 1707.76, 0.97, 1.03);

    /// <summary>温度で粘りが10倍違う流れの速さの分布は、理論と合い、格子を細かくすると近づく（基準 J-11）。</summary>
    [Fact]
    public void Flow_with_temperature_dependent_viscosity_matches_theory()
    {
        var (coarse, fine) = (WaterScenarios.ThickeningFlow(Warm, 8), WaterScenarios.ThickeningFlow(Warm, 16));
        Assert.InRange(fine, 0, 0.02);
        Assert.InRange(coarse, 1.8 * fine, 1);
    }

    [Fact]
    public void Vortices_decay_at_the_rate_of_viscosity() => Assert.InRange(FluidScenarios.TaylorGreen(WaterScenarios.Filled(Single), 8), 0.97, 1.03);

    [Fact]
    public void Flow_between_walls_develops_as_in_theory() => Assert.InRange(FluidScenarios.Poiseuille(WaterScenarios.Filled(Single), 8, 0.3), 0, 0.01);

    /// <summary>粘りが強く、刻みが粘性で決まる流れでも、発達の途中の速さが理論と合う（粘性を時間の中央で解く）。終わりの速度で解くと 2.6% ずれる。</summary>
    [Fact]
    public void Viscous_flow_stays_accurate_with_long_steps() => Assert.InRange(FluidScenarios.Poiseuille(WaterScenarios.Filled(Single), 8, 0.5, reynolds: 0.1), 0, 0.006);

    /// <summary>水面が無くても、圧力が決まり、長く動かしても崩れない。</summary>
    /// <summary>
    /// 粘性の無い、止まった形の渦は、時間が経っても速さの分布が変わらない。今の時刻の速度を、圧力を加える前の値から求めると、
    /// 誤差が時間刻みに比例し、この格子で 1.5% になる。
    /// </summary>
    [Fact]
    public void A_steady_vortex_keeps_its_speed_at_every_place()
    {
        static Vector3D Vortex(Vector3D p)
        {
            double dx = p.X - 0.5, dz = p.Z - 0.5, radius = 0.07, w = Math.Exp((1 - (dx * dx + dz * dz) / (radius * radius)) / 2) / radius;
            return new(-dz * w, 0, dx * w);
        }
        var grid = new FluidGrid(128, 8, 128, 1.0 / 128, FluidEdge.Wall, FluidEdge.Periodic, FluidEdge.Wall);
        using var solver = Single(grid, FluidMaterial.Water with { Viscosity = 0 }, _ => 1, Vortex, Vector3D.Zero);
        solver.RunUntil(0.25);
        var (error, size) = (0.0, 0.0);
        foreach (var s in solver.Samples())
        {
            var exact = Vortex(s.Position);
            error += Vector3D.Dot(s.Velocity - exact, s.Velocity - exact);
            size += Vector3D.Dot(exact, exact);
        }
        Assert.InRange(Math.Sqrt(error / size), 0, 0.006);
    }

    [Fact]
    public void Full_box_of_water_stays_still()
    {
        var (pressure, speed) = FluidScenarios.StillWater(WaterScenarios.Filled(Single), 8, steps: 1000);
        Assert.InRange(pressure, 0, 0.001);
        Assert.InRange(speed, 0, 1e-4);
    }

    [Fact]
    public void Water_with_a_surface_stays_still()
    {
        var (pressure, speed) = WaterScenarios.StillPool(Single, 8);
        Assert.InRange(pressure, 0.999, 1.001);
        Assert.InRange(speed, 0, 1e-3);
    }

    /// <summary>平らな水の塊が床にぶつかって失うエネルギーは、圧力の力積の理論と合う。</summary>
    [Theory]
    [InlineData(0.125)]
    [InlineData(0.25)]
    [InlineData(0.5)]
    public void Water_hitting_a_floor_keeps_the_energy_the_impact_theory_leaves(double height)
    {
        var (remaining, theory) = WaterScenarios.FlatImpact(Single, 64, 0.25, height);
        Assert.InRange(remaining - theory, -0.025, 0.01);
    }

    [Fact]
    public void Water_sloshes_with_the_period_of_gravity_waves()
    {
        var (period, amplitude) = WaterScenarios.Sloshing(Single, 8);
        Assert.InRange(period, 0.98, 1.02);
        Assert.InRange(amplitude, 0.95, 1.02);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(6)]
    public void Collapsing_column_keeps_its_mass_and_never_gains_energy(int width)
    {
        var (mass, gain, fill, left) = WaterScenarios.DamBreak(Single, 8, width);
        Assert.InRange(mass, -1e-5, 1e-5);
        Assert.InRange(gain, 0, 0.01);
        Assert.InRange(fill, 0, 1.01);
        Assert.InRange(left, 0.3, 0.95);
    }

    /// <summary>空中の水は、形を変えずに落ちる。重心は格子の中心で測るので、格子の幅の数%だけずれる。</summary>
    [Fact]
    public void Block_of_water_falls_without_changing_shape()
    {
        var grid = new FluidGrid(12, 12, 24, 1.0 / 12, FluidEdge.Wall, FluidEdge.Wall, FluidEdge.Wall);
        using var solver = Single(grid, FluidMaterial.Water, p => p.Z is > 1.2 and < 1.7 && Math.Abs(p.X - 0.5) < 0.26 && Math.Abs(p.Y - 0.5) < 0.26 ? 1 : 0, _ => new(0.3, 0, 0), new(0, 0, -WaterScenarios.Gravity));
        Vector3D Center() => solver.Samples().Aggregate(Vector3D.Zero, (sum, s) => sum + s.Position * s.Mass) * (1 / solver.Totals()[0].Mass);
        var start = Center();
        solver.RunUntil(0.3);
        var moved = Center() - start;
        Assert.InRange(moved.X, 0.088, 0.092);
        Assert.InRange(moved.Z, -WaterScenarios.Gravity * 0.045 - 0.01, -WaterScenarios.Gravity * 0.045 + 0.01);
        Assert.True(solver.Samples().All(s => (s.Velocity - new Vector3D(0.3, 0, -WaterScenarios.Gravity * 0.3)).Length < 0.01));
    }

    /// <summary>抵抗の式を、Zick と Homsy (1982) の数値と比べる。</summary>
    [Theory]
    [InlineData(0.027, 2.008)]
    [InlineData(0.064, 2.810)]
    [InlineData(0.125, 4.292)]
    public void Drag_of_a_sphere_array_matches_published_values(double share, double drag) => Assert.InRange(Theory.SphereArrayDrag(share) / drag, 0.995, 1.005);

    /// <summary>G-12。</summary>
    [Fact]
    public void Sphere_settles_in_viscous_fluid_at_the_theoretical_speed() => Assert.InRange(WaterScenarios.SettlingSphere(Together, 26, 0.12), 0.95, 1.05);

    [Theory]
    [InlineData(500)]
    [InlineData(2000)]
    [InlineData(7800)]
    public void Released_ball_accelerates_together_with_the_water_around_it(double density) => Assert.InRange(WaterScenarios.Release(Together, 32, density), 0.95, 1.05);

    [Fact]
    public void Box_half_as_dense_as_water_floats_half_submerged()
    {
        var (height, speed, mass) = WaterScenarios.Floating(Together, 16);
        Assert.InRange(height, -0.02, 0.02);
        Assert.InRange(speed, 0, 0.01);
        Assert.InRange(mass, -1e-5, 1e-5);
    }

    [Fact]
    public void Flow_carries_a_box_along_without_losing_momentum()
    {
        var (momentum, slip) = WaterScenarios.Carried(Together, 16);
        Assert.InRange(momentum, -0.02, 0.02);
        Assert.InRange(slip, -0.02, 0.02);
    }

    /// <summary>
    /// 条件で置き場所が決まる固体は、止まっている間は動かない固体に数えて、塞ぐ割合を使い回す。水の動きは固定の固体と同じで、
    /// 取り除くと、空いた所へ水が入り、水の量は変わらない。
    /// </summary>
    [Fact]
    public void A_partition_at_rest_acts_like_a_fixed_one_and_frees_its_space_when_removed()
    {
        const int cells = 12;
        (WaterSolver<float, Fp32> Solver, WaterBody Wall) Make(bool held)
        {
            var box = FreeBodies.Box(new(0.1, 0.6, 0.6), 1000, new(0.5, 0.5, 0.5));
            var wall = new WaterBody(box.Shape.Distance, box.Shape.Min, box.Shape.Max, 0, default) { Held = held, Position = box.Shape.Position };
            var bodies = new Placed(wall);
            return (Together(new(cells, cells, cells, 1.0 / cells, FluidEdge.Wall, FluidEdge.Wall, FluidEdge.Wall), FluidMaterial.Water,
                p => p.X < 0.4 && p.Z < 0.6 ? 1 : 0, _ => Vector3D.Zero, new(0, 0, -9.81), bodies), wall);
        }
        var (resting, partition) = Make(true);
        var (firm, _) = Make(false);
        using (resting)
        using (firm)
        {
            resting.Step(20);
            firm.Step(20);
            Assert.Equal(firm.Read(), resting.Read());

            var mass = resting.Totals()[0].Mass;
            partition.Position = new(0, 0, -100);
            resting.Step(40);
            Assert.InRange(resting.Totals()[0].Mass / mass - 1, -1e-5, 1e-5);
            Assert.Contains(resting.Read().Where((_, i) => i % cells >= cells / 2 + 2), x => x.Density > 500);
        }
    }

    /// <summary>水に落ちた軽い箱は、一度沈んでから浮き上がる。重い箱は沈み続ける。</summary>
    [Theory]
    [InlineData(300, 1)]
    [InlineData(3000, 0.25)]
    public void Box_dropped_into_water_floats_or_sinks_by_its_weight(double density, double time)
    {
        var (mass, energy, lowest, last) = WaterScenarios.Splash(Together, 16, density, time);
        Assert.InRange(mass, -1e-5, 1e-5);
        Assert.InRange(energy, -0.5, 0);
        if (density < 1000)
        {
            Assert.InRange(lowest, 0.4, 0.48);
            Assert.InRange(last, 0.49, 0.56);
        }
        else
            Assert.InRange(last, 0.1, 0.25);
    }

    /// <summary>計算する範囲は水に合わせて上へ広がるので、空だった高さまで投げ上げた水の塊も、放物線を描く。</summary>
    [Fact]
    public void Water_thrown_into_empty_space_above_follows_its_parabola()
    {
        const double speed = 4, time = 0.3;
        var grid = new FluidGrid(16, 16, 64, 1.0 / 16, FluidEdge.Wall, FluidEdge.Wall, FluidEdge.Wall);
        using var solver = Single(grid, FluidMaterial.Water, p => p.Z is > 0.2 and < 0.6 && Math.Abs(p.X - 0.5) < 0.2 && Math.Abs(p.Y - 0.5) < 0.2 ? 1 : 0, _ => new(0, 0, speed), new(0, 0, -WaterScenarios.Gravity));
        double Height() => solver.Samples().Sum(s => s.Mass * s.Position.Z) / solver.Totals()[0].Mass;
        var (start, mass) = (Height(), solver.Totals()[0].Mass);
        solver.RunUntil(time);
        Assert.InRange(Height() - (start + speed * time - WaterScenarios.Gravity * time * time / 2), -0.03, 0.03);
        Assert.InRange(solver.Totals()[0].Mass / mass - 1, -1e-5, 1e-5);
    }

    /// <summary>置いた所から自分では動かない固体。</summary>
    private sealed class Placed(WaterBody body) : IWaterBodies
    {
        public IReadOnlyList<WaterBody> Bodies { get; } = [body];
        public void Push(int index, Vector3D impulse, Vector3D turn) { }
        public void Advance(double time) { }
    }
}
