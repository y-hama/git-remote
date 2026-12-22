using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Micro;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>原子の運動（分子動力学）。長さ・エネルギー・質量は Lennard-Jones の単位。</summary>
public sealed class ParticleTests : IDisposable
{
    private static readonly ParticleKind Argon = new(1, 1, 1);
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private ParticleSolver Solver(IReadOnlyList<Particle> particles, Vector3D size, ParticleBoundary boundary, double step = 0.005, params ParticleKind[] kinds) =>
        new(devices.AcceleratorFor(DeviceRole.Physics), kinds.Length > 0 ? kinds : [Argon], particles, size, boundary, step);

    /// <summary>液体の内部エネルギーと圧力を、NIST の値と比べる。粒子とステップを減らした確認で、合格基準（H-1〜H-6）は UniPhys.Bench で測る。</summary>
    [Fact]
    public void Liquid_agrees_with_published_values()
    {
        var state = LiquidScenarios.Measure(devices.AcceleratorFor(DeviceRole.Physics), 0.82, 0.852, steps: 3000, settling: 2000);
        // 温度の差は、比熱の分だけ直す。
        Assert.InRange(state.Energy + (0.852 - state.Temperature) * 1.0, -5.803 * 1.01, -5.803 * 0.99);
        Assert.InRange(state.Pressure, 0.573 - 0.2, 0.573 + 0.2);
        Assert.InRange(state.EnergyDrift, -1e-4, 1e-4);
        Assert.InRange(state.Momentum, 0, 1e-6);
        Assert.InRange(state.Shape, 0.98, 1.02);
        Assert.InRange(state.FromDistribution / state.Energy, 0.99, 1.01);
    }

    /// <summary>近くの粒子だけを調べても、すべての組を足した力と同じになる。種類の違う粒子、3つの囲い方で確かめる。</summary>
    [Theory]
    [InlineData(ParticleBoundary.Periodic)]
    [InlineData(ParticleBoundary.Walls)]
    [InlineData(ParticleBoundary.Open)]
    public void Energy_equals_the_sum_over_all_pairs(ParticleBoundary boundary)
    {
        ParticleKind[] kinds = [Argon, new(3, 1.3, 2)];
        var length = 17.0;
        var random = new Random(5);
        // 重なりを避けて並べ、少しずらす。囲いが無い時は、箱からはみ出す粒子も作る。
        var all = LiquidScenarios.Crystal(5, 500 / (length * length * length), 0.5).Select((p, i) => p with
        {
            Kind = i % 3 == 0 ? 1 : 0,
            Position = (p.Position + new Vector3D(random.NextDouble(), random.NextDouble(), random.NextDouble())) * (boundary == ParticleBoundary.Open ? 0.9 : 1) + (boundary == ParticleBoundary.Open ? new Vector3D(6, 0, 0) : default),
        }).ToArray();
        if (boundary == ParticleBoundary.Walls)
            all = [.. all.Select(p => p with { Position = new(Math.Min(p.Position.X, length), Math.Min(p.Position.Y, length), Math.Min(p.Position.Z, length)) })];
        using var solver = Solver(all, Vector3D.One * length, boundary, 0.002, kinds);
        solver.Step(20);
        var now = solver.Read();
        Assert.Equal(all.Select(p => p.Kind), now.Select(p => p.Kind));
        var cutoff = solver.Cutoff;
        double potential = 0, virial = 0;
        var pairs = 0;
        for (var i = 0; i < now.Length; i++)
        for (var j = i + 1; j < now.Length; j++)
        {
            var d = now[i].Position - now[j].Position;
            if (boundary == ParticleBoundary.Periodic)
                d -= new Vector3D(Math.Round(d.X / length), Math.Round(d.Y / length), Math.Round(d.Z / length)) * length;
            var r = d.Length;
            if (r >= cutoff)
                continue;
            var (a, b) = (kinds[now[i].Kind], kinds[now[j].Kind]);
            var (size, well) = ((a.Size + b.Size) / 2, Math.Sqrt(a.Well * b.Well));
            double U(double x) => 4 * well * (Math.Pow(size / x, 12) - Math.Pow(size / x, 6));
            potential += U(r) - U(cutoff);
            virial += 24 * well * (2 * Math.Pow(size / r, 12) - Math.Pow(size / r, 6));
            pairs++;
        }
        var totals = solver.Totals();
        Assert.InRange(totals.Pairs, pairs - 1, pairs + 1);
        Assert.Equal(potential, totals.Potential, 1e-4 * Math.Abs(potential));
        Assert.Equal(virial, totals.Virial, 1e-3 * Math.Abs(virial) + 1e-2);
    }

    /// <summary>2つの粒子の振動の周期を、ポテンシャルの底のばねの硬さ 72/2^(1/3) から求めた値と比べる。</summary>
    [Fact]
    public void Bound_pair_vibrates_at_the_theoretical_frequency()
    {
        var rest = Math.Pow(2, 1.0 / 6);
        Particle[] pair = [new(new(5, 5, 5), default), new(new(5 + rest * 1.001, 5, 5), default)];
        using var solver = Solver(pair, Vector3D.One * 10, ParticleBoundary.Open, 0.002);
        var crossings = new List<double>();
        var before = 0.001 * rest;
        for (var i = 1; crossings.Count < 11; i++)
        {
            solver.Step();
            var p = solver.Read();
            var now = (p[1].Position - p[0].Position).Length - rest;
            if (before < 0 != now < 0)
                crossings.Add((i - 1 + before / (before - now)) * 0.002);
            before = now;
        }
        // 2体の振動の角振動数 √(k/μ)。μ = 1/2。
        var period = 2 * Math.PI / Math.Sqrt(2 * 72 / Math.Pow(2, 1.0 / 3));
        Assert.InRange((crossings[^1] - crossings[0]) / 5 / period, 0.995, 1.005);
    }

    /// <summary>壁の箱では、離れた粒子が跳ね返り続け、エネルギーが変わらない。同じ入力なら結果は毎回一致する。</summary>
    [Fact]
    public void Walls_reflect_and_runs_repeat()
    {
        var gas = LiquidScenarios.Crystal(3, 0.02, 2);
        var size = Vector3D.One * Math.Cbrt(gas.Length / 0.02);
        Particle[] Run()
        {
            using var solver = Solver(gas, size, ParticleBoundary.Walls, 0.002);
            var first = solver.Totals().Energy;
            solver.Step(2000);
            Assert.InRange(solver.Totals().Energy / first, 1 - 1e-4, 1 + 1e-4);
            return solver.Read();
        }
        var end = Run();
        Assert.All(end, p => Assert.True(p.Position.X >= 0 && p.Position.X <= size.X && p.Position.Y >= 0 && p.Position.Y <= size.Y && p.Position.Z >= 0 && p.Position.Z <= size.Z));
        Assert.Equal(end, Run());
    }

    /// <summary>固体と液体を並べると、融点より低い温度では固体が残り、高い温度では全部融ける。融点の値（H-7）は UniPhys.Bench で測る。</summary>
    [Theory]
    [InlineData(0.5, 0.2, 0.9)]
    [InlineData(1.1, 0, 0.05)]
    public void Solid_survives_only_below_the_melting_point(double temperature, double least, double most)
    {
        var last = LiquidScenarios.Melting(devices.AcceleratorFor(DeviceRole.Physics), temperature, cutoff: 2.5, across: 4, thick: 8, steps: 2400).Last();
        Assert.InRange(last.Solid, least, most);
    }
}
