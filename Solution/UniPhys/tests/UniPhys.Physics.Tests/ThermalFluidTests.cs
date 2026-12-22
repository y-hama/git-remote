using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>熱で震え続ける流体。</summary>
public sealed class ThermalFluidTests : IDisposable
{
    private const double temperature = 300, size = 10e-9;
    private static readonly FluidMaterial water = FluidMaterial.Water;
    private static readonly double viscosity = water.Viscosity / water.Density;
    /// <summary>粘性が格子1つに伝わる時間。</summary>
    private static readonly double settle = size * size / viscosity;
    /// <summary>熱平衡での、速度の成分の2乗の平均。kT ÷ 格子の中の質量。</summary>
    private static readonly double share = ThermalFluid<float, Fp32>.Boltzmann * temperature / (water.Density * size * size * size);
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private ThermalFluid<float, Fp32> Fluid(int cells, FluidEdge edge, double step) =>
        new(devices.AcceleratorFor(DeviceRole.Physics), new(cells, cells, cells, size, edge, edge, edge), water, temperature, step * settle, 2.8 * water.Viscosity);

    /// <summary>止まった流体は、熱で動き始め、速度と密度のゆらぎが統計力学の値に落ち着く（基準 J-10）。刻みの長さにも、壁の有無にもよらない。</summary>
    [Theory]
    [InlineData(FluidEdge.Periodic, 0.05)]
    [InlineData(FluidEdge.Periodic, 1)]
    [InlineData(FluidEdge.Wall, 0.5)]
    public void Fluctuations_match_equipartition(FluidEdge edge, double step)
    {
        const int cells = 12;
        using var fluid = Fluid(cells, edge, step);
        fluid.Step((int)Math.Max(40, 10 / step));
        var (fast, dense, faces, count) = (0.0, 0.0, 0, 0);
        for (var n = 0; n < 60; n++)
        {
            fluid.Step(step < 0.1 ? 4 : 1);
            // 壁の面の速度は 0 なので数えない。
            var inner = fluid.Velocities().Where((_, i) => edge == FluidEdge.Periodic || i % cells > 0).ToArray();
            (fast, faces) = (fast + inner.Sum(v => v.X * v.X), faces + inner.Length);
            var excess = fluid.Densities();
            (dense, count) = (dense + excess.Sum(e => e * e), count + excess.Length);
        }
        Assert.InRange(fast / faces / share, 0.97, 1.03);
        // ⟨(δρ/ρ)²⟩ = kT ÷ (格子の質量 × 音速²)
        Assert.InRange(dense / count / (share / (water.SoundSpeed * water.SoundSpeed)), 0.97, 1.03);
    }

    /// <summary>熱で生まれた渦は、大きさごとに、粘性で決まる時間で消える。</summary>
    [Fact]
    public void Eddies_are_forgotten_at_the_rate_of_viscosity()
    {
        const int cells = 8;
        const double step = 0.5;
        using var fluid = Fluid(cells, FluidEdge.Periodic, step);
        fluid.Step(20);
        // z の方向に波打つ x と y の速さ、x の方向に波打つ y と z の速さ、… の波の高さ。
        var history = new List<double[]>();
        for (var n = 0; n < 250; n++)
        {
            fluid.Step();
            var v = fluid.Velocities();
            var waves = new double[36];
            for (var i = 0; i < v.Length; i++)
            {
                int[] at = [i % cells, i / cells % cells, i / (cells * cells)];
                double[] u = [v[i].X, v[i].Y, v[i].Z];
                for (var w = 0; w < 36; w++)
                {
                    var (axis, order) = (w % 3, w / 12 + 1);
                    var angle = 2 * Math.PI * order * at[axis] / cells;
                    waves[w] += u[(axis + 1 + w / 3 % 2) % 3] * (w / 6 % 2 == 0 ? Math.Cos(angle) : Math.Sin(angle));
                }
            }
            history.Add(waves);
        }
        // 1ステップで波の高さに掛かる割合は (1 − x/2)/(1 + x/2)。x = 粘性で消える速さ × 刻み。格子の上では k² が 2 − 2cos k になる。
        var (measured, expected) = (0.0, 0.0);
        for (var w = 0; w < 36; w++)
        {
            var keep = Enumerable.Range(1, history.Count - 1).Sum(n => history[n][w] * history[n - 1][w]) / history.Take(history.Count - 1).Sum(h => h[w] * h[w]);
            measured += 2 * (1 - keep) / (1 + keep);
            expected += step * (2 - 2 * Math.Cos(2 * Math.PI * (w / 12 + 1) / cells));
        }
        Assert.InRange(measured / expected, 0.93, 1.07);
    }
}
