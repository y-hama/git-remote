using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Micro;

namespace UniPhys.Physics.Validation;

/// <summary>経路積分の検証に使う場面。</summary>
public static class PathScenarios
{
    /// <summary>
    /// ばねにつながれた、互いに力を及ぼさない粒子の、軸ごとの平均エネルギー ÷ (ħω)。温度と質量、ばねの振動数を 1 とし、ħ で量子性の強さを変える。
    /// </summary>
    /// <param name="ratio">ħω ÷ 温度。大きいほど量子的。</param>
    /// <returns>運動エネルギー、ばねのエネルギー、厳密解 coth(ħω/2T)/2。運動とばねは半分ずつになる。</returns>
    public static (double Kinetic, double Potential, double Exact) Oscillators(Accelerator accelerator, double ratio, int beads = 64, int count = 256, int steps = 3000)
    {
        var random = new Random(6);
        double Gauss() => Math.Sqrt(-2 * Math.Log(1 - random.NextDouble())) * Math.Cos(2 * Math.PI * random.NextDouble());
        const double middle = 10;
        // 中心の位置と速度は、古典のつり合いから始める。
        var particles = Enumerable.Range(0, count).Select(_ => new Particle(new Vector3D(middle + Gauss(), middle + Gauss(), middle + Gauss()), new(Gauss(), Gauss(), Gauss()))).ToArray();
        // 粒子どうしの力は無い。近くの粒子を探す手間を省くため、大きさを小さくする。
        using var solver = new ParticleSolver(accelerator, [new(1, 0.4, 0)], particles, Vector3D.One * (2 * middle), ParticleBoundary.Open, 0.05, 1, new(beads, 1, ratio, 1), trap: 1);
        solver.Step(steps / 5);
        const int every = 10;
        var (kinetic, potential, samples) = (0.0, 0.0, steps / every);
        for (var i = 0; i < samples; i++)
        {
            solver.Step(every);
            var now = solver.Totals();
            (kinetic, potential) = (kinetic + now.Kinetic / samples, potential + now.Potential / samples);
        }
        var unit = 3 * count * ratio;
        return (kinetic / unit, potential / unit, 0.5 / Math.Tanh(ratio / 2));
    }

    /// <summary>
    /// 力を及ぼし合う液体の、原子1つあたりの運動エネルギーの、古典の値 3T/2 からの増え方。
    /// ħ が小さい時は、ħ²⟨∇²U⟩/(24mT) になる（Wigner–Kirkwood の展開の最初の項）。
    /// </summary>
    /// <param name="planck">Lennard-Jones の単位での ħ。ネオンで約 0.094、アルゴンで約 0.030。</param>
    /// <returns>経路積分で求めた増え方と、古典の液体での ⟨∇²U⟩ から求めた値。</returns>
    public static (double Extra, double Theory) QuantumLiquid(Accelerator accelerator, double planck = 0.03, int beads = 10, int cells = 4, double density = 0.7, double temperature = 1, int steps = 3000)
    {
        var length = cells * Math.Cbrt(4 / density);
        var start = LiquidScenarios.Crystal(cells, density, temperature);
        ParticleSolver Make(int copies) => new(accelerator, [new(1, 1, 1)], start, Vector3D.One * length, ParticleBoundary.Periodic, 0.005, 2.5, new(copies, temperature, planck, 1));
        using var quantum = Make(beads);
        using var classical = Make(1);
        const int every = 50;
        var (extra, curve, samples) = (0.0, 0.0, steps / every);
        quantum.Step(steps / 3);
        classical.Step(steps / 3);
        for (var i = 0; i < samples; i++)
        {
            quantum.Step(every);
            classical.Step(every);
            extra += (quantum.Totals().Kinetic / start.Length - 1.5 * temperature) / samples;
            curve += Curvature(classical.Read(), length, classical.Cutoff) / samples;
        }
        return (extra, planck * planck * curve / (24 * temperature));
    }

    /// <summary>原子1つあたりの ∇²U。Lennard-Jones では、組ごとに 4(132/r¹⁴ − 30/r⁸)。</summary>
    private static double Curvature(Particle[] particles, double length, double cutoff)
    {
        var sum = 0.0;
        for (var i = 0; i < particles.Length; i++)
        for (var j = 0; j < i; j++)
        {
            var d = particles[i].Position - particles[j].Position;
            d -= new Vector3D(Math.Round(d.X / length), Math.Round(d.Y / length), Math.Round(d.Z / length)) * length;
            var near = 1 / Vector3D.Dot(d, d);
            if (near > 1 / (cutoff * cutoff))
                sum += 2 * 4 * (132 * Math.Pow(near, 7) - 30 * Math.Pow(near, 4));
        }
        return sum / particles.Length;
    }
}
