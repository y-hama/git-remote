using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;

namespace UniPhys.Learning.Tests;

public sealed class PpoTests : IDisposable
{
    private readonly ComputeDevices devices = new();
    private Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    public void Dispose() => devices.Dispose();

    /// <summary>
    /// 摩擦の無い床の上の物を、力で押して、原点に止める問題。x' = x + v dt、v' = v + u dt。
    /// 損失 x² + 0.1 v² + 0.1 u² の、割り引いた合計を小さくする。最適な押し方は、リカッチ方程式から正確に分かる。
    /// </summary>
    internal sealed class Sliding(int worlds, float reach = 1) : ILearningWorld
    {
        public const double Step = 0.1, Discount = 0.95;
        private const int limit = 60;
        public readonly float[] X = new float[worlds], V = new float[worlds];
        private readonly int[] ages = new int[worlds];
        private readonly Random random = new(3);
        private bool started;

        public int Worlds => worlds;
        public int Observations => 2;
        public int States => 2;
        public int Actions => 1;
        public void Dispose() { }

        public void Observe(ArrayView<float> observations, ArrayView<float> states)
        {
            for (var w = 0; w < worlds && !started; w++)
                Restart(w, random.Next(limit));
            started = true;
            observations.CopyFromCPU(Enumerable.Range(0, worlds).SelectMany(w => new[] { X[w], V[w] }).ToArray());
            observations.CopyTo(states);
        }

        private void Restart(int w, int age) => (X[w], V[w], ages[w]) = (random.NextSingle() * 2 - 1, random.NextSingle() * 2 - 1, age);

        public static double Cost(double x, double v, double u) => x * x + 0.1 * v * v + 0.1 * u * u;

        public void Act(ArrayView<float> actions, ArrayView<float> rewards, ArrayView<int> ends)
        {
            // 行動の 1 は、力 reach を表す。
            var push = actions.GetAsArray().Select(a => a * reach).ToArray();
            var (reward, end) = (new float[worlds], new int[worlds]);
            for (var w = 0; w < worlds; w++)
            {
                reward[w] = -(float)Cost(X[w], V[w], push[w]);
                (X[w], V[w]) = (X[w] + V[w] * (float)Step, V[w] + push[w] * (float)Step);
                if (++ages[w] < limit)
                    continue;
                end[w] = (int)WorldEnd.TimedOut;
                Restart(w, 0);
            }
            rewards.CopyFromCPU(reward);
            ends.CopyFromCPU(end);
        }
    }

    /// <summary>リカッチ方程式を繰り返して解いた、最適な押し方 u = −(a x + b v)。</summary>
    internal static (double A, double B) Optimal()
    {
        const double h = Sliding.Step, g = Sliding.Discount;
        double p = 0, q = 0, r = 0, a = 0, b = 0;
        for (var i = 0; i < 2000; i++)
        {
            // 価値を p x² + 2 q x v + r v² とする。
            var bottom = 0.1 + g * h * h * r;
            (a, b) = (g * h * q / bottom, g * h * (q * h + r) / bottom);
            (p, q, r) = (1 + g * p - bottom * a * a, g * (p * h + q) - bottom * a * b, 0.1 + g * (p * h * h + 2 * q * h + r) - bottom * b * b);
        }
        return (a, b);
    }

    internal static double Cost(Func<double[], double[], double[]> decide)
    {
        var starts = (from i in Enumerable.Range(0, 8) from j in Enumerable.Range(0, 8) select (X: -0.875 + 0.25 * i, V: -0.875 + 0.25 * j)).ToArray();
        double[] x = [.. starts.Select(s => s.X)], v = [.. starts.Select(s => s.V)];
        double sum = 0, weight = 1;
        for (var t = 0; t < 200; t++, weight *= Sliding.Discount)
        {
            var u = decide(x, v);
            for (var i = 0; i < x.Length; i++)
            {
                sum += weight * Sliding.Cost(x[i], v[i], u[i]);
                (x[i], v[i]) = (x[i] + v[i] * Sliding.Step, v[i] + u[i] * Sliding.Step);
            }
        }
        return sum / x.Length;
    }

    /// <summary>正確に分かっている最適な答えに近づく（docs/plan/M10.md の L-3）。</summary>
    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    public void Learns_the_known_best_way_to_stop(int seed)
    {
        using var world = new Sliding(256);
        using var trainer = new PpoTrainer(Accelerator, world, new(Steps: 32, Discount: Sliding.Discount, Entropy: 0, Seed: seed) { Policy = [32, 32], Critic = [32, 32] });
        for (var i = 0; i < 150; i++)
            trainer.Learn();
        using var observation = Accelerator.Allocate1D<float>(128);
        using var action = Accelerator.Allocate1D<float>(64);
        var own = Cost((x, v) =>
        {
            observation.CopyFromCPU(x.Zip(v, (a, b) => new[] { (float)a, (float)b }).SelectMany(p => p).ToArray());
            trainer.Decide(observation.View, action.View, 64);
            return [.. action.GetAsArray1D().Select(a => (double)a)];
        });
        var (a, b) = Optimal();
        var best = Cost((x, v) => [.. x.Zip(v, (p, q) => -(a * p + b * q))]);
        Assert.True(best < Cost((x, v) => [.. x.Zip(v, (p, q) => -1.1 * (a * p + b * q))]));
        Assert.InRange(own / best, 1, 1.1);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(100)]
    [InlineData(1024)]
    [InlineData(6143)]
    public void Shuffle_uses_every_number_once(int count)
    {
        var half = Randomness.HalfBits(count);
        var mixed = Enumerable.Range(0, count).Select(i => Randomness.Shuffled(i, count, half, 7)).ToArray();
        Assert.Equal(Enumerable.Range(0, count), mixed.Order());
        if (count > 1)
            Assert.NotEqual(Enumerable.Range(0, count), mixed);
    }

    [Fact]
    public void Random_numbers_follow_the_normal_distribution()
    {
        var values = Enumerable.Range(0, 100_000).Select(i => (double)Randomness.Normal(1, 2, (uint)i)).ToArray();
        Assert.InRange(values.Average(), -0.015, 0.015);
        Assert.InRange(values.Average(v => v * v), 0.98, 1.02);
        Assert.InRange(values.Average(v => v * v * v * v), 2.9, 3.1);
        Assert.InRange(values.Zip(values.Skip(1), (a, b) => a * b).Average(), -0.015, 0.015);
    }

    [Fact]
    public void Normalizer_finds_the_mean_and_the_spread()
    {
        var random = new Random(2);
        using var normalizer = new Normalizer(Accelerator, new(Accelerator), 2, 500);
        using var rows = Accelerator.Allocate1D<float>(1000);
        using var to = Accelerator.Allocate1D<float>(1500);
        var all = new List<float[]>();
        for (var i = 0; i < 20; i++)
        {
            var part = Enumerable.Range(0, 1000).Select(k => k % 2 == 0 ? 300 + random.NextSingle() * i : -random.NextSingle() * 0.1f).ToArray();
            all.Add(part);
            rows.CopyFromCPU(part);
            normalizer.Learn(rows.View, 500);
        }
        var found = normalizer.Statistics.GetAsArray();
        for (var k = 0; k < 2; k++)
        {
            var items = all.SelectMany(p => p).Where((_, i) => i % 2 == k).Select(v => (double)v).ToArray();
            var mean = items.Average();
            var spread = items.Average(v => (v - mean) * (v - mean));
            Assert.InRange(found[k] - mean, -1e-3, 1e-3);
            Assert.InRange(found[k + 2] / spread, 0.99, 1.01);
        }
        rows.CopyFromCPU([.. Enumerable.Repeat(float.NaN, 2), .. new float[998]]);
        normalizer.Apply(rows.View, to.View, 500);
        Assert.All(to.GetAsArray1D(), v => Assert.InRange(v, -10, 10));
        Assert.Equal(1, to.GetAsArray1D()[2]);
    }
}
